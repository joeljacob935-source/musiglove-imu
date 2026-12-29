/*
 * 4. Roll pointer: tilt the hand like a balance beam
 * --------------------------------------------------------------------------
 * Select a note by WRIST ANGLE, RATE-CONTROL style:
 *   Think of a ball on a long beam, or a one-wheel hoverboard. Tilt the beam
 *   and the pointer ROLLS in that direction; the more you tilt, the faster it
 *   rolls. Level it back to flat and the pointer STOPS and HOLDS its place.
 *   Tap the piezo to play the held note. NO MIDI yet - this is the feel test.
 *
 * The web page shows a live 7-key keyboard (C D E F G A B) with the held key
 * highlighted, and has LIVE SLIDERS to tune the feel without re-flashing:
 *   - Sensitivity : top speed (notes/sec) at full tilt
 *   - Acceleration: response curve (higher = gentle near flat, fast at big tilt)
 *   - Dead zone   : how flat counts as "stopped"
 * Slider values are saved in the browser (localStorage).
 *
 * Uses ROLL (tilt), gravity-referenced => ZERO drift on the MPU6500.
 * (Set POINT_AXIS_ROLL 0 to use yaw once you have a BNO055.)
 *
 * NETWORK: SoftAP. Join WiFi "MusiGlove" (pw change-this-password),
 * open http://192.168.4.1  (turn OFF phone mobile data).
 * LIBRARIES: Adafruit MPU6050 (patched) + Unified Sensor + BusIO, WebSockets.
 * WIRING: piezo center -> GPIO34 (+68k to GND); MPU I2C SDA21/SCL22/3V3.
 * --------------------------------------------------------------------------
 */

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

const char *AP_SSID = "MusiGlove";
const char *AP_PASS = "change-this-password";

#define POINT_AXIS_ROLL 1            // 1 = roll (drift-free), 0 = yaw (needs BNO055)
const int   NUM_NOTES    = 7;        // C D E F G A B
const float MAX_TILT_DEG = 45.0f;    // tilt that reaches full "Sensitivity" speed

// live-tunable params (changed from the web sliders)
float sensitivity = 6.0f;            // notes/sec at full tilt
float accelCurve  = 2.0f;            // response exponent (1 = linear)
float deadZone    = 6.0f;            // deg of tilt that still counts as "flat/stopped"

Adafruit_MPU6050 mpu;
WebServer http(80);
WebSocketsServer ws(81);

const float ALPHA = 0.98f;
float roll = 0, pitch = 0, yaw = 0;  // radians
float homeOffset = 0;                // "flat" reference set by Center button
float pointerPos = 0.0f;            // continuous position 0..NUM_NOTES-1 (HELD)
unsigned long lastMicros = 0;
bool mpuOK = false;

// piezo tap
const int PIEZO = 34, THRESHOLD = 40;
const unsigned long REFRACTORY_MS = 120;
unsigned long readyAt = 0;

const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MusiGlove Pointer</title>
<style>
  :root{--bg:#0d1117;--panel:#161b22;--line:#30363d;--txt:#c9d1d9;--mut:#8b949e;--accent:#2ea043}
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:var(--bg);color:var(--txt);font-family:ui-monospace,Menlo,monospace;
       min-height:100vh;display:flex;flex-direction:column;align-items:center;gap:16px;padding:20px}
  h1{font-size:15px;font-weight:600;letter-spacing:.5px;color:var(--mut)}
  #now{font-size:60px;font-weight:700}
  #status{font-size:12px;padding:3px 10px;border-radius:20px;background:#2d1618;color:#ff5d5d}
  #status.ok{background:#13261a;color:var(--accent)}
  .keys{display:flex;gap:8px;width:100%;max-width:640px;height:180px}
  .key{flex:1;border:1px solid var(--line);border-radius:10px;background:#1b2230;
       display:flex;align-items:flex-end;justify-content:center;padding-bottom:12px;
       font-size:20px;font-weight:600;color:var(--mut);transition:all .06s}
  .key.cur{background:#22381f;border-color:var(--accent);color:#fff;transform:translateY(-8px)}
  .key.hit{background:var(--accent);color:#06210f;box-shadow:0 0 24px rgba(46,160,67,.7)}
  .meter{width:100%;max-width:640px;height:8px;background:#0d1117;border:1px solid var(--line);
         border-radius:4px;position:relative}
  .meter>i{position:absolute;top:-4px;width:14px;height:14px;border-radius:50%;
           background:var(--accent);transform:translateX(-50%);transition:left .05s}
  .sub{font-size:12px;color:var(--mut)}
  button{background:#21262d;color:var(--txt);border:1px solid var(--line);border-radius:8px;
         padding:10px 18px;font:inherit;cursor:pointer}
  button:hover{border-color:var(--accent)}
  .ctrls{width:100%;max-width:640px;background:var(--panel);border:1px solid var(--line);
         border-radius:10px;padding:14px;display:flex;flex-direction:column;gap:14px}
  .ctrls label{display:flex;flex-direction:column;gap:6px;font-size:13px}
  .ctrls .row{display:flex;justify-content:space-between;color:var(--mut)}
  .ctrls input[type=range]{width:100%;accent-color:var(--accent)}
</style></head><body>
  <h1>MusiGlove &middot; Pointer Test</h1>
  <span id="status">disconnected</span>
  <div id="now">&mdash;</div>
  <div class="keys" id="keys"></div>
  <div class="meter"><i id="ptr" style="left:0%"></i></div>
  <div class="sub" id="ang">wrist: 0&deg;</div>
  <button id="home">Center here (level your hand, then press)</button>
  <div class="ctrls">
    <label><div class="row"><span>Sensitivity (top speed)</span><span id="vS"></span></div>
           <input type="range" id="slS" min="1" max="60" step="0.5"></label>
    <label><div class="row"><span>Acceleration (curve)</span><span id="vA"></span></div>
           <input type="range" id="slA" min="1" max="6" step="0.1"></label>
    <label><div class="row"><span>Dead zone</span><span id="vD"></span></div>
           <input type="range" id="slD" min="2" max="15" step="1"></label>
  </div>
<script>
const NAMES=["C","D","E","F","G","A","B"];
const keysEl=document.getElementById('keys');
const keyDivs=NAMES.map(n=>{const d=document.createElement('div');d.className='key';d.textContent=n;keysEl.appendChild(d);return d;});
let cur=-1, sock=null;

const SL=[
  {id:'slS',vid:'vS',key:'mg_sens',def:6,cmd:'s',unit:' n/s'},
  {id:'slA',vid:'vA',key:'mg_acc', def:2,cmd:'a',unit:'x'},
  {id:'slD',vid:'vD',key:'mg_dead',def:6,cmd:'d',unit:'°'}
];
function pushVal(s){
  const el=document.getElementById(s.id);
  document.getElementById(s.vid).textContent=el.value+s.unit;
  localStorage.setItem(s.key,el.value);
  if(sock&&sock.readyState===1) sock.send(s.cmd+el.value);
}
SL.forEach(s=>{ const el=document.getElementById(s.id);
  const v=localStorage.getItem(s.key); el.value=(v!==null)?v:s.def;
  document.getElementById(s.vid).textContent=el.value+s.unit;
  el.oninput=()=>pushVal(s);
});

function show(d){
  document.getElementById('now').textContent=NAMES[d.idx];
  document.getElementById('ang').textContent='wrist: '+d.roll.toFixed(0)+'°   speed: '+d.spd.toFixed(1)+' n/s';
  document.getElementById('ptr').style.left=Math.max(0,Math.min(100,d.pos/6*100))+'%';
  if(d.idx!==cur){ keyDivs.forEach((k,i)=>k.classList.toggle('cur',i===d.idx)); cur=d.idx; }
  if(d.tap){ const k=keyDivs[d.idx]; k.classList.add('hit'); setTimeout(()=>k.classList.remove('hit'),160); }
}
function connect(){
  sock=new WebSocket('ws://'+location.hostname+':81/');
  sock.onopen=()=>{ const st=document.getElementById('status'); st.textContent='connected'; st.className='ok';
                    SL.forEach(pushVal); };  // sync sliders to the ESP32
  sock.onclose=()=>{ const st=document.getElementById('status'); st.textContent='disconnected'; st.className='';
                     setTimeout(connect,1000); };
  sock.onmessage=e=>show(JSON.parse(e.data));
  document.getElementById('home').onclick=()=>{try{sock.send('h');}catch(e){}};
}
connect();
</script></body></html>
)HTML";

void handleRoot() {
  http.sendHeader("Cache-Control", "no-store");
  http.send_P(200, "text/html", INDEX_HTML);
}

void onWsEvent(uint8_t n, WStype_t type, uint8_t *payload, size_t len) {
  if (type != WStype_TEXT || len < 1) return;
  char c = payload[0];
  char tmp[16];
  size_t m = (len - 1 < sizeof(tmp) - 1) ? (len - 1) : (sizeof(tmp) - 1);
  memcpy(tmp, payload + 1, m); tmp[m] = 0;
  float v = atof(tmp);
  switch (c) {
    case 'h':
#if POINT_AXIS_ROLL
      homeOffset = roll;
#else
      homeOffset = yaw;
#endif
      break;
    case 's': sensitivity = v; break;
    case 'a': accelCurve  = v; break;
    case 'd': deadZone    = v; break;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIEZO, INPUT);
  Wire.begin(21, 22);
  Wire.setClock(400000);

  mpuOK = mpu.begin();
  if (mpuOK) {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
  } else Serial.println("MPU not found.");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("Join WiFi '"); Serial.print(AP_SSID);
  Serial.print("' then open http://"); Serial.println(WiFi.softAPIP());

  http.on("/", handleRoot); http.begin();
  ws.begin(); ws.onEvent(onWsEvent);
  lastMicros = micros();
}

void loop() {
  http.handleClient();
  ws.loop();
  if (!mpuOK) return;

  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  unsigned long now = micros();
  float dt = (now - lastMicros) / 1e6f; lastMicros = now;
  if (dt <= 0 || dt > 0.2f) dt = 0.005f;

  float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;
  float rollAcc  = atan2f(ay, az);
  float pitchAcc = atan2f(-ax, sqrtf(ay * ay + az * az));
  roll  = ALPHA * (roll  + g.gyro.x * dt) + (1 - ALPHA) * rollAcc;
  pitch = ALPHA * (pitch + g.gyro.y * dt) + (1 - ALPHA) * pitchAcc;
  yaw  += g.gyro.z * dt;

#if POINT_AXIS_ROLL
  float angDeg  = (roll - homeOffset) * 57.2958f;
  float rateDps = g.gyro.x * 57.2958f;   // signed tilt RATE (how fast you roll)
#else
  float angDeg  = (yaw - homeOffset) * 57.2958f;
  float rateDps = g.gyro.z * 57.2958f;
#endif

  // --- tilt-beam rate control ---
  //   speed = how much you TILT (angle, primary) + a boost from how FAST you
  //   tilt (rate). flat & still (within dead zone) => stop, then SNAP to the
  //   nearest note and hold it.
  const float RATE_GAIN = 0.012f;      // notes/sec added per deg/s of flick
  float speed = 0.0f;                  // notes/sec (signed)
  float mag = fabsf(angDeg);
  bool holding = (mag <= deadZone);
  if (!holding) {
    float norm = (mag - deadZone) / (MAX_TILT_DEG - deadZone);
    if (norm < 0) norm = 0; if (norm > 1) norm = 1;
    float angleSpeed = sensitivity * powf(norm, accelCurve); // from tilt angle
    speed = angleSpeed + fabsf(rateDps) * RATE_GAIN;         // + flick boost
    if (angDeg < 0) speed = -speed;
    pointerPos += speed * dt;
  } else {
    // SNAP: ease the held pointer onto the nearest whole note and lock
    float target = roundf(pointerPos);
    pointerPos += (target - pointerPos) * fminf(1.0f, 18.0f * dt);
    if (fabsf(target - pointerPos) < 0.01f) pointerPos = target;
  }
  if (pointerPos < 0) pointerPos = 0;
  if (pointerPos > NUM_NOTES - 1) pointerPos = NUM_NOTES - 1;
  int noteIdx = (int)lroundf(pointerPos);

  // piezo tap -> plays the currently held note
  bool tap = false;
  if (millis() >= readyAt && analogRead(PIEZO) > THRESHOLD) {
    tap = true; readyAt = millis() + REFRACTORY_MS;
    Serial.printf("TAP idx=%d pos=%.2f\n", noteIdx, pointerPos);
  }

  static bool latchTap = false;
  if (tap) latchTap = true;

  static unsigned long lastSend = 0;
  if (millis() - lastSend >= 30) {
    lastSend = millis();
    char buf[120];
    snprintf(buf, sizeof(buf),
             "{\"idx\":%d,\"pos\":%.2f,\"roll\":%.1f,\"spd\":%.1f,\"tap\":%d}",
             noteIdx, pointerPos, angDeg, speed, latchTap ? 1 : 0);
    ws.broadcastTXT(buf);
    latchTap = false;
  }
}
