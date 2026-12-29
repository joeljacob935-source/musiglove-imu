/*
 * 3. Slide to a note
 * --------------------------------------------------------------------------
 * Re-test of the "move your hand sideways to pick a note" idea, but now with
 * the live 7-key UI + tuning sliders. Uses the double-integration + ZUPT math:
 *   1. complementary-filter orientation
 *   2. rotate accel into world frame, subtract gravity -> linear accel
 *   3. integrate accel -> velocity -> position
 *   4. ZUPT: when the hand is still, force velocity = 0 (kills drift)
 *   5. map world-X displacement -> note index across the keyboard
 *
 * NOTE: linear IMU position inherently DRIFTS (this is the test to feel how
 * much). Home = the MIDDLE key (F); move left = lower notes, right = higher.
 * Press "Re-center" (or BOOT) to zero the origin.
 *
 * Sliders (saved in browser):
 *   - Sensitivity : cm of hand travel per note (smaller = more sensitive)
 *   - Dead band   : ignore tiny accel noise (bigger = less creep, less response)
 *   - Drift control: velocity damping (lower = fights drift harder, more sluggish)
 *
 * NETWORK: SoftAP. Join WiFi "MusiGlove" (pw change-this-password), open
 * http://192.168.4.1 (turn OFF phone mobile data).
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

const int   NUM_NOTES  = 7;          // C D E F G A B
const int   HOME_IDX   = 3;          // origin maps to middle key (F)
const float G          = 9.80665f;

// live-tunable (from web sliders)
float cmPerNote = 1.0f;              // Sensitivity: hand travel per note (cm)
float deadband  = 0.18f;            // accel noise floor (m/s^2)
float velDamp   = 0.98f;            // velocity damping (drift control)

// fixed ZUPT thresholds
const float ACC_STILL  = 0.35f;     // |accel|-g below this = candidate still
const float GYRO_STILL = 0.12f;     // gyro magnitude below this = still (rad/s)
const uint16_t STILL_MS = 60;

Adafruit_MPU6050 mpu;
WebServer http(80);
WebSocketsServer ws(81);

const float ALPHA = 0.98f;
float roll = 0, pitch = 0, yaw = 0;
float velX = 0, velY = 0, posX = 0, posY = 0;   // world-frame, metres
unsigned long stillSince = 0; bool wasStill = false;
unsigned long lastMicros = 0;
bool mpuOK = false;

const int PIEZO = 34, THRESHOLD = 40, BTN = 0;
const unsigned long REFRACTORY_MS = 120;
unsigned long readyAt = 0;

void resetOrigin() { posX = posY = velX = velY = 0; }

const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MusiGlove Displacement</title>
<style>
  :root{--bg:#0d1117;--panel:#161b22;--line:#30363d;--txt:#c9d1d9;--mut:#8b949e;--accent:#58a6ff}
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:var(--bg);color:var(--txt);font-family:ui-monospace,Menlo,monospace;
       min-height:100vh;display:flex;flex-direction:column;align-items:center;gap:16px;padding:20px}
  h1{font-size:15px;font-weight:600;letter-spacing:.5px;color:var(--mut)}
  #now{font-size:60px;font-weight:700}
  #status{font-size:12px;padding:3px 10px;border-radius:20px;background:#2d1618;color:#ff5d5d}
  #status.ok{background:#0d2233;color:var(--accent)}
  .keys{display:flex;gap:8px;width:100%;max-width:640px;height:180px}
  .key{flex:1;border:1px solid var(--line);border-radius:10px;background:#1b2230;
       display:flex;align-items:flex-end;justify-content:center;padding-bottom:12px;
       font-size:20px;font-weight:600;color:var(--mut);transition:all .06s}
  .key.cur{background:#10263b;border-color:var(--accent);color:#fff;transform:translateY(-8px)}
  .key.hit{background:var(--accent);color:#04121f;box-shadow:0 0 24px rgba(88,166,255,.7)}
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
  <h1>MusiGlove &middot; Displacement Test</h1>
  <span id="status">disconnected</span>
  <div id="now">&mdash;</div>
  <div class="keys" id="keys"></div>
  <div class="meter"><i id="ptr" style="left:50%"></i></div>
  <div class="sub" id="info">x: 0.0 cm</div>
  <button id="home">Re-center (origin = middle key)</button>
  <div class="ctrls">
    <label><div class="row"><span>Sensitivity (cm per note)</span><span id="vS"></span></div>
           <input type="range" id="slS" min="0.1" max="2" step="0.1"></label>
    <label><div class="row"><span>Dead band (noise floor)</span><span id="vB"></span></div>
           <input type="range" id="slB" min="0.05" max="0.6" step="0.01"></label>
    <label><div class="row"><span>Drift control (damping)</span><span id="vD"></span></div>
           <input type="range" id="slD" min="0.90" max="1.00" step="0.005"></label>
  </div>
<script>
const NAMES=["C","D","E","F","G","A","B"];
const keysEl=document.getElementById('keys');
const keyDivs=NAMES.map(n=>{const d=document.createElement('div');d.className='key';d.textContent=n;keysEl.appendChild(d);return d;});
let cur=-1, sock=null;
const SL=[
  {id:'slS',vid:'vS',key:'mg_dsens',def:1,   cmd:'s',unit:' cm'},
  {id:'slB',vid:'vB',key:'mg_dband',def:0.18,cmd:'b',unit:''},
  {id:'slD',vid:'vD',key:'mg_ddamp',def:0.98,cmd:'d',unit:''}
];
function pushVal(s){const el=document.getElementById(s.id);
  document.getElementById(s.vid).textContent=el.value+s.unit;
  localStorage.setItem(s.key,el.value);
  if(sock&&sock.readyState===1) sock.send(s.cmd+el.value);}
SL.forEach(s=>{const el=document.getElementById(s.id);const v=localStorage.getItem(s.key);
  el.value=(v!==null)?v:s.def;document.getElementById(s.vid).textContent=el.value+s.unit;
  el.oninput=()=>pushVal(s);});
function show(d){
  document.getElementById('now').textContent=NAMES[d.idx];
  document.getElementById('info').textContent='x: '+d.cm.toFixed(1)+' cm   vel: '+d.v.toFixed(2)+' m/s'+(d.still?'  · still(ZUPT)':'');
  document.getElementById('ptr').style.left=Math.max(0,Math.min(100,d.idx/6*100))+'%';
  if(d.idx!==cur){keyDivs.forEach((k,i)=>k.classList.toggle('cur',i===d.idx));cur=d.idx;}
  if(d.tap){const k=keyDivs[d.idx];k.classList.add('hit');setTimeout(()=>k.classList.remove('hit'),160);}
}
function connect(){
  sock=new WebSocket('ws://'+location.hostname+':81/');
  sock.onopen=()=>{const st=document.getElementById('status');st.textContent='connected';st.className='ok';SL.forEach(pushVal);};
  sock.onclose=()=>{const st=document.getElementById('status');st.textContent='disconnected';st.className='';setTimeout(connect,1000);};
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
  char c = payload[0]; char tmp[16];
  size_t m = (len - 1 < sizeof(tmp) - 1) ? (len - 1) : (sizeof(tmp) - 1);
  memcpy(tmp, payload + 1, m); tmp[m] = 0;
  float v = atof(tmp);
  switch (c) {
    case 'h': resetOrigin(); break;
    case 's': cmPerNote = v; break;
    case 'b': deadband  = v; break;
    case 'd': velDamp   = v; break;
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIEZO, INPUT); pinMode(BTN, INPUT_PULLUP);
  Wire.begin(21, 22); Wire.setClock(400000);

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
  http.handleClient(); ws.loop();
  if (!mpuOK) return;

  static bool btnPrev = HIGH;
  bool btn = digitalRead(BTN);
  if (btn == LOW && btnPrev == HIGH) resetOrigin();
  btnPrev = btn;

  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  unsigned long now = micros();
  float dt = (now - lastMicros) / 1e6f; lastMicros = now;
  if (dt <= 0 || dt > 0.2f) dt = 0.005f;

  float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;
  float gx = g.gyro.x, gy = g.gyro.y, gz = g.gyro.z;
  float rollAcc  = atan2f(ay, az);
  float pitchAcc = atan2f(-ax, sqrtf(ay * ay + az * az));
  roll  = ALPHA * (roll  + gx * dt) + (1 - ALPHA) * rollAcc;
  pitch = ALPHA * (pitch + gy * dt) + (1 - ALPHA) * pitchAcc;
  yaw  += gz * dt;

  // rotate accel into world frame: R = Rz(yaw)Ry(pitch)Rx(roll)
  float cr = cosf(roll), sr = sinf(roll), cp = cosf(pitch), sp = sinf(pitch),
        cy = cosf(yaw),  sy = sinf(yaw);
  float wax = (cy*cp)*ax + (cy*sp*sr - sy*cr)*ay + (cy*sp*cr + sy*sr)*az;
  float way = (sy*cp)*ax + (sy*sp*sr + cy*cr)*ay + (sy*sp*cr - cy*sr)*az;
  float linX = wax, linY = way;   // gravity has no horizontal world component
  if (fabsf(linX) < deadband) linX = 0;
  if (fabsf(linY) < deadband) linY = 0;

  // ZUPT: detect "still" and zero velocity
  float accMag = sqrtf(ax*ax + ay*ay + az*az);
  float gyroMag = sqrtf(gx*gx + gy*gy + gz*gz);
  bool still = (fabsf(accMag - G) < ACC_STILL) && (gyroMag < GYRO_STILL);
  if (still) {
    if (!wasStill) { stillSince = millis(); wasStill = true; }
    if (millis() - stillSince > STILL_MS) { velX = 0; velY = 0; }
  } else wasStill = false;

  // integrate
  velX = (velX + linX * dt) * velDamp;
  velY = (velY + linY * dt) * velDamp;
  posX += velX * dt;
  posY += velY * dt;

  // map world-X displacement -> note index (origin = middle key)
  float cm = posX * 100.0f;
  int idx = HOME_IDX + (int)lroundf(cm / cmPerNote);
  if (idx < 0) idx = 0; if (idx > NUM_NOTES - 1) idx = NUM_NOTES - 1;

  bool tap = false;
  if (millis() >= readyAt && analogRead(PIEZO) > THRESHOLD) {
    tap = true; readyAt = millis() + REFRACTORY_MS;
    Serial.printf("TAP idx=%d  x=%.1fcm\n", idx, cm);
  }
  static bool latchTap = false; if (tap) latchTap = true;

  static unsigned long lastSend = 0;
  if (millis() - lastSend >= 30) {
    lastSend = millis();
    char buf[128];
    snprintf(buf, sizeof(buf),
             "{\"idx\":%d,\"cm\":%.1f,\"v\":%.2f,\"still\":%d,\"tap\":%d}",
             idx, cm, velX, still ? 1 : 0, latchTap ? 1 : 0);
    ws.broadcastTXT(buf);
    latchTap = false;
  }
}
