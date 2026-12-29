/*
 * 1. Orientation viewer
 * --------------------------------------------------------------------------
 * ESP32 + MPU6500 (the "MPU6050" that reports WHO_AM_I = 0x70) live web
 * visualizer. The ESP32 creates its OWN WiFi network (SoftAP), hosts the
 * dashboard itself, and streams sensor data over a WebSocket so a browser can
 * show a 3D model rotating in real time plus every measured parameter.
 * The web page is fully self-contained (the 3D renderer is built in), so it
 * needs NO internet - works even though the SoftAP has no internet access.
 *
 * REQUIRED LIBRARIES (install via Arduino IDE -> Library Manager):
 *   - Adafruit MPU6050   (already installed & patched for the MPU6500)
 *   - Adafruit Unified Sensor
 *   - Adafruit BusIO
 *   - WebSockets         (by Markus Sattler  -> search "WebSockets")
 * WiFi.h / WebServer.h / Wire.h ship with the ESP32 board package.
 *
 * WIRING (unchanged from your setup):
 *   GPIO21 -> SDA   GPIO22 -> SCL   3V3 -> VCC   GND -> GND
 *
 * USAGE:
 *   1. Upload. (Optionally rename AP_SSID / AP_PASS below.)
 *   2. On your laptop/phone, join the WiFi network "MusiGlove"
 *      (password "change-this-password").
 *   3. Open  http://192.168.4.1  in a browser. Done - no router involved.
 * --------------------------------------------------------------------------
 */

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ---------------------------------------------------------------------------
// CONFIG
// ---------------------------------------------------------------------------
// SoftAP mode: the ESP32 broadcasts its OWN WiFi network (no router needed).
// Connect your laptop/phone to this network, then open  http://192.168.4.1
const char *AP_SSID = "MusiGlove";       // network name the ESP32 creates
const char *AP_PASS = "change-this-password";   // password (must be >= 8 characters)

const float COMP_ALPHA = 0.98f; // complementary-filter weight on the gyro
const uint16_t STREAM_INTERVAL_MS = 20; // 50 Hz to the browser

// ---------------------------------------------------------------------------
// GLOBALS
// ---------------------------------------------------------------------------
Adafruit_MPU6050 mpu;
WebServer http(80);
WebSocketsServer ws(81);

float roll = 0, pitch = 0, yaw = 0; // fused orientation, degrees
unsigned long lastMicros = 0;
bool mpuOK = false;

// ---------------------------------------------------------------------------
// WEB PAGE  (served from PROGMEM)
// ---------------------------------------------------------------------------
const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MusiGlove IMU Visualizer</title>
<style>
  :root{--bg:#0d1117;--panel:#161b22;--line:#30363d;--txt:#c9d1d9;--mut:#8b949e;
        --x:#ff5d5d;--y:#56d364;--z:#58a6ff;--accent:#d29922}
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:var(--bg);color:var(--txt);font-family:ui-monospace,Menlo,Consolas,monospace;
       display:flex;flex-direction:column;height:100vh;overflow:hidden}
  header{display:flex;align-items:center;gap:14px;padding:10px 16px;border-bottom:1px solid var(--line);
         background:var(--panel)}
  header h1{font-size:15px;font-weight:600;letter-spacing:.5px}
  .badge{font-size:12px;padding:3px 9px;border-radius:20px;background:#21262d;color:var(--mut)}
  .badge.ok{background:#13261a;color:var(--y)} .badge.bad{background:#2d1618;color:var(--x)}
  .spacer{flex:1}
  button{background:#21262d;color:var(--txt);border:1px solid var(--line);border-radius:6px;
         padding:6px 12px;font:inherit;font-size:12px;cursor:pointer}
  button:hover{border-color:var(--accent);color:#fff}
  main{flex:1;display:flex;min-height:0}
  #scene{flex:1;min-width:0;position:relative}
  #hint{position:absolute;bottom:8px;left:10px;font-size:11px;color:var(--mut)}
  aside{width:330px;border-left:1px solid var(--line);background:var(--panel);
        overflow-y:auto;padding:14px}
  @media(max-width:760px){main{flex-direction:column}aside{width:auto;border-left:none;
        border-top:1px solid var(--line)}}
  .sec{font-size:11px;text-transform:uppercase;letter-spacing:1px;color:var(--mut);
       margin:14px 0 8px}
  .sec:first-child{margin-top:0}
  .row{display:flex;align-items:center;gap:8px;margin:7px 0;font-size:13px}
  .row .lbl{width:26px;font-weight:600}
  .row.x .lbl{color:var(--x)} .row.y .lbl{color:var(--y)} .row.z .lbl{color:var(--z)}
  .bar{flex:1;height:8px;background:#0d1117;border-radius:4px;position:relative;overflow:hidden}
  .bar>i{position:absolute;top:0;bottom:0;left:50%;width:0;background:currentColor;
         transition:width .05s,left .05s}
  .row.x .bar>i{color:var(--x)} .row.y .bar>i{color:var(--y)} .row.z .bar>i{color:var(--z)}
  .val{width:118px;text-align:right;font-variant-numeric:tabular-nums;color:var(--txt)}
  .val small{color:var(--mut)}
  .big{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;margin-top:4px}
  .card{background:#0d1117;border:1px solid var(--line);border-radius:8px;padding:10px;text-align:center}
  .card .k{font-size:10px;color:var(--mut);text-transform:uppercase;letter-spacing:.5px}
  .card .v{font-size:20px;font-weight:600;font-variant-numeric:tabular-nums;margin-top:3px}
  .card.roll .v{color:var(--x)} .card.pitch .v{color:var(--y)} .card.yaw .v{color:var(--z)}
  .status{display:flex;align-items:center;gap:10px;padding:11px 12px;border-radius:8px;
          border:1px solid var(--line);background:#0d1117;margin-bottom:6px}
  .status .dot{width:12px;height:12px;border-radius:50%;background:var(--mut);flex:none}
  .status.live .dot{background:var(--y);box-shadow:0 0 0 0 rgba(86,211,100,.7);
                    animation:pulse 1.2s infinite}
  .status.wait .dot{background:var(--accent)} .status.dead .dot{background:var(--x)}
  @keyframes pulse{70%{box-shadow:0 0 0 7px rgba(86,211,100,0)}100%{box-shadow:0 0 0 0 rgba(86,211,100,0)}}
  .status .st{font-size:13px;font-weight:600} .status .sub{font-size:11px;color:var(--mut)}
  .calib{display:flex;flex-direction:column;gap:7px}
  .calib label{display:flex;align-items:center;gap:8px;font-size:13px;cursor:pointer}
  .calib input{width:15px;height:15px;accent-color:var(--accent);cursor:pointer}
  .calib-act{display:flex;gap:8px;margin-top:4px}
  .calib-act button{flex:1}
</style>
</head>
<body>
<header>
  <h1>MusiGlove &middot; MPU6500</h1>
  <span id="conn" class="badge bad">disconnected</span>
  <span id="rate" class="badge">0 Hz</span>
  <div class="spacer"></div>
</header>
<main>
  <div id="scene"><div id="hint">drag to orbit &middot; scroll to zoom</div></div>
  <aside>
    <div class="sec">Connection</div>
    <div id="status" class="status dead">
      <span class="dot"></span>
      <div><div class="st" id="st_main">Disconnected</div>
           <div class="sub" id="st_sub">no data from ESP32</div></div>
    </div>

    <div class="sec">Orientation (&deg;)</div>
    <div class="big">
      <div class="card roll"><div class="k">Roll</div><div class="v" id="o_roll">0</div></div>
      <div class="card pitch"><div class="k">Pitch</div><div class="v" id="o_pitch">0</div></div>
      <div class="card yaw"><div class="k">Yaw*</div><div class="v" id="o_yaw">0</div></div>
    </div>

    <div class="sec">Calibration <span style="text-transform:none;color:var(--mut)">— match the model to your hand</span></div>
    <div class="calib">
      <label><input type="checkbox" id="invR"> Invert Roll (X)</label>
      <label><input type="checkbox" id="invP"> Invert Pitch (Y)</label>
      <label><input type="checkbox" id="invY"> Invert Yaw (Z)</label>
      <label><input type="checkbox" id="swapRP"> Swap Roll &harr; Pitch (X&harr;Y)</label>
      <label><input type="checkbox" id="swapRY"> Swap Roll &harr; Yaw (X&harr;Z)</label>
      <label><input type="checkbox" id="swapPY"> Swap Pitch &harr; Yaw (Y&harr;Z)</label>
      <div class="calib-act">
        <button id="reset">Re-zero (level it first)</button>
      </div>
      <div class="calib-act">
        <button id="calClear">Reset all toggles</button>
      </div>
    </div>

    <div class="sec">Accelerometer</div>
    <div class="row x"><span class="lbl">X</span><div class="bar"><i id="a_x"></i></div><span class="val" id="va_x"></span></div>
    <div class="row y"><span class="lbl">Y</span><div class="bar"><i id="a_y"></i></div><span class="val" id="va_y"></span></div>
    <div class="row z"><span class="lbl">Z</span><div class="bar"><i id="a_z"></i></div><span class="val" id="va_z"></span></div>
    <div class="row"><span class="lbl">|a|</span><div class="bar"><i id="a_m" style="left:0"></i></div><span class="val" id="va_m"></span></div>

    <div class="sec">Gyroscope</div>
    <div class="row x"><span class="lbl">X</span><div class="bar"><i id="g_x"></i></div><span class="val" id="vg_x"></span></div>
    <div class="row y"><span class="lbl">Y</span><div class="bar"><i id="g_y"></i></div><span class="val" id="vg_y"></span></div>
    <div class="row z"><span class="lbl">Z</span><div class="bar"><i id="g_z"></i></div><span class="val" id="vg_z"></span></div>

    <div class="sec">Temperature</div>
    <div class="row"><span class="lbl">T</span><div class="bar"><i id="t_b" style="left:0"></i></div><span class="val" id="vt"></span></div>

    <div class="sec">Note</div>
    <div style="font-size:11px;color:var(--mut);line-height:1.5">
      *Yaw is gyro-integrated only &mdash; the MPU6500 has no magnetometer, so it
      slowly drifts and has no absolute heading. Roll &amp; pitch are gravity-corrected
      and stable.
    </div>
  </aside>
</main>

<script>
const DEG = Math.PI/180, G = 9.80665, R2D = 57.29578;

// ---- self-contained 3D (canvas 2D, NO external libraries / internet) ------
const host = document.getElementById('scene');
const cv = document.createElement('canvas');
cv.style.display = 'block';
host.appendChild(cv);
const ctx = cv.getContext('2d');

let tgtR=0, tgtP=0, tgtY=0;          // target orientation from sensor (deg)
let curR=0, curP=0, curY=0;          // smoothed displayed orientation (deg)

// view orbit (drag to rotate camera, wheel to zoom) - no libs needed
let viewAz=0.7, viewEl=0.45, zoom=1, drag=false, px=0, py=0;
cv.addEventListener('pointerdown',e=>{drag=true;px=e.clientX;py=e.clientY});
addEventListener('pointerup',()=>drag=false);
addEventListener('pointermove',e=>{ if(!drag)return;
  viewAz += (e.clientX-px)*0.01; viewEl += (e.clientY-py)*0.01;
  viewEl = Math.max(-1.4, Math.min(1.4, viewEl)); px=e.clientX; py=e.clientY; });
cv.addEventListener('wheel',e=>{ e.preventDefault();
  zoom = Math.max(0.4, Math.min(2.5, zoom*(1-e.deltaY*0.001))); },{passive:false});

function resize(){ cv.width=host.clientWidth; cv.height=host.clientHeight; }
addEventListener('resize',resize); resize();

// the "board": a flat box. half-extents x(width) y(thin) z(length)
const hx=1.5, hy=0.22, hz=2;
const V=[[-hx,-hy,-hz],[hx,-hy,-hz],[hx,hy,-hz],[-hx,hy,-hz],
         [-hx,-hy, hz],[hx,-hy, hz],[hx,hy, hz],[-hx,hy, hz]];
const F=[ {i:[0,1,2,3],c:'#30363d'},   // back  -z
          {i:[4,7,6,5],c:'#1f6feb'},   // front +z  BLUE
          {i:[3,2,6,7],c:'#2ea043'},   // top   +y  GREEN
          {i:[0,4,5,1],c:'#6e2530'},   // bottom-y  RED
          {i:[1,5,6,2],c:'#444c56'},   // right +x
          {i:[0,3,7,4],c:'#3a4250'} ]; // left  -x

function rot(p,rD,pD,yD){            // body rotation Rz(roll)Rx(pitch)Ry(yaw)
  let [x,y,z]=p,c,s;
  c=Math.cos(rD*DEG);s=Math.sin(rD*DEG);[x,y]=[x*c-y*s,x*s+y*c];
  c=Math.cos(pD*DEG);s=Math.sin(pD*DEG);[y,z]=[y*c-z*s,y*s+z*c];
  c=Math.cos(yD*DEG);s=Math.sin(yD*DEG);[x,z]=[x*c+z*s,-x*s+z*c];
  return [x,y,z];
}
function view(p){                   // camera orbit
  let [x,y,z]=p,c,s;
  c=Math.cos(viewAz);s=Math.sin(viewAz);[x,z]=[x*c+z*s,-x*s+z*c];
  c=Math.cos(viewEl);s=Math.sin(viewEl);[y,z]=[y*c-z*s,y*s+z*c];
  return [x,y,z];
}
function draw(){
  const w=cv.width,h=cv.height,cx=w/2,cy=h/2,scale=Math.min(w,h)/8*zoom;
  ctx.fillStyle='#0d1117'; ctx.fillRect(0,0,w,h);
  // smooth toward sensor target (yaw wrap-safe)
  curR+=(tgtR-curR)*0.35; curP+=(tgtP-curP)*0.35;
  curY+=((((tgtY-curY)%360)+540)%360-180)*0.35;
  const sp=p=>{const r=view(p);return[cx+r[0]*scale,cy-r[1]*scale,r[2]];};
  // ground grid
  ctx.strokeStyle='rgba(255,255,255,.06)'; ctx.lineWidth=1;
  for(let i=-6;i<=6;i++){
    let a=sp([i,-1.3,-6]),b=sp([i,-1.3,6]);
    ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);ctx.stroke();
    let c=sp([-6,-1.3,i]),d=sp([6,-1.3,i]);
    ctx.beginPath();ctx.moveTo(c[0],c[1]);ctx.lineTo(d[0],d[1]);ctx.stroke();
  }
  // board faces, painter-sorted by depth
  const P=V.map(v=>sp(rot(v,curR,curP,curY)));
  F.map(f=>({...f,z:(P[f.i[0]][2]+P[f.i[1]][2]+P[f.i[2]][2]+P[f.i[3]][2])/4}))
   .sort((a,b)=>a.z-b.z)
   .forEach(f=>{
     ctx.beginPath(); ctx.moveTo(P[f.i[0]][0],P[f.i[0]][1]);
     for(let k=1;k<4;k++) ctx.lineTo(P[f.i[k]][0],P[f.i[k]][1]);
     ctx.closePath(); ctx.fillStyle=f.c; ctx.fill();
     ctx.strokeStyle='rgba(255,255,255,.18)'; ctx.lineWidth=1; ctx.stroke();
   });
  // body axes
  const o=sp(rot([0,0,0],curR,curP,curY));
  [[2.4,0,0,'#ff5d5d','X'],[0,1.5,0,'#56d364','Y'],[0,0,2.9,'#58a6ff','Z']]
   .forEach(a=>{ const e=sp(rot([a[0],a[1],a[2]],curR,curP,curY));
     ctx.strokeStyle=a[3]; ctx.lineWidth=3; ctx.beginPath();
     ctx.moveTo(o[0],o[1]); ctx.lineTo(e[0],e[1]); ctx.stroke();
     ctx.fillStyle=a[3]; ctx.font='bold 13px monospace'; ctx.fillText(a[4],e[0]+4,e[1]+4);
   });
  // face labels so orientation is unmistakable (only when facing the camera)
  ctx.textAlign='center'; ctx.textBaseline='middle';
  const faceLabel=(idx,txt,col)=>{
    const f=F[idx]; let x=0,y=0,z=0;
    for(const k of f.i){ x+=P[k][0]; y+=P[k][1]; z+=P[k][2]; }
    if(z/4 < o[2]) return;            // face points away -> skip
    ctx.font='bold 15px monospace'; ctx.fillStyle=col; ctx.fillText(txt, x/4, y/4);
  };
  faceLabel(1,'▲ HEAD','#ffffff'); // front +Z (blue) = the "head"/forward
  faceLabel(2,'TOP','#0a2f16');         // top   +Y (green)
  ctx.textAlign='start'; ctx.textBaseline='alphabetic';
}
(function loop(){ requestAnimationFrame(loop); draw(); })();

// ---- helpers --------------------------------------------------------------
const $=id=>document.getElementById(id);
function bar(el, v, max){            // signed bar growing from the centre
  const f=Math.max(-1,Math.min(1,v/max)), i=$(el);
  if(f>=0){ i.style.left='50%'; i.style.width=(f*50)+'%'; }
  else    { i.style.left=(50+f*50)+'%'; i.style.width=(-f*50)+'%'; }
}
function barPos(el, v, max){ $(el).style.width=Math.max(0,Math.min(100,v/max*100))+'%'; }

// ---- calibration (remaps sensor axes -> model; saved in localStorage) ------
const cal = {invR:false, invP:false, invY:false, swapRP:false};
const CAL_KEYS = ['invR','invP','invY','swapRP','swapRY','swapPY'];
function loadCal(){
  try{ Object.assign(cal, JSON.parse(localStorage.getItem('mg_cal')||'{}')); }catch(e){}
  CAL_KEYS.forEach(k=>{ if($(k)) $(k).checked = cal[k]; });
}
function saveCal(){ CAL_KEYS.forEach(k=> cal[k]=$(k).checked);
                    localStorage.setItem('mg_cal', JSON.stringify(cal)); }
CAL_KEYS.forEach(k=> $(k).addEventListener('change', saveCal));
$('calClear').onclick=()=>{ CAL_KEYS.forEach(k=> $(k).checked=false); saveCal(); };
loadCal();
function applyCal(d){
  let r=d.roll, p=d.pitch, y=d.yaw, t;
  if(cal.swapRP){ t=r; r=p; p=t; }
  if(cal.swapRY){ t=r; r=y; y=t; }
  if(cal.swapPY){ t=p; p=y; y=t; }
  if(cal.invR) r=-r; if(cal.invP) p=-p; if(cal.invY) y=-y;
  return {r,p,y};
}

// ---- websocket ------------------------------------------------------------
let pkts=0, lastPkt=0, sockOpen=false;

function setStatus(cls, main, sub){
  $('status').className='status '+cls;
  $('st_main').textContent=main; $('st_sub').textContent=sub;
}
// 4 Hz watchdog: green only while packets are actually arriving
setInterval(()=>{
  const ageMs = performance.now()-lastPkt;
  if(sockOpen && ageMs<800){
    setStatus('live','Connected — LIVE', 'streaming from '+location.hostname);
    $('conn').textContent='connected'; $('conn').className='badge ok';
  } else if(sockOpen){
    setStatus('wait','Connected, no data', 'socket open but ESP32 silent');
    $('conn').textContent='no data'; $('conn').className='badge';
  } else {
    setStatus('dead','Disconnected', 'no link to ESP32');
    $('conn').textContent='disconnected'; $('conn').className='badge bad';
  }
}, 250);
setInterval(()=>{ $('rate').textContent=pkts+' Hz'; pkts=0; },1000);

function connect(){
  setStatus('wait','Connecting…','ws://'+location.hostname+':81/');
  const sock = new WebSocket('ws://'+location.hostname+':81/');
  sock.onopen  =()=>{ sockOpen=true; };
  sock.onclose =()=>{ sockOpen=false; setTimeout(connect,1000); };
  sock.onerror =()=>{ sockOpen=false; };
  sock.onmessage=ev=>{ pkts++; lastPkt=performance.now(); update(JSON.parse(ev.data)); };
  $('reset').onclick=()=>{ try{sock.send('z');}catch(e){} };
}
connect();

function update(d){
  // orientation: apply calibration, then feed the canvas renderer
  const c = applyCal(d);
  tgtR=c.r; tgtP=c.p; tgtY=c.y;
  $('o_roll').textContent  = c.r.toFixed(1);
  $('o_pitch').textContent = c.p.toFixed(1);
  $('o_yaw').textContent   = c.y.toFixed(1);

  // accelerometer (m/s^2 from device; show g too)
  const ax=d.ax, ay=d.ay, az=d.az, mag=Math.sqrt(ax*ax+ay*ay+az*az);
  bar('a_x',ax,4*G); bar('a_y',ay,4*G); bar('a_z',az,4*G); barPos('a_m',mag,4*G);
  $('va_x').innerHTML=ax.toFixed(2)+' <small>m/s&sup2; ('+(ax/G).toFixed(2)+'g)</small>';
  $('va_y').innerHTML=ay.toFixed(2)+' <small>m/s&sup2; ('+(ay/G).toFixed(2)+'g)</small>';
  $('va_z').innerHTML=az.toFixed(2)+' <small>m/s&sup2; ('+(az/G).toFixed(2)+'g)</small>';
  $('va_m').innerHTML=mag.toFixed(2)+' <small>m/s&sup2; ('+(mag/G).toFixed(2)+'g)</small>';

  // gyroscope (deg/s from device; show rad/s too)
  bar('g_x',d.gx,500); bar('g_y',d.gy,500); bar('g_z',d.gz,500);
  $('vg_x').innerHTML=d.gx.toFixed(1)+' <small>&deg;/s ('+(d.gx/R2D).toFixed(2)+' rad/s)</small>';
  $('vg_y').innerHTML=d.gy.toFixed(1)+' <small>&deg;/s ('+(d.gy/R2D).toFixed(2)+' rad/s)</small>';
  $('vg_z').innerHTML=d.gz.toFixed(1)+' <small>&deg;/s ('+(d.gz/R2D).toFixed(2)+' rad/s)</small>';

  // temperature
  barPos('t_b', d.temp, 60);
  $('vt').innerHTML=d.temp.toFixed(2)+' <small>&deg;C ('+(d.temp*9/5+32).toFixed(1)+' &deg;F)</small>';
}
</script>
</body>
</html>
)HTML";

// ---------------------------------------------------------------------------
// HANDLERS
// ---------------------------------------------------------------------------
void handleRoot() {
  // no-cache so the browser always pulls the latest page after a re-flash
  http.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  http.send_P(200, "text/html", INDEX_HTML);
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t len) {
  if (type == WStype_TEXT && len > 0 && payload[0] == 'z') {
    roll = pitch = yaw = 0; // browser asked to re-zero the orientation
  }
}

// ---------------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin(21, 22);
  Wire.setClock(400000); // fast I2C for a smooth stream

  mpuOK = mpu.begin(); // patched lib accepts WHO_AM_I 0x70 (MPU6500)
  if (!mpuOK) {
    Serial.println("MPU not found - check wiring / address.");
  } else {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);
    Serial.println("MPU6500 initialised.");
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  delay(200);
  Serial.println();
  Serial.println("===================================================");
  Serial.print("1) On your laptop/phone, join WiFi network:  ");
  Serial.println(AP_SSID);
  Serial.print("   password:  ");
  Serial.println(AP_PASS);
  Serial.print("2) Open this in a browser:  http://");
  Serial.println(WiFi.softAPIP()); // default 192.168.4.1
  Serial.println("===================================================");

  http.on("/", handleRoot);
  http.begin();
  ws.begin();
  ws.onEvent(onWsEvent);

  lastMicros = micros();
}

// ---------------------------------------------------------------------------
// LOOP
// ---------------------------------------------------------------------------
void loop() {
  http.handleClient();
  ws.loop();

  if (!mpuOK)
    return;

  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);

  // complementary filter -> roll / pitch / yaw in degrees
  unsigned long now = micros();
  float dt = (now - lastMicros) / 1e6f;
  lastMicros = now;
  if (dt <= 0 || dt > 0.5f)
    dt = 0.02f; // guard against first-loop / overflow glitches

  float gx = g.gyro.x * 57.29578f; // rad/s -> deg/s
  float gy = g.gyro.y * 57.29578f;
  float gz = g.gyro.z * 57.29578f;
  float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;

  float rollAcc = atan2f(ay, az) * 57.29578f;
  float pitchAcc = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;

  roll = COMP_ALPHA * (roll + gx * dt) + (1 - COMP_ALPHA) * rollAcc;
  pitch = COMP_ALPHA * (pitch + gy * dt) + (1 - COMP_ALPHA) * pitchAcc;
  yaw += gz * dt; // gyro-only, will drift (no magnetometer)
  if (yaw > 180) yaw -= 360;
  if (yaw < -180) yaw += 360;

  static unsigned long lastSend = 0;
  if (millis() - lastSend >= STREAM_INTERVAL_MS) {
    lastSend = millis();
    char buf[320];
    snprintf(buf, sizeof(buf),
             "{\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
             "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
             "\"temp\":%.2f,\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f}",
             ax, ay, az, gx, gy, gz, t.temperature, roll, pitch, yaw);
    ws.broadcastTXT(buf);
  }
}
