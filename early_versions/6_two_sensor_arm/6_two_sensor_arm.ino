/*
 * 6. Two-sensor arm over WiFi
 * --------------------------------------------------------------------------
 * Live web view of TWO linked 3D cylinders that replicate your arm:
 *   - Upper arm  (shoulder -> elbow) driven by the BNO8X  (full quaternion)
 *   - Forearm    (elbow -> wrist)    driven by the MPU6050 (complementary filter)
 * The two IMUs from the FK geometry rig, same wiring, one I2C bus. The ESP32
 * makes its own WiFi network (SoftAP) and hosts a self-contained page (the 3D
 * renderer is built in — no internet, no Three.js).
 *
 * REQUIRED LIBRARIES (Arduino IDE -> Library Manager):
 *   - SparkFun BNO08x Arduino Library   (Adafruit's won't stream on this ESP32)
 *   - Adafruit MPU6050  (patched)  + Adafruit Unified Sensor + Adafruit BusIO
 *   - WebSockets        (by Markus Sattler)
 * WiFi.h / WebServer.h / Wire.h ship with the ESP32 board package.
 *
 * WIRING (BNO now on its OWN I2C bus to dodge shared-bus clock-stretch issues):
 *   MPU6050 (forearm):  GPIO21 -> SDA, GPIO22 -> SCL          [bus 0 / Wire]  @0x68
 *   BNO8X  (upper arm): GPIO25 -> SDA, GPIO26 -> SCL, GPIO4 -> RST [bus 1 / Wire1] @0x4B
 *   both: 3V3 -> 3V3/VCC,  GND -> GND
 *
 * USAGE:
 *   1. Upload. Join WiFi "MusiGlove" (password "change-this-password").
 *   2. Open http://192.168.4.1
 *   3. Hold your arm straight out horizontal, click "Re-zero pose" once.
 *   4. Move your arm — the two cylinders should follow.
 * --------------------------------------------------------------------------
 */

#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <SparkFun_BNO08x_Arduino_Library.h>  // Adafruit's lib won't stream on this ESP32
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ---------------------------------------------------------------------------
// CONFIG
// ---------------------------------------------------------------------------
const char *AP_SSID = "MusiGlove";
const char *AP_PASS = "change-this-password";

const uint8_t BNO_ADDR = 0x4B;          // confirmed by I2C scan on this board
const int8_t  BNO_RESET = 4;            // RST wired to GPIO4 -> reliable hardware reset
const int     BNO_SDA = 25, BNO_SCL = 26; // BNO gets its OWN bus (Wire1)
const uint8_t MPU_ADDR = 0x68;

const float COMP_ALPHA = 0.98f;         // MPU complementary-filter weight
const uint16_t STREAM_INTERVAL_MS = 20; // 50 Hz to the browser
const float YAW_DEADBAND = 1.2f;        // deg/s: ignore gyro noise below this on yaw
#define R2D_F 57.29578f                 // rad/s -> deg/s

// ---------------------------------------------------------------------------
// GLOBALS
// ---------------------------------------------------------------------------
BNO08x            bno;
Adafruit_MPU6050  mpu;
WebServer http(80);
WebSocketsServer ws(81);

float qw = 1, qi = 0, qj = 0, qk = 0;   // BNO orientation quaternion
float mroll = 0, mpitch = 0, myaw = 0;  // MPU fused orientation (deg)
float gxBias = 0, gyBias = 0, gzBias = 0; // resting gyro bias (deg/s)
bool  bnoOK = false, mpuOK = false;
uint16_t bnoHz = 0, bnoEvtCount = 0;      // measured BNO stream rate
unsigned long lastMicros = 0;

// Measure the gyro's resting offset so yaw doesn't crawl while stationary.
void calibrateGyro() {
  const int N = 400;
  double sx = 0, sy = 0, sz = 0;
  for (int i = 0; i < N; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sx += g.gyro.x * R2D_F; sy += g.gyro.y * R2D_F; sz += g.gyro.z * R2D_F;
    delay(2);
  }
  gxBias = sx / N; gyBias = sy / N; gzBias = sz / N;
  Serial.print("Gyro bias (deg/s): ");
  Serial.print(gxBias, 3); Serial.print(", ");
  Serial.print(gyBias, 3); Serial.print(", ");
  Serial.println(gzBias, 3);
}

void enableBnoReports() {
  // ROTATION_VECTOR: full fused orientation (SparkFun API, interval in ms).
  bno.enableRotationVector(20); // 50 Hz
}

// ---------------------------------------------------------------------------
// WEB PAGE
// ---------------------------------------------------------------------------
const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MusiGlove Arm Visualizer</title>
<style>
  :root{--bg:#0d1117;--panel:#161b22;--line:#30363d;--txt:#c9d1d9;--mut:#8b949e;
        --up:#58a6ff;--fo:#f0883e;--accent:#d29922;--ok:#56d364;--bad:#ff5d5d}
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:var(--bg);color:var(--txt);font-family:ui-monospace,Menlo,Consolas,monospace;
       display:flex;flex-direction:column;height:100vh;overflow:hidden}
  header{display:flex;align-items:center;gap:12px;padding:10px 16px;border-bottom:1px solid var(--line);
         background:var(--panel)}
  header h1{font-size:15px;font-weight:600;letter-spacing:.5px}
  .badge{font-size:12px;padding:3px 9px;border-radius:20px;background:#21262d;color:var(--mut)}
  .badge.ok{background:#13261a;color:var(--ok)} .badge.bad{background:#2d1618;color:var(--bad)}
  .spacer{flex:1}
  button{background:#21262d;color:var(--txt);border:1px solid var(--line);border-radius:6px;
         padding:6px 12px;font:inherit;font-size:12px;cursor:pointer}
  button:hover{border-color:var(--accent);color:#fff}
  main{flex:1;display:flex;min-height:0}
  #scene{flex:1;min-width:0;position:relative}
  #hint{position:absolute;bottom:8px;left:10px;font-size:11px;color:var(--mut)}
  aside{width:300px;border-left:1px solid var(--line);background:var(--panel);
        overflow-y:auto;padding:14px}
  @media(max-width:760px){main{flex-direction:column}aside{width:auto;border-left:none;
        border-top:1px solid var(--line)}}
  .sec{font-size:11px;text-transform:uppercase;letter-spacing:1px;color:var(--mut);margin:14px 0 8px}
  .sec:first-child{margin-top:0}
  .seg{display:flex;align-items:center;gap:8px;margin:8px 0;font-size:13px}
  .swatch{width:12px;height:12px;border-radius:3px;flex:none}
  .up{color:var(--up)} .fo{color:var(--fo)}
  .kv{display:grid;grid-template-columns:auto 1fr;gap:4px 10px;font-size:12px;margin-top:4px}
  .kv .k{color:var(--mut)} .kv .v{text-align:right;font-variant-numeric:tabular-nums}
  .status{display:flex;align-items:center;gap:10px;padding:10px 12px;border-radius:8px;
          border:1px solid var(--line);background:#0d1117;margin-bottom:6px}
  .status .dot{width:11px;height:11px;border-radius:50%;background:var(--mut);flex:none}
  .status.live .dot{background:var(--ok)} .status.dead .dot{background:var(--bad)}
  .status .st{font-size:13px;font-weight:600}
  .ctl{display:flex;flex-direction:column;gap:7px}
  .ctl label{display:flex;align-items:center;gap:8px;font-size:12px;cursor:pointer}
  .ctl input{width:14px;height:14px;accent-color:var(--accent);cursor:pointer}
  .note{font-size:11px;color:var(--mut);line-height:1.5}
</style>
</head>
<body>
<header>
  <h1>MusiGlove &middot; Arm</h1>
  <span id="conn" class="badge bad">disconnected</span>
  <span id="rate" class="badge">0 Hz</span>
  <div class="spacer"></div>
  <button id="rezero">Re-zero pose</button>
</header>
<main>
  <div id="scene"><div id="hint">drag to orbit &middot; scroll to zoom &middot; hold arm level &amp; click Re-zero</div></div>
  <aside>
    <div class="sec">Connection</div>
    <div id="status" class="status dead"><span class="dot"></span>
      <div><div class="st" id="st_main">Disconnected</div></div>
    </div>

    <div class="sec">Segments</div>
    <div class="seg up"><span class="swatch" style="background:#58a6ff"></span>Upper arm &mdash; BNO8X <span id="s_bno" class="badge bad" style="margin-left:auto">off</span></div>
    <div class="seg fo"><span class="swatch" style="background:#f0883e"></span>Forearm &mdash; MPU6050 <span id="s_mpu" class="badge bad" style="margin-left:auto">off</span></div>

    <div class="sec">Upper arm (quaternion &rarr; &deg;)</div>
    <div class="kv"><span class="k">roll</span><span class="v" id="u_r">0</span>
      <span class="k">pitch</span><span class="v" id="u_p">0</span>
      <span class="k">yaw</span><span class="v" id="u_y">0</span></div>

    <div class="sec">Forearm (MPU &deg;)</div>
    <div class="kv"><span class="k">roll</span><span class="v" id="f_r">0</span>
      <span class="k">pitch</span><span class="v" id="f_p">0</span>
      <span class="k">yaw*</span><span class="v" id="f_y">0</span></div>

    <div class="sec">Axis fix — forearm</div>
    <div class="ctl">
      <label><input type="checkbox" id="fUseRoll"> Up/down uses <b>roll</b> (default: pitch)</label>
      <label><input type="checkbox" id="fv"> Invert up/down</label>
      <label><input type="checkbox" id="fh"> Invert left/right</label>
    </div>
    <div class="sec">Axis fix — upper arm</div>
    <div class="ctl">
      <label><input type="checkbox" id="ui"> Invert pitch</label>
      <label><input type="checkbox" id="uy"> Invert yaw</label>
    </div>

    <div class="sec">Note</div>
    <div class="note">Hold your arm straight out level and click <b>Re-zero pose</b> to make that the
      reference. *Forearm yaw is MPU gyro-only (no magnetometer) and will slowly drift.</div>
  </aside>
</main>

<script>
const DEG=Math.PI/180, R2D=57.29578;

// ---- vector / matrix / quaternion helpers ---------------------------------
const add=(a,b)=>[a[0]+b[0],a[1]+b[1],a[2]+b[2]];
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
function norm(v){const l=Math.hypot(v[0],v[1],v[2])||1;return [v[0]/l,v[1]/l,v[2]/l];}
const mV=(m,v)=>[m[0][0]*v[0]+m[0][1]*v[1]+m[0][2]*v[2],
                 m[1][0]*v[0]+m[1][1]*v[1]+m[1][2]*v[2],
                 m[2][0]*v[0]+m[2][1]*v[1]+m[2][2]*v[2]];
function mM(a,b){const r=[[0,0,0],[0,0,0],[0,0,0]];
  for(let i=0;i<3;i++)for(let j=0;j<3;j++)for(let k=0;k<3;k++)r[i][j]+=a[i][k]*b[k][j];return r;}
const qMul=(a,b)=>[a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
                   a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
                   a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
                   a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
const qConj=q=>[q[0],-q[1],-q[2],-q[3]];
function qNorm(q){const l=Math.hypot(q[0],q[1],q[2],q[3])||1;return [q[0]/l,q[1]/l,q[2]/l,q[3]/l];}
function qToM(q){const [w,x,y,z]=q;return [
  [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)],
  [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)],
  [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)]];}
function qToEuler(q){const [w,x,y,z]=q;
  const roll=Math.atan2(2*(w*x+y*z),1-2*(x*x+y*y))*R2D;
  let sp=2*(w*y-z*x); sp=Math.max(-1,Math.min(1,sp));
  const pitch=Math.asin(sp)*R2D;
  const yaw=Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))*R2D;
  return [roll,pitch,yaw];}
function Rz(d){d*=DEG;const c=Math.cos(d),s=Math.sin(d);return[[c,-s,0],[s,c,0],[0,0,1]];}
function Ry(d){d*=DEG;const c=Math.cos(d),s=Math.sin(d);return[[c,0,s],[0,1,0],[-s,0,c]];}
function eulerM(r,p,y){r*=DEG;p*=DEG;y*=DEG;
  const cr=Math.cos(r),sr=Math.sin(r),cp=Math.cos(p),sp=Math.sin(p),cy=Math.cos(y),sy=Math.sin(y);
  const Rz=[[cr,-sr,0],[sr,cr,0],[0,0,1]];
  const Rx=[[1,0,0],[0,cp,-sp],[0,sp,cp]];
  const Ry=[[cy,0,sy],[0,1,0],[-sy,0,cy]];
  return mM(Ry,mM(Rx,Rz));}

// ---- geometry: two cylinders along local +X -------------------------------
const Lu=2.2, Lf=2.4, RAD=0.30, NSEG=16;
function buildCyl(L,r,N){
  const v=[];
  for(let k=0;k<N;k++){const a=2*Math.PI*k/N; v.push([0,r*Math.cos(a),r*Math.sin(a)]);}
  for(let k=0;k<N;k++){const a=2*Math.PI*k/N; v.push([L,r*Math.cos(a),r*Math.sin(a)]);}
  const faces=[];
  for(let k=0;k<N;k++){const n=(k+1)%N; faces.push([k,n,N+n,N+k]);}
  const bc=[]; for(let k=N-1;k>=0;k--) bc.push(k); faces.push(bc);
  const tc=[]; for(let k=0;k<N;k++) tc.push(N+k); faces.push(tc);
  return {v,faces};
}
const cylU=buildCyl(Lu,RAD,NSEG), cylF=buildCyl(Lf,RAD*0.85,NSEG);
const LIGHT=norm([0.35,0.85,0.4]);
const PIVOT=[-(Lu+Lf)/2,0,0];   // shift so the arm is centred at rest

// ---- canvas 3D (canvas 2D, no libs) ---------------------------------------
const host=document.getElementById('scene');
const cv=document.createElement('canvas'); cv.style.display='block'; host.appendChild(cv);
const ctx=cv.getContext('2d');
let viewAz=0.6, viewEl=0.35, zoom=1, drag=false, px=0, py=0;
cv.addEventListener('pointerdown',e=>{drag=true;px=e.clientX;py=e.clientY});
addEventListener('pointerup',()=>drag=false);
addEventListener('pointermove',e=>{if(!drag)return;
  viewAz+=(e.clientX-px)*0.01; viewEl+=(e.clientY-py)*0.01;
  viewEl=Math.max(-1.4,Math.min(1.4,viewEl)); px=e.clientX; py=e.clientY;});
cv.addEventListener('wheel',e=>{e.preventDefault();
  zoom=Math.max(0.4,Math.min(2.5,zoom*(1-e.deltaY*0.001)));},{passive:false});
function resize(){cv.width=host.clientWidth; cv.height=host.clientHeight;}
addEventListener('resize',resize); resize();

function view(p){let [x,y,z]=p,c,s;
  c=Math.cos(viewAz);s=Math.sin(viewAz);[x,z]=[x*c+z*s,-x*s+z*c];
  c=Math.cos(viewEl);s=Math.sin(viewEl);[y,z]=[y*c-z*s,y*s+z*c];
  return [x,y,z];}

// ---- live orientation state -----------------------------------------------
let qCur=[1,0,0,0], qRef=[1,0,0,0];         // BNO quaternion + reference
let fR=0,fP=0,fY=0, fRefR=0,fRefP=0,fRefY=0; // MPU euler + reference
let sQ=[1,0,0,0], sfR=0,sfP=0,sfY=0;         // smoothed (displayed)
const $=id=>document.getElementById(id);

function draw(){
  const w=cv.width,h=cv.height,cx=w/2,cy=h/2,scale=Math.min(w,h)/9*zoom;
  ctx.fillStyle='#0d1117'; ctx.fillRect(0,0,w,h);

  // smooth toward targets
  const qEff=qNorm(qMul(qConj(qRef),qCur));
  for(let k=0;k<4;k++) sQ[k]+=(qEff[k]-sQ[k])*0.4; sQ=qNorm(sQ);
  sfR+=((fR-fRefR)-sfR)*0.4; sfP+=((fP-fRefP)-sfP)*0.4;
  sfY+=((((fY-fRefY-sfY)%360)+540)%360-180)*0.4;

  // upper-arm matrix from BNO; optional axis inverts via a sign matrix
  let R1=qToM(sQ);
  if($('ui').checked||$('uy').checked){
    const sgnP=$('ui').checked?-1:1, sgnY=$('uy').checked?-1:1;
    R1=mM([[1,0,0],[0,sgnP,0],[0,0,sgnY]],R1);
  }
  // forearm: map the elbow-bend angle to a VISIBLE vertical tilt (Rz) of the
  // +X cylinder, and yaw to a horizontal swing (Ry) — no invisible self-spin.
  let vert=$('fUseRoll').checked ? sfR : sfP;   // which MPU angle is "up/down"
  let az=sfY;
  if($('fv').checked) vert=-vert;
  if($('fh').checked) az=-az;
  const R2=mM(Ry(az),Rz(vert));

  const S=[0,0,0];
  const E=mV(R1,[Lu,0,0]);
  const W=add(E,mV(R2,[Lf,0,0]));
  const sp=p=>{const r=view(add(p,PIVOT));return [cx+r[0]*scale,cy-r[1]*scale,r[2]];};

  // ground grid
  ctx.strokeStyle='rgba(255,255,255,.06)'; ctx.lineWidth=1;
  for(let i=-6;i<=6;i++){
    let a=sp([i,-1.6,-6]),b=sp([i,-1.6,6]);
    ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);ctx.stroke();
    let c=sp([-6,-1.6,i]),d=sp([6,-1.6,i]);
    ctx.beginPath();ctx.moveTo(c[0],c[1]);ctx.lineTo(d[0],d[1]);ctx.stroke();
  }

  // collect faces from both cylinders, painter-sort together
  const segs=[{cyl:cylU,R:R1,off:S,col:[88,166,255]},
              {cyl:cylF,R:R2,off:E,col:[240,136,62]}];
  const polys=[];
  for(const s of segs){
    const wv=s.cyl.v.map(p=>add(s.off,mV(s.R,p)));
    const sv=wv.map(sp);
    for(const f of s.cyl.faces){
      const n=norm(cross(sub(wv[f[1]],wv[f[0]]),sub(wv[f[2]],wv[f[0]])));
      const b=0.4+0.6*Math.max(0,dot(n,LIGHT));
      const col='rgb('+((s.col[0]*b)|0)+','+((s.col[1]*b)|0)+','+((s.col[2]*b)|0)+')';
      let z=0; for(const i of f) z+=sv[i][2]; z/=f.length;
      polys.push({f,sv,col,z});
    }
  }
  polys.sort((a,b)=>a.z-b.z).forEach(pl=>{
    ctx.beginPath(); ctx.moveTo(pl.sv[pl.f[0]][0],pl.sv[pl.f[0]][1]);
    for(let k=1;k<pl.f.length;k++) ctx.lineTo(pl.sv[pl.f[k]][0],pl.sv[pl.f[k]][1]);
    ctx.closePath(); ctx.fillStyle=pl.col; ctx.fill();
    ctx.strokeStyle='rgba(0,0,0,.28)'; ctx.lineWidth=1; ctx.stroke();
  });

  // joints
  const joint=(p,c)=>{const q=sp(p); ctx.beginPath(); ctx.arc(q[0],q[1],5,0,7); ctx.fillStyle=c; ctx.fill();};
  joint(S,'#e6edf3'); joint(E,'#d29922'); joint(W,'#56d364');

  // readouts
  const ue=qToEuler(sQ);
  $('u_r').textContent=ue[0].toFixed(1); $('u_p').textContent=ue[1].toFixed(1); $('u_y').textContent=ue[2].toFixed(1);
  $('f_r').textContent=sfR.toFixed(1); $('f_p').textContent=sfP.toFixed(1); $('f_y').textContent=sfY.toFixed(1);
}
(function loop(){requestAnimationFrame(loop); draw();})();

// ---- websocket ------------------------------------------------------------
let pkts=0,lastPkt=0,sockOpen=false;
setInterval(()=>{
  const age=performance.now()-lastPkt;
  if(sockOpen&&age<800){$('status').className='status live';$('st_main').textContent='Connected — LIVE';
    $('conn').textContent='connected';$('conn').className='badge ok';}
  else{$('status').className='status dead';$('st_main').textContent=sockOpen?'No data':'Disconnected';
    $('conn').textContent=sockOpen?'no data':'disconnected';$('conn').className='badge bad';}
},250);
setInterval(()=>{$('rate').textContent=pkts+' Hz';pkts=0;},1000);

function connect(){
  const sock=new WebSocket('ws://'+location.hostname+':81/');
  sock.onopen=()=>sockOpen=true;
  sock.onclose=()=>{sockOpen=false;setTimeout(connect,1000);};
  sock.onerror=()=>sockOpen=false;
  sock.onmessage=ev=>{pkts++;lastPkt=performance.now();update(JSON.parse(ev.data));};
}
connect();

function update(d){
  qCur=qNorm([d.qw,d.qi,d.qj,d.qk]);
  fR=d.roll; fP=d.pitch; fY=d.yaw;
  // badge shows the actual BNO stream rate: "0 Hz" = connected but NOT streaming
  const bhz=d.bhz||0;
  $('s_bno').textContent = d.bno ? (bhz+' Hz') : 'off';
  $('s_bno').className='badge '+(d.bno&&bhz>0?'ok':'bad');
  $('s_mpu').textContent=d.mpu?'on':'off'; $('s_mpu').className='badge '+(d.mpu?'ok':'bad');
}

$('rezero').onclick=()=>{ qRef=qCur.slice(); fRefR=fR; fRefP=fP; fRefY=fY; };

// remember the axis-fix toggles across reloads
['ui','uy','fUseRoll','fv','fh'].forEach(k=>{ const el=$(k);
  el.checked = localStorage.getItem('mg_'+k)==='1';
  el.addEventListener('change',()=>localStorage.setItem('mg_'+k, el.checked?'1':'0'));
});
</script>
</body>
</html>
)HTML";

// ---------------------------------------------------------------------------
// HANDLERS
// ---------------------------------------------------------------------------
void handleRoot() {
  http.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  http.send_P(200, "text/html", INDEX_HTML);
}

// ---------------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);

  Wire.begin(21, 22);      // BNO on the main bus (GPIO21/22), MPU disconnected for this test
  Wire.setClock(100000);
  Wire.setTimeOut(250);
  delay(200);              // let the BNO finish its power-on boot before we probe

  for (int i = 0; i < 5 && !bnoOK; i++) {
    bnoOK = bno.begin(BNO_ADDR, Wire, -1, BNO_RESET); // (addr, bus, INT=none, RST=GPIO4)
    if (!bnoOK) { Serial.println("BNO8X begin failed, retrying..."); delay(250); }
  }
  if (bnoOK) { enableBnoReports(); Serial.println("BNO8X initialised."); }
  else       Serial.println("BNO8X not found @0x4B — will keep retrying in loop.");

  mpuOK = mpu.begin(MPU_ADDR, &Wire);
  if (mpuOK) {
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_94_HZ);
    Serial.println("MPU6050 initialised. Keep sensors STILL — calibrating gyro...");
    calibrateGyro();
  } else Serial.println("MPU6050 not found @0x68.");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  delay(200);
  Serial.print("Join WiFi '"); Serial.print(AP_SSID);
  Serial.print("' (pass "); Serial.print(AP_PASS);
  Serial.print("), open http://"); Serial.println(WiFi.softAPIP());

  http.on("/", handleRoot);
  http.begin();
  ws.begin();

  lastMicros = micros();
}

// ---------------------------------------------------------------------------
// LOOP
// ---------------------------------------------------------------------------
void loop() {
  http.handleClient();
  ws.loop();

  // --- BNO: if it never came up, keep retrying so it self-heals ---
  if (!bnoOK) {
    static uint32_t lastTry = 0;
    if (millis() - lastTry > 1000) {
      lastTry = millis();
      bnoOK = bno.begin(BNO_ADDR, Wire, -1, BNO_RESET);
      if (bnoOK) { enableBnoReports(); Serial.println("BNO8X connected (loop retry)."); }
    }
  }

  // --- BNO: drain ALL available orientation events this loop (SparkFun API) ---
  if (bnoOK) {
    if (bno.wasReset()) enableBnoReports();
    int guard = 0;
    while (bno.getSensorEvent()) {
      if (bno.getSensorEventID() == SENSOR_REPORTID_ROTATION_VECTOR) {
        qw = bno.getQuatReal();
        qi = bno.getQuatI();
        qj = bno.getQuatJ();
        qk = bno.getQuatK();
        bnoEvtCount++;
      }
      if (++guard >= 12) break;
    }
  }
  // measure BNO stream rate once a second (0 Hz = connected but not streaming)
  static uint32_t bnoWin = 0;
  if (millis() - bnoWin >= 1000) { bnoWin = millis(); bnoHz = bnoEvtCount; bnoEvtCount = 0; }

  // --- MPU: complementary filter -> roll/pitch/yaw ---
  if (mpuOK) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    unsigned long now = micros();
    float dt = (now - lastMicros) / 1e6f;
    lastMicros = now;
    if (dt <= 0 || dt > 0.5f) dt = 0.02f;

    float gx = g.gyro.x * R2D_F - gxBias;   // bias-corrected gyro (deg/s)
    float gy = g.gyro.y * R2D_F - gyBias;
    float gz = g.gyro.z * R2D_F - gzBias;
    float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;
    float rollAcc  = atan2f(ay, az) * R2D_F;
    float pitchAcc = atan2f(-ax, sqrtf(ay * ay + az * az)) * R2D_F;
    mroll  = COMP_ALPHA * (mroll + gx * dt) + (1 - COMP_ALPHA) * rollAcc;
    mpitch = COMP_ALPHA * (mpitch + gy * dt) + (1 - COMP_ALPHA) * pitchAcc;
    if (fabsf(gz) < YAW_DEADBAND) gz = 0; // deadband kills resting yaw crawl
    myaw  += gz * dt;
    if (myaw > 180) myaw -= 360;
    if (myaw < -180) myaw += 360;
  }

  // --- stream to browser at 50 Hz ---
  static unsigned long lastSend = 0;
  if (millis() - lastSend >= STREAM_INTERVAL_MS) {
    lastSend = millis();
    char buf[240];
    snprintf(buf, sizeof(buf),
             "{\"qw\":%.4f,\"qi\":%.4f,\"qj\":%.4f,\"qk\":%.4f,"
             "\"roll\":%.2f,\"pitch\":%.2f,\"yaw\":%.2f,"
             "\"bno\":%d,\"mpu\":%d,\"bhz\":%d}",
             qw, qi, qj, qk, mroll, mpitch, myaw, bnoOK ? 1 : 0, mpuOK ? 1 : 0, bnoHz);
    ws.broadcastTXT(buf);
  }
}
