/*
  6-Servo Robotic Arm  |  ESP32 + PCA9685 + Web Interface
  ---------------------------------------------------------
  Wiring:
    ESP32 3.3V   -> PCA9685 VCC
    ESP32 GND    -> PCA9685 GND
    ESP32 GPIO21 -> PCA9685 SDA
    ESP32 GPIO22 -> PCA9685 SCL
    External 5V-6V supply (3A or more) -> PCA9685 V+ (green terminal block)
    External supply GND must be shared with ESP32 GND (very important)
    Servos connect to channels 0..5

  Library (install from Library Manager):
    - Adafruit PWM Servo Driver Library

  Usage:
    1) Upload this sketch.
    2) Connect to the WiFi network:  RobotArm   password: 12345678
    3) Open the browser at:  http://192.168.4.1
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>

// ---------- WiFi settings (Access Point mode) ----------
const char* AP_SSID = "RobotArm";
const char* AP_PASS = "12345678";   // at least 8 characters

// ---------- Servo settings ----------
#define NUM_SERVOS   6
#define ANGLE_MIN    5
#define ANGLE_MAX    175
#define SERVO_MIN    102    // pulse at 0 degrees   (~500 us, out of 4096 ticks)
#define SERVO_MAX    512    // pulse at 180 degrees (~2500 us)
#define MOVE_DELAY   12     // ms per degree step (smaller = faster)
#define MAX_POSES    20

Adafruit_PWMServoDriver pwm(0x40);
WebServer server(80);
Preferences prefs;

uint8_t curAngle[NUM_SERVOS];
uint8_t tgtAngle[NUM_SERVOS];
uint8_t poses[MAX_POSES][NUM_SERVOS];
uint8_t poseCount = 0;

bool playing = false;
uint8_t playIdx = 0;
bool pauseSet = false;
unsigned long waitUntil = 0;
unsigned long lastMove = 0;

// ---------- Web page ----------
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en" dir="ltr">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Robot Arm Control</title>
<style>
:root{
  --bg:#0d1117; --panel:#161b22; --panel2:#1c2330; --line:#30363d;
  --text:#e6edf3; --muted:#8b949e;
  --cyan:#39d0ff; --green:#3fb950; --purple:#a371f7; --orange:#ff9f43; --red:#ff5d5d; --pink:#ff6ac1;
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;background:radial-gradient(circle at 20% 0%,#16213a 0%,var(--bg) 55%);color:var(--text);
  font-family:"Segoe UI",Tahoma,sans-serif;min-height:100vh;padding:16px}
.wrap{max-width:720px;margin:auto}
header{display:flex;align-items:center;justify-content:space-between;margin-bottom:14px;gap:10px;flex-wrap:wrap}
h1{margin:0;font-size:1.3rem;font-weight:700;letter-spacing:.5px}
h1 span{color:var(--cyan)}
.tag{font-family:Consolas,monospace;font-size:.75rem;color:var(--green);border:1px solid var(--green);
  padding:3px 10px;border-radius:20px}
.toolbar{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:14px}
.btn{border:1px solid var(--line);background:var(--panel2);color:var(--text);padding:10px 14px;border-radius:10px;
  font-size:.9rem;cursor:pointer;font-family:inherit;transition:.15s}
.btn:active{transform:scale(.96)}
.btn.save{border-color:var(--green);color:var(--green)}
.btn.play{border-color:var(--cyan);color:var(--cyan)}
.btn.stop{border-color:var(--orange);color:var(--orange)}
.btn.home{border-color:var(--purple);color:var(--purple)}
.btn.clear{border-color:var(--red);color:var(--red)}
.btn:hover{background:#243044}
.info{font-family:Consolas,monospace;font-size:.8rem;color:var(--muted);margin-bottom:12px;display:flex;
  justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px}
.step{display:flex;gap:6px;align-items:center}
.step button{background:var(--panel2);border:1px solid var(--line);color:var(--muted);padding:5px 12px;border-radius:8px;
  cursor:pointer;font-family:Consolas,monospace}
.step button.on{border-color:var(--cyan);color:var(--cyan)}
.card{background:var(--panel);border:1px solid var(--line);border-radius:16px;padding:14px 16px;margin-bottom:10px;
  display:grid;grid-template-columns:auto 1fr auto;gap:14px;align-items:center;border-left:4px solid var(--c)}
.name{font-family:Consolas,monospace;font-weight:700;color:var(--c);min-width:92px}
.name small{display:block;color:var(--muted);font-weight:400;font-size:.7rem}
.bar{height:10px;background:#0b0f16;border-radius:10px;overflow:hidden;position:relative}
.fill{height:100%;background:linear-gradient(90deg,var(--c),#fff3);width:50%;transition:width .12s}
.val{font-family:Consolas,monospace;font-size:1.5rem;font-weight:700;text-align:center;color:var(--text);margin-top:4px}
.val em{font-style:normal;font-size:.8rem;color:var(--muted)}
.ctrl{display:flex;gap:8px}
.ctrl button{width:54px;height:54px;border-radius:14px;border:1px solid var(--c);background:transparent;color:var(--c);
  font-size:1.6rem;cursor:pointer;user-select:none;touch-action:manipulation;transition:.12s}
.ctrl button:active{background:var(--c);color:#0d1117;transform:scale(.93)}
footer{text-align:center;color:var(--muted);font-size:.72rem;margin-top:14px;font-family:Consolas,monospace}
#toast{position:fixed;bottom:20px;left:50%;transform:translateX(-50%) translateY(80px);background:var(--panel2);
  border:1px solid var(--cyan);color:var(--cyan);padding:10px 20px;border-radius:12px;transition:.3s;font-size:.85rem}
#toast.show{transform:translateX(-50%) translateY(0)}
</style>
</head>
<body>
<div class="wrap">
  <header>
    <h1>&#129470; <span>ROBOT ARM</span> Controller</h1>
    <div class="tag" id="status">&#9679; ESP32 + PCA9685</div>
  </header>

  <div class="toolbar">
    <button class="btn save" onclick="act('save','Pose saved to memory')">&#128190; Save Pose</button>
    <button class="btn play" onclick="act('play','Playing saved poses')">&#9654; Play</button>
    <button class="btn stop" onclick="act('stop','Stopped')">&#9209; Stop</button>
    <button class="btn home" onclick="act('home','Returning to 90&deg;')">&#127968; Home 90&deg;</button>
    <button class="btn clear" onclick="if(confirm('Delete all saved poses?'))act('clear','Memory cleared')">&#128465; Clear</button>
  </div>

  <div class="info">
    <span>Saved poses: <b id="poses" style="color:var(--green)">0</b> / 20</span>
    <div class="step">Step:
      <button onclick="setStep(1,this)" class="on">1&deg;</button>
      <button onclick="setStep(5,this)">5&deg;</button>
      <button onclick="setStep(10,this)">10&deg;</button>
    </div>
  </div>

  <div id="list"></div>
  <footer>Limits: 5&deg; to 175&deg; &nbsp;|&nbsp; Press and hold a button for continuous movement</footer>
</div>
<div id="toast"></div>

<script>
const MIN=5, MAX=175;
const colors=['#39d0ff','#3fb950','#a371f7','#ff9f43','#ff6ac1','#ffd93d'];
const names=['Base','Shoulder','Elbow','Wrist','Wrist Rot','Gripper'];
let step=1, angles=[90,90,90,90,90,90], timer=null, rep=null, holding=false;

const list=document.getElementById('list');
for(let i=0;i<6;i++){
  list.insertAdjacentHTML('beforeend',`
  <div class="card" style="--c:${colors[i]}">
    <div class="name">Servo ${i}<small>${names[i]}</small></div>
    <div>
      <div class="bar"><div class="fill" id="f${i}"></div></div>
      <div class="val"><span id="v${i}">90</span><em>&deg;</em></div>
    </div>
    <div class="ctrl">
      <button data-i="${i}" data-d="-1">&minus;</button>
      <button data-i="${i}" data-d="1">+</button>
    </div>
  </div>`);
}

function render(){
  for(let i=0;i<6;i++){
    document.getElementById('v'+i).textContent=angles[i];
    document.getElementById('f'+i).style.width=((angles[i]-MIN)/(MAX-MIN)*100)+'%';
  }
}
function setStep(s,el){
  step=s;
  document.querySelectorAll('.step button').forEach(b=>b.classList.remove('on'));
  el.classList.add('on');
}

function move(i,d){
  const n=Math.max(MIN,Math.min(MAX,angles[i]+d*step));
  if(n===angles[i])return;
  angles[i]=n; render();
  fetch(`/api/set?id=${i}&a=${n}`).catch(()=>{});
}

document.querySelectorAll('.ctrl button').forEach(b=>{
  const i=+b.dataset.i, d=+b.dataset.d;
  const start=e=>{
    e.preventDefault(); holding=true; move(i,d);
    timer=setTimeout(()=>{rep=setInterval(()=>move(i,d),90)},400);
  };
  const stop=()=>{holding=false; clearTimeout(timer); clearInterval(rep);};
  b.addEventListener('touchstart',start,{passive:false});
  b.addEventListener('mousedown',start);
  ['touchend','touchcancel','mouseup','mouseleave'].forEach(ev=>b.addEventListener(ev,stop));
});

function toast(t){
  const e=document.getElementById('toast');
  e.textContent=t; e.classList.add('show');
  setTimeout(()=>e.classList.remove('show'),1800);
}

async function act(a,msg){
  try{await fetch('/api/'+a); toast(msg);}catch(e){toast('Connection error');}
  sync();
}
async function sync(){
  if(holding)return;
  try{
    const r=await (await fetch('/api/state')).json();
    angles=r.a; document.getElementById('poses').textContent=r.n; render();
    document.getElementById('status').style.color='';
  }catch(e){document.getElementById('status').style.color='var(--red)';}
}
sync(); setInterval(sync,2000);
</script>
</body>
</html>
)rawliteral";

// ---------- Servo helpers ----------
void writeServo(uint8_t ch, uint8_t angle) {
  uint16_t pulse = map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
  pwm.setPWM(ch, 0, pulse);
}

uint8_t clampAngle(int a) {
  if (a < ANGLE_MIN) return ANGLE_MIN;
  if (a > ANGLE_MAX) return ANGLE_MAX;
  return (uint8_t)a;
}

bool allReached() {
  for (int i = 0; i < NUM_SERVOS; i++)
    if (curAngle[i] != tgtAngle[i]) return false;
  return true;
}

// Move every servo one degree toward its target (smooth motion)
void updateServos() {
  if (millis() - lastMove < MOVE_DELAY) return;
  lastMove = millis();
  for (int i = 0; i < NUM_SERVOS; i++) {
    if (curAngle[i] < tgtAngle[i]) curAngle[i]++;
    else if (curAngle[i] > tgtAngle[i]) curAngle[i]--;
    else continue;
    writeServo(i, curAngle[i]);
  }
}

// Play saved poses in a loop, pausing 500 ms at each pose
void updatePlayback() {
  if (!playing || poseCount == 0) return;
  if (!allReached()) { pauseSet = false; return; }
  if (!pauseSet) { waitUntil = millis() + 500; pauseSet = true; return; }
  if (millis() < waitUntil) return;
  for (int i = 0; i < NUM_SERVOS; i++) tgtAngle[i] = poses[playIdx][i];
  playIdx = (playIdx + 1) % poseCount;
  pauseSet = false;
}

// ---------- Persistent memory (flash) ----------
void loadPoses() {
  prefs.begin("arm", true);
  poseCount = prefs.getUChar("n", 0);
  if (poseCount > MAX_POSES) poseCount = 0;
  if (poseCount) prefs.getBytes("poses", poses, sizeof(poses));
  prefs.end();
}

void savePoses() {
  prefs.begin("arm", false);
  prefs.putUChar("n", poseCount);
  prefs.putBytes("poses", poses, sizeof(poses));
  prefs.end();
}

// ---------- HTTP handlers ----------
void handleRoot() { server.send_P(200, "text/html; charset=utf-8", INDEX_HTML); }

void handleState() {
  String j = "{\"a\":[";
  for (int i = 0; i < NUM_SERVOS; i++) { j += tgtAngle[i]; if (i < NUM_SERVOS - 1) j += ","; }
  j += "],\"n\":" + String(poseCount) + ",\"p\":" + (playing ? "true" : "false") + "}";
  server.send(200, "application/json", j);
}

void handleSet() {
  if (!server.hasArg("id") || !server.hasArg("a")) { server.send(400, "text/plain", "bad request"); return; }
  int id = server.arg("id").toInt();
  if (id < 0 || id >= NUM_SERVOS) { server.send(400, "text/plain", "bad id"); return; }
  playing = false;
  tgtAngle[id] = clampAngle(server.arg("a").toInt());
  server.send(200, "text/plain", "ok");
}

void handleSave() {
  if (poseCount >= MAX_POSES) { server.send(200, "text/plain", "full"); return; }
  for (int i = 0; i < NUM_SERVOS; i++) poses[poseCount][i] = tgtAngle[i];
  poseCount++;
  savePoses();
  server.send(200, "text/plain", "ok");
}

void handlePlay() {
  if (poseCount == 0) { server.send(200, "text/plain", "empty"); return; }
  playing = true; playIdx = 0; pauseSet = false;
  server.send(200, "text/plain", "ok");
}

void handleStop() {
  playing = false;
  for (int i = 0; i < NUM_SERVOS; i++) tgtAngle[i] = curAngle[i];
  server.send(200, "text/plain", "ok");
}

void handleHome() {
  playing = false;
  for (int i = 0; i < NUM_SERVOS; i++) tgtAngle[i] = 90;
  server.send(200, "text/plain", "ok");
}

void handleClear() {
  poseCount = 0; playing = false;
  savePoses();
  server.send(200, "text/plain", "ok");
}

// ---------- setup / loop ----------
void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  for (int i = 0; i < NUM_SERVOS; i++) {
    curAngle[i] = tgtAngle[i] = 90;
    writeServo(i, 90);
  }
  loadPoses();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/api/state", handleState);
  server.on("/api/set", handleSet);
  server.on("/api/save", handleSave);
  server.on("/api/play", handlePlay);
  server.on("/api/stop", handleStop);
  server.on("/api/home", handleHome);
  server.on("/api/clear", handleClear);
  server.begin();
}

void loop() {
  server.handleClient();
  updatePlayback();
  updateServos();
}