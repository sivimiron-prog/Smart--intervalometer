/*
  XIAO ESP32-C3 Smart Intervalometer
  ----------------------------------
  - Creates its own Wi-Fi network; control everything from your phone's browser
  - Normal mode (camera sets exposure) or Bulb-ramping mode (XIAO times exposure,
    ramping from a start to an end exposure: sunset -> night)
      * Ramp by stops (default): each shot is the same fraction of a stop brighter,
        which matches how light fades. Or linear: same number of seconds per shot.
      * Hold start for N shots, ramp over M shots, then hold at the end exposure
  - Optional focus pre-press (wakes camera / AF before each shot)
  - Two camera links, chosen on the web page:
      * Cable  (EOS 6D and other cameras with a remote port) via 2x PC817
      * Bluetooth (EOS M50 and other BR-E1 compatible cameras): the XIAO acts
        like Canon's BR-E1 remote, no wires needed
  - Two ways to control it from the phone:
      * Phone app (Chrome on Android): https://sivimiron-prog.github.io/Smart--intervalometer/
        connects over Bluetooth, install it from Chrome's menu
      * Wi-Fi page: join "Smart-Intervalometer" and open http://192.168.4.1 (works on any phone)
  - Settings are saved in flash

  WIRING (per channel, use 2x PC817 optocouplers):
    XIAO D2 --[220R]--> PC817 #1 pin1 (anode)    PC817 #1 pin2 (cathode) --> XIAO GND
    XIAO D3 --[220R]--> PC817 #2 pin1 (anode)    PC817 #2 pin2 (cathode) --> XIAO GND
    PC817 #1 pin4 (collector) --> camera FOCUS     PC817 #1 pin3 (emitter) --> camera GND
    PC817 #2 pin4 (collector) --> camera SHUTTER   PC817 #2 pin3 (emitter) --> camera GND

  CABLE (EOS 6D): wire a 2.5mm jack (tip = shutter, ring = focus, sleeve = the
    two PC817 emitters) and use a 2.5mm-to-N3 cable.
    The EOS M50 has NO wired remote port: use Bluetooth mode instead.

  BLUETOOTH PAIRING (EOS M50, once):
    1. On the web page choose Camera link: Bluetooth, and Save
    2. Camera: Menu > Wireless settings > Bluetooth function > Remote,
       clear any old remote, then choose Pairing
    3. Press "Pair camera" on the web page (scans up to 15 s)
    4. For photos set the camera's drive mode to Self-timer/Remote
    Turn off the camera's auto power off for long runs.

  USE:
    1. Power the XIAO (USB or LiPo on the BAT pads)
    2. Join Wi-Fi "Smart-Intervalometer" (password: timelapse)
    3. Open http://192.168.4.1
    For bulb ramping: set the camera to BULB (M mode, shutter past 30s) and use
    manual focus. Keep the interval at least 1.5 s longer than the longest
    exposure so the camera can write the file.

  Board: "XIAO_ESP32C3" (esp32 core by Espressif 3.x)
  Library: NimBLE-Arduino 2.x (Library Manager)
  Partition scheme: "Huge APP (3MB No OTA/1MB SPIFFS)" if the sketch is too big
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <NimBLEDevice.h>

// ---------- Config ----------
const char* AP_SSID = "Smart-Intervalometer";
const char* AP_PASS = "timelapse";     // min 8 chars
const int PIN_FOCUS   = D2;
const int PIN_SHUTTER = D3;
const uint32_t MIN_GAP_MS = 1000;       // minimum idle between end of exposure and next shot

// ---------- Settings ----------
struct Settings {
  float intervalS = 5.0;
  uint32_t shots = 300;      // 0 = unlimited
  float delayS = 3.0;
  bool bulb = false;
  float expStartS = 1.0;
  float expEndS = 20.0;
  uint32_t focusMs = 0;      // focus pre-press before each shot
  bool expRamp = true;       // true = ramp by stops (exponential), false = linear seconds
  uint32_t holdShots = 0;    // shots at start exposure before ramp begins
  uint32_t rampShots = 0;    // shots over which to ramp (0 = whole run)
  bool useBle = false;       // false = cable, true = Bluetooth (BR-E1 emulation)
  uint32_t pressMs = 120;    // normal-mode shutter press length (longer for cable-to-Bluetooth adapters)
} cfg;

Preferences prefs;
WebServer server(80);

// ---------- Runtime state ----------
enum State { IDLE, START_DELAY, PRE_FOCUS, EXPOSING, WAIT_NEXT };
State state = IDLE;
uint32_t shotsTaken = 0;
uint32_t phaseStart = 0;      // millis when current phase began
uint32_t nextShotAt = 0;      // millis of next shutter press
uint32_t currentExpMs = 0;
uint32_t runStartedAt = 0;
bool testShot = false;

const char* stateName() {
  switch (state) {
    case IDLE: return "Idle";
    case START_DELAY: return "Start delay";
    case PRE_FOCUS: return "Focusing";
    case EXPOSING: return "Exposing";
    case WAIT_NEXT: return "Waiting";
  }
  return "?";
}

// ---------- Bluetooth (Canon BR-E1 protocol) ----------
static const NimBLEUUID CANON_SVC ("00050000-0000-1000-0000-d8492fffa821");
static const NimBLEUUID CANON_ID  ("00050002-0000-1000-0000-d8492fffa821");
static const NimBLEUUID CANON_CTRL("00050003-0000-1000-0000-d8492fffa821");
const uint8_t BLE_SHUTTER = 0x80, BLE_FOCUS = 0x40, BLE_IDLE = 0x0C;
const char* BLE_NAME = "Smart-Intervalometer";   // shown to the phone app and the camera

NimBLEClient* bleClient = nullptr;
NimBLERemoteCharacteristic* bleCtrl = nullptr;
String bleAddr = "";          // paired camera address
uint8_t bleAddrType = 0;
bool pairRequested = false;
String bleStatus = "Not paired";
uint32_t lastConnectTry = 0;

bool bleConnected() { return bleClient && bleClient->isConnected() && bleCtrl; }

// Connect to the paired camera, secure the link and identify as a remote
bool bleConnect() {
  if (bleConnected()) return true;
  if (bleAddr.length() != 17) { bleStatus = "Not paired"; return false; }
  bleStatus = "Connecting";
  if (!bleClient) {
    bleClient = NimBLEDevice::createClient();
    bleClient->setConnectTimeout(5000);
  }
  bleCtrl = nullptr;
  NimBLEAddress addr(std::string(bleAddr.c_str()), bleAddrType);
  if (!bleClient->connect(addr)) { bleStatus = "Camera not found"; return false; }
  bleClient->secureConnection();
  uint8_t id[24];
  size_t n = strlen(BLE_NAME);
  id[0] = 0x03;
  memcpy(id + 1, BLE_NAME, n);
  if (!bleClient->setValue(CANON_SVC, CANON_ID, NimBLEAttValue(id, n + 1))) {
    bleClient->disconnect(); bleStatus = "Camera refused"; return false;
  }
  NimBLERemoteService* svc = bleClient->getService(CANON_SVC);
  if (svc) bleCtrl = svc->getCharacteristic(CANON_CTRL);
  if (!bleCtrl) { bleClient->disconnect(); bleStatus = "No remote service"; return false; }
  bleStatus = "Connected";
  return true;
}

// Scan for a camera that is on its Remote > Pairing screen, then pair with it
void blePair() {
  bleStatus = "Searching";
  if (bleClient && bleClient->isConnected()) bleClient->disconnect();
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  NimBLEScanResults res = scan->getResults(15000, false);
  for (int i = 0; i < res.getCount(); i++) {
    const NimBLEAdvertisedDevice* d = res.getDevice(i);
    if (d->isAdvertisingService(CANON_SVC)) {
      bleAddr = d->getAddress().toString().c_str();
      bleAddrType = d->getAddress().getType();
      scan->clearResults();
      if (bleConnect()) {
        prefs.begin("ivm", false);
        prefs.putString("bleaddr", bleAddr);
        prefs.putUChar("bletype", bleAddrType);
        prefs.end();
        bleStatus = "Paired";
      }
      return;
    }
  }
  scan->clearResults();
  bleStatus = "No camera in pairing mode";
}

bool focusOn = false, shutterOn = false;
void bleSendState() {
  if (!cfg.useBle) return;
  if (!bleConnected() && !bleConnect()) return;
  uint8_t b = BLE_IDLE | (shutterOn ? BLE_SHUTTER : 0) | (focusOn ? BLE_FOCUS : 0);
  bleCtrl->writeValue(&b, 1, true);
}

void focus(bool on)   { focusOn = on;   digitalWrite(PIN_FOCUS, on ? HIGH : LOW);   bleSendState(); }
void shutter(bool on) { shutterOn = on; digitalWrite(PIN_SHUTTER, on ? HIGH : LOW); bleSendState(); }
void releaseAll() {
  focusOn = shutterOn = false;
  digitalWrite(PIN_FOCUS, LOW); digitalWrite(PIN_SHUTTER, LOW);
  if (cfg.useBle && bleConnected()) bleSendState();
}
// Press focus+shutter together (one Bluetooth write instead of two)
void pressBoth() {
  focusOn = shutterOn = true;
  digitalWrite(PIN_FOCUS, HIGH); digitalWrite(PIN_SHUTTER, HIGH);
  bleSendState();
}

uint32_t exposureForShot(uint32_t i) {
  if (!cfg.bulb) return cfg.pressMs;
  // Ramp length: explicit rampShots, else the rest of the run after the hold
  uint32_t ramp = cfg.rampShots;
  if (ramp == 0 && cfg.shots > cfg.holdShots) ramp = cfg.shots - cfg.holdShots;
  float t;
  if (i < cfg.holdShots) t = 0;                         // holding at start
  else if (ramp <= 1) t = 1;
  else t = (float)(i - cfg.holdShots) / (float)(ramp - 1);
  if (ramp == 0) t = 0;                                  // unlimited run, no ramp length
  if (t > 1) t = 1;                                      // after ramp: hold at end
  float e0 = max(0.1f, cfg.expStartS), e1 = max(0.1f, cfg.expEndS);
  float e = cfg.expRamp ? e0 * powf(e1 / e0, t)          // equal stops per shot
                        : e0 + (e1 - e0) * t;            // equal seconds per shot
  if (e < 0.1f) e = 0.1f;
  return (uint32_t)(e * 1000.0f);
}

uint32_t intervalMs() { return (uint32_t)(cfg.intervalS * 1000.0f); }

// ---------- Persistence ----------
void loadSettings() {
  prefs.begin("ivm", true);
  cfg.intervalS = prefs.getFloat("int", cfg.intervalS);
  cfg.shots     = prefs.getUInt("shots", cfg.shots);
  cfg.delayS    = prefs.getFloat("delay", cfg.delayS);
  cfg.bulb      = prefs.getBool("bulb", cfg.bulb);
  cfg.expStartS = prefs.getFloat("e0", cfg.expStartS);
  cfg.expEndS   = prefs.getFloat("e1", cfg.expEndS);
  cfg.focusMs   = prefs.getUInt("focus", cfg.focusMs);
  cfg.expRamp   = prefs.getBool("expr", cfg.expRamp);
  cfg.holdShots = prefs.getUInt("hold", cfg.holdShots);
  cfg.rampShots = prefs.getUInt("ramp", cfg.rampShots);
  cfg.useBle    = prefs.getBool("ble", cfg.useBle);
  cfg.pressMs   = prefs.getUInt("press", cfg.pressMs);
  bleAddr       = prefs.getString("bleaddr", "");
  bleAddrType   = prefs.getUChar("bletype", 0);
  prefs.end();
}

void saveSettings() {
  prefs.begin("ivm", false);
  prefs.putFloat("int", cfg.intervalS);
  prefs.putUInt("shots", cfg.shots);
  prefs.putFloat("delay", cfg.delayS);
  prefs.putBool("bulb", cfg.bulb);
  prefs.putFloat("e0", cfg.expStartS);
  prefs.putFloat("e1", cfg.expEndS);
  prefs.putUInt("focus", cfg.focusMs);
  prefs.putBool("expr", cfg.expRamp);
  prefs.putUInt("hold", cfg.holdShots);
  prefs.putUInt("ramp", cfg.rampShots);
  prefs.putBool("ble", cfg.useBle);
  prefs.putUInt("press", cfg.pressMs);
  prefs.end();
}

// ---------- Control ----------
void startRun() {
  releaseAll();
  shotsTaken = 0;
  testShot = false;
  runStartedAt = millis();
  phaseStart = millis();
  nextShotAt = millis() + (uint32_t)(cfg.delayS * 1000.0f);
  state = START_DELAY;
}

void stopRun() {
  releaseAll();
  state = IDLE;
  testShot = false;
}

void doTestShot() {
  if (state != IDLE) return;
  testShot = true;
  currentExpMs = exposureForShot(0);
  nextShotAt = millis() + cfg.focusMs;
  if (cfg.focusMs > 0) { focus(true); state = PRE_FOCUS; }
  else { pressBoth(); phaseStart = millis(); state = EXPOSING; }
}

void beginExposure() {
  currentExpMs = exposureForShot(shotsTaken);
  pressBoth();
  phaseStart = millis();
  state = EXPOSING;
}

void tick() {
  uint32_t now = millis();
  switch (state) {
    case IDLE: break;

    case START_DELAY:
    case WAIT_NEXT: {
      // time to start focus pre-press?
      if (cfg.focusMs > 0 && (int32_t)(now - (nextShotAt - cfg.focusMs)) >= 0) {
        focus(true);
        state = PRE_FOCUS;
      } else if (cfg.focusMs == 0 && (int32_t)(now - nextShotAt) >= 0) {
        beginExposure();
      }
      break;
    }

    case PRE_FOCUS:
      if ((int32_t)(now - nextShotAt) >= 0) {
        if (testShot) { shutter(true); phaseStart = now; state = EXPOSING; }
        else beginExposure();
      }
      break;

    case EXPOSING:
      if (now - phaseStart >= currentExpMs) {
        releaseAll();
        if (testShot) { testShot = false; state = IDLE; break; }
        shotsTaken++;
        if (cfg.shots != 0 && shotsTaken >= cfg.shots) { state = IDLE; break; }
        // schedule next shot on a fixed grid, but never closer than MIN_GAP_MS
        uint32_t grid = nextShotAt + intervalMs();
        uint32_t earliest = now + MIN_GAP_MS + cfg.focusMs;
        nextShotAt = ((int32_t)(grid - earliest) >= 0) ? grid : earliest;
        state = WAIT_NEXT;
      }
      break;
  }
}

// ---------- Web UI ----------
const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head>
<meta name=viewport content="width=device-width,initial-scale=1">
<title>Smart Intervalometer</title><style>
*{box-sizing:border-box}
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:clamp(12px,3vw,32px);min-height:100vh;font-size:clamp(16px,1.5vw,20px)}
h1{font-size:clamp(22px,3vw,34px);margin:0 0 16px}
.card{background:#1d1d1d;border-radius:14px;padding:clamp(14px,2vw,24px);margin-bottom:clamp(12px,1.5vw,18px)}
label{display:flex;justify-content:space-between;align-items:center;margin:10px 0;gap:10px}
select,input{width:clamp(110px,14vw,180px);padding:10px;border-radius:8px;border:1px solid #444;background:#000;color:#eee;font-size:inherit}
input[type=checkbox]{width:28px;height:28px}
button{width:100%;padding:clamp(14px,1.6vw,20px);font-size:inherit;border:0;border-radius:10px;margin-top:8px;color:#fff}
.btns{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}.btns button{margin:0}
@media(min-width:800px){.grid{display:grid;grid-template-columns:1fr 1fr;column-gap:40px}}
.go{background:#2e7d32}.stop{background:#c62828}.test{background:#455a64}.save{background:#1565c0}
#st{font-size:clamp(24px,4vw,44px);font-weight:600}.sub{color:#aaa;font-size:.85em;margin-top:4px;line-height:1.5}
.bulb,.ble{display:none}
</style></head><body>
<h1>Smart Intervalometer</h1>
<div class=card><div id=st>…</div><div class=sub id=info></div></div>
<div class=card>
<label>Camera link<select id=link onchange=lk()><option value=0>Cable</option><option value=1>Bluetooth</option></select></label>
<div class=ble><div class=sub id=bles></div>
<button class=test onclick="save().then(()=>fetch('/pair',{method:'POST'}))">Pair camera</button>
<div class=sub>Camera: Wireless settings › Bluetooth › Remote › Pairing, then press Pair.</div></div>
<div class=grid>
<label>Interval (s)<input id=intervalS type=number step=0.1 min=0.5></label>
<label>Shots (0 = ∞)<input id=shots type=number min=0></label>
<label>Start delay (s)<input id=delayS type=number step=0.1 min=0></label>
<label>Focus pre-press (ms)<input id=focusMs type=number min=0 step=50></label>
<label>Shutter press (ms)<input id=pressMs type=number min=50 max=3000 step=50></label>
<label>Bulb ramping<input id=bulb type=checkbox onchange=tb()></label>
<label class=bulb>Start exposure (s)<input id=expStartS type=number step=0.1 min=0.1></label>
<label class=bulb>End exposure (s)<input id=expEndS type=number step=0.1 min=0.1></label>
<label class=bulb>Hold start for (shots)<input id=holdShots type=number min=0></label>
<label class=bulb>Ramp over (shots, 0 = rest)<input id=rampShots type=number min=0></label>
<label class=bulb>Ramp by stops<input id=expRamp type=checkbox onchange=est_()></label>
</div>
<div class=sub id=est></div>
<button class=save onclick=save()>Save settings</button>
</div>
<div class=btns>
<button class=go onclick="save().then(()=>fetch('/start',{method:'POST'}))">Start</button>
<button class=stop onclick="fetch('/stop',{method:'POST'})">Stop</button>
<button class=test onclick="save().then(()=>fetch('/test',{method:'POST'}))">Test shot</button>
</div>
<script>
const F=['intervalS','shots','delayS','focusMs','pressMs','expStartS','expEndS','holdShots','rampShots'];
function lk(){document.querySelector('.ble').style.display=link.value=='1'?'block':'none'}
function tb(){document.querySelectorAll('.bulb').forEach(e=>e.style.display=bulb.checked?'flex':'none');est_()}
function est_(){const n=+shots.value,i=+intervalS.value;let s='';
 if(n>0){const t=n*i;s=`Run time ≈ ${Math.floor(t/3600)}h ${Math.round(t%3600/60)}m · ${(n/25).toFixed(1)} s of video @25fps`}
 if(bulb.checked){const a=Math.max(.1,+expStartS.value),b=Math.max(.1,+expEndS.value);
  const r=+rampShots.value||Math.max(0,n-(+holdShots.value));const st=Math.log2(b/a);
  if(r>1)s+=`<br>Ramp: ${st.toFixed(1)} stops over ${r} shots (${(r*i/60).toFixed(0)} min)`+
   (expRamp.checked?` · ${(st/(r-1)*3).toFixed(2)} thirds of a stop per shot`:'');
  if(Math.max(a,b)+1.5>i)s+='<br>⚠ Interval is too short for the longest exposure'}
 est.innerHTML=s}
F.forEach(f=>document.getElementById(f).oninput=est_);
async function load(){const c=await (await fetch('/config')).json();
 F.forEach(f=>document.getElementById(f).value=c[f]);bulb.checked=c.bulb;expRamp.checked=c.expRamp;link.value=c.useBle?'1':'0';lk();tb()}
function save(){const p=new URLSearchParams();F.forEach(f=>p.append(f,document.getElementById(f).value));
 p.append('bulb',bulb.checked?1:0);p.append('expRamp',expRamp.checked?1:0);p.append('useBle',link.value);return fetch('/config',{method:'POST',body:p})}
async function poll(){try{const s=await (await fetch('/status')).json();
 st.textContent=s.state;let t=`Shots: ${s.taken}${s.total?' / '+s.total:''}`;
 if(s.state!='Idle'){t+=` · Next in ${s.next.toFixed(1)} s`;if(s.bulb)t+=` · Exp ${s.exp.toFixed(1)} s`;
 t+=` · Elapsed ${Math.floor(s.elapsed/60)}m ${s.elapsed%60}s`}
 if(s.useBle)t+=` · Bluetooth: ${s.ble}`;info.textContent=t;bles.textContent='Bluetooth: '+s.ble}catch(e){st.textContent='Disconnected'}}
load();setInterval(poll,1000);poll();
</script></body></html>)HTML";

void handleRoot() { server.send_P(200, "text/html", PAGE); }

// ---------- Shared config/status (used by Wi-Fi page and Bluetooth app) ----------
void configJson(char* buf, size_t n) {
  snprintf(buf, n,
    "{\"intervalS\":%.2f,\"shots\":%u,\"delayS\":%.2f,\"focusMs\":%u,"
    "\"bulb\":%s,\"expStartS\":%.2f,\"expEndS\":%.2f,"
    "\"expRamp\":%s,\"holdShots\":%u,\"rampShots\":%u,\"useBle\":%s,\"pressMs\":%u}",
    cfg.intervalS, (unsigned)cfg.shots, cfg.delayS, (unsigned)cfg.focusMs,
    cfg.bulb ? "true" : "false", cfg.expStartS, cfg.expEndS,
    cfg.expRamp ? "true" : "false", (unsigned)cfg.holdShots, (unsigned)cfg.rampShots,
    cfg.useBle ? "true" : "false", (unsigned)cfg.pressMs);
}

void statusJson(char* buf, size_t n) {
  uint32_t now = millis();
  float nextS = 0;
  if (state == START_DELAY || state == WAIT_NEXT || state == PRE_FOCUS)
    nextS = ((int32_t)(nextShotAt - now) > 0) ? (nextShotAt - now) / 1000.0f : 0;
  float expS = (state == EXPOSING ? currentExpMs : exposureForShot(shotsTaken)) / 1000.0f;
  uint32_t elapsed = (state == IDLE) ? 0 : (now - runStartedAt) / 1000;
  snprintf(buf, n,
    "{\"state\":\"%s\",\"taken\":%u,\"total\":%u,\"next\":%.1f,\"exp\":%.1f,\"bulb\":%s,\"elapsed\":%u,"
    "\"useBle\":%s,\"ble\":\"%s\"}",
    stateName(), (unsigned)shotsTaken, (unsigned)cfg.shots, nextS, expS,
    cfg.bulb ? "true" : "false", (unsigned)elapsed,
    cfg.useBle ? "true" : "false", pairRequested ? "Searching" : bleStatus.c_str());
}

// Apply settings from any source. get(name, value) returns true if the field was sent.
template <typename Getter>
void applyConfig(Getter get) {
  String v;
  if (get("intervalS", v)) cfg.intervalS = max(0.5f, v.toFloat());
  if (get("shots", v))     cfg.shots = (uint32_t)max(0L, v.toInt());
  if (get("delayS", v))    cfg.delayS = max(0.0f, v.toFloat());
  if (get("focusMs", v))   cfg.focusMs = (uint32_t)max(0L, v.toInt());
  if (get("bulb", v))      cfg.bulb = v.toInt() != 0;
  if (get("expStartS", v)) cfg.expStartS = max(0.1f, v.toFloat());
  if (get("expEndS", v))   cfg.expEndS = max(0.1f, v.toFloat());
  if (get("expRamp", v))   cfg.expRamp = v.toInt() != 0;
  if (get("holdShots", v)) cfg.holdShots = (uint32_t)max(0L, v.toInt());
  if (get("rampShots", v)) cfg.rampShots = (uint32_t)max(0L, v.toInt());
  if (get("useBle", v))    cfg.useBle = v.toInt() != 0;
  if (get("pressMs", v))   cfg.pressMs = (uint32_t)constrain(v.toInt(), 50L, 3000L);
  saveSettings();
}

void handleGetConfig() {
  char buf[320];
  configJson(buf, sizeof(buf));
  server.send(200, "application/json", buf);
}

void handlePostConfig() {
  if (state != IDLE) { server.send(409, "text/plain", "Stop the run first"); return; }
  applyConfig([](const char* k, String& v) {
    if (!server.hasArg(k)) return false;
    v = server.arg(k);
    return true;
  });
  server.send(200, "text/plain", "OK");
}

void handleStatus() {
  char buf[300];
  statusJson(buf, sizeof(buf));
  server.send(200, "application/json", buf);
}

// ---------- Bluetooth link to the phone app (Nordic UART service) ----------
// Commands from the app, one per write, newline optional:
//   GET                      -> "C {config json}\n"
//   SET k=v&k=v...           -> applies settings, replies "C {...}\n" (or "E Stop the run first\n")
//   START | STOP | TEST | PAIR
// The XIAO sends "S {status json}\n" every 500 ms while the app is connected.
// Long messages arrive in several notifications; the app joins them up to "\n".
static const NimBLEUUID NUS_SVC("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
static const NimBLEUUID NUS_RX ("6e400002-b5a3-f393-e0a9-e50e24dcca9e");
static const NimBLEUUID NUS_TX ("6e400003-b5a3-f393-e0a9-e50e24dcca9e");
NimBLEServer* appServer = nullptr;
NimBLECharacteristic* appTx = nullptr;
volatile bool appConnected = false;
String appCmd = "";
volatile bool appCmdReady = false;
uint32_t lastAppStatus = 0;

class AppServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
    appConnected = true;
    s->updateConnParams(info.getConnHandle(), 12, 24, 0, 400);
  }
  void onDisconnect(NimBLEServer* s, NimBLEConnInfo& info, int reason) override {
    appConnected = false;
    NimBLEDevice::startAdvertising();
  }
};

class AppRxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& info) override {
    if (appCmdReady) return;              // previous command not handled yet
    appCmd = String(c->getValue().c_str());
    appCmd.trim();
    appCmdReady = true;
  }
};

void appSend(const char* prefix, const char* body) {
  if (!appConnected || !appTx) return;
  String msg = String(prefix) + " " + body + "\n";
  const size_t chunk = 180;
  for (size_t i = 0; i < msg.length(); i += chunk) {
    String part = msg.substring(i, min(msg.length(), i + chunk));
    appTx->setValue((const uint8_t*)part.c_str(), part.length());
    appTx->notify();
  }
}

void appSendConfig() { char b[320]; configJson(b, sizeof(b)); appSend("C", b); }
void appSendStatus() { char b[300]; statusJson(b, sizeof(b)); appSend("S", b); }

void handleAppCommand(String cmd) {
  if (cmd == "GET") { appSendConfig(); return; }
  if (cmd.startsWith("SET ")) {
    if (state != IDLE) { appSend("E", "Stop the run first"); return; }
    String q = cmd.substring(4);
    applyConfig([&q](const char* k, String& v) {
      String key = String(k) + "=";
      int i = 0;
      while (i < (int)q.length()) {
        int amp = q.indexOf('&', i);
        if (amp < 0) amp = q.length();
        String pair = q.substring(i, amp);
        if (pair.startsWith(key)) { v = pair.substring(key.length()); return true; }
        i = amp + 1;
      }
      return false;
    });
    appSendConfig();
    return;
  }
  if (cmd == "START") { startRun(); return; }
  if (cmd == "STOP")  { stopRun();  return; }
  if (cmd == "TEST")  { doTestShot(); return; }
  if (cmd == "PAIR")  { if (state == IDLE) pairRequested = true; return; }
  appSend("E", "Unknown command");
}

void setupAppLink() {
  NimBLEDevice::setMTU(247);
  appServer = NimBLEDevice::createServer();
  appServer->setCallbacks(new AppServerCallbacks());
  NimBLEService* svc = appServer->createService(NUS_SVC);
  NimBLECharacteristic* rx = svc->createCharacteristic(NUS_RX, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  rx->setCallbacks(new AppRxCallbacks());
  appTx = svc->createCharacteristic(NUS_TX, NIMBLE_PROPERTY::NOTIFY);
  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->setName(BLE_NAME);
  NimBLEAdvertisementData scanResp;
  scanResp.setCompleteServices(NUS_SVC);
  adv->setScanResponseData(scanResp);
  adv->enableScanResponse(true);
  NimBLEDevice::startAdvertising();
}

void setup() {
  pinMode(PIN_FOCUS, OUTPUT);
  pinMode(PIN_SHUTTER, OUTPUT);
  releaseAll();
  Serial.begin(115200);

  loadSettings();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);   // plenty for phone-at-tripod range, saves battery

  NimBLEDevice::init(BLE_NAME);
  NimBLEDevice::setSecurityAuth(true, true, true);          // bond, like the BR-E1
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_YESNO);
  if (bleAddr.length() == 17) bleStatus = "Paired (not connected)";
  setupAppLink();

  server.on("/", HTTP_GET, handleRoot);
  server.on("/config", HTTP_GET, handleGetConfig);
  server.on("/config", HTTP_POST, handlePostConfig);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/start", HTTP_POST, [] { startRun(); server.send(200, "text/plain", "OK"); });
  server.on("/stop",  HTTP_POST, [] { stopRun();  server.send(200, "text/plain", "OK"); });
  server.on("/test",  HTTP_POST, [] { doTestShot(); server.send(200, "text/plain", "OK"); });
  server.on("/pair",  HTTP_POST, [] {
    if (state == IDLE) pairRequested = true;
    server.send(200, "text/plain", "OK");
  });
  server.begin();

  Serial.printf("Intervalometer ready: join '%s' and open http://%s\n",
                AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop() {
  server.handleClient();
  tick();

  if (appCmdReady) { String c = appCmd; appCmdReady = false; handleAppCommand(c); }
  if (appConnected && millis() - lastAppStatus > 500) { lastAppStatus = millis(); appSendStatus(); }

  if (pairRequested) {
    if (appConnected) appSendStatus();      // let the app show "Searching"
    blePair();
    pairRequested = false;
  }

  // Bluetooth: (re)connect while a run is active, but never mid-exposure,
  // and only when the next shot is at least 3 s away
  if (cfg.useBle && state != IDLE && state != EXPOSING && !bleConnected() &&
      millis() - lastConnectTry > 10000 &&
      (int32_t)(nextShotAt - millis()) > 3000) {
    lastConnectTry = millis();
    bleConnect();
  }
  delay(2);
}
