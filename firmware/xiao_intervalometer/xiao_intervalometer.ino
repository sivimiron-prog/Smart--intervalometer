/*
  XIAO ESP32-C3 Smart Intervalometer  -  firmware for board v4b
  --------------------------------------------------------------
  Four modes:
    * Interval  : classic timelapse, optional bulb ramping
                  - Manual ramp : start -> end exposure over N shots
                  - Auto ramp   : the TSL2591 light sensor measures the sky and the
                                  exposure follows the light ("holy grail")
    * Lightning : the phototransistor watches the sky and fires the camera on a flash
    * Remote    : the button works like a simple cable remote: 1 press = 1 photo
                  (with Bulb on, the photo lasts the Start exposure time)
    * Genie     : a Syrp Genie Mini II is the master; its shutter output goes into
                  the second jack and every Genie pulse fires one (ramped) photo
  Camera link : Cable (EOS 6D, via LTV-827S) or Bluetooth (EOS M50, acts like a BR-E1)
  Control     : phone app over Bluetooth  https://sivimiron-prog.github.io/Smart--intervalometer/
                or Wi-Fi "Smart-Intervalometer" -> http://192.168.4.1
                (each device has its own Wi-Fi password: see it or change it in the app)
  Button      : short press  = start / stop
                hold 2 s     = power off (deep sleep). Press again to wake up.
                3 quick presses = turn Wi-Fi back on
  The XIAO also goes to sleep by itself after 30 min doing nothing, and when the
  battery is empty.

  PINS (board v5, same as v4b)
    D1  battery voltage (100k/100k divider)     D7  Genie input (2nd jack tip, 1k)
    D2  phototransistor TIL99 (lightning)        D9  SCL  TSL2591
    D3  button (to GND)                          D10 SDA  TSL2591
    D4  FOCUS   -> 330R -> LTV-827S LED 1
    D5  SHUTTER -> 330R -> LTV-827S LED 2
    D6  status LED (wired by hand): D6 -> 1k -> LED -> GND
        (D6 is serial TX and flickers at power-up: harmless for an LED, which is why
         it is not used for the camera)
    (D0 = boot pin, not used)
  Status LED: 1 blink every 3 s = on and idle, 2 blinks = watching (lightning / Genie),
              fast blink = start delay, short flash = photo taken, 3 blinks = battery low,
              3 quick flashes = going to sleep. Can be turned off in the app.

  Board: "XIAO_ESP32C3" (esp32 core 3.x) - Partition scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"
  Library: NimBLE-Arduino 2.x
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <esp_sleep.h>

// ---------- Pins ----------
const int PIN_BAT     = D1;   // GPIO3
const int PIN_PT      = D2;   // GPIO4
const int PIN_BTN     = D3;   // GPIO5 (deep-sleep wake pin)
const int PIN_FOCUS   = D4;   // GPIO6
const int PIN_SHUTTER = D5;   // GPIO7
const int PIN_GENIE   = D7;   // GPIO20
const int PIN_LED     = D6;   // GPIO21 status LED
const int PIN_SDA     = D10;  // GPIO10
const int PIN_SCL     = D9;   // GPIO9
const gpio_num_t GPIO_PT = GPIO_NUM_4, GPIO_BTN = GPIO_NUM_5;

// ---------- Config ----------
const char* AP_SSID = "Smart-Intervalometer";
const uint32_t MIN_GAP_MS = 1000;          // idle time between end of exposure and next shot
const uint32_t IDLE_SLEEP_MS = 30UL * 60 * 1000;
const uint32_t LONG_PRESS_MS = 2000;

enum Mode { M_INTERVAL = 0, M_LIGHTNING = 1, M_GENIE = 2, M_REMOTE = 3 };

struct Settings {
  uint8_t mode = M_INTERVAL;
  float intervalS = 5.0;
  uint32_t shots = 300;      // 0 = unlimited
  float delayS = 3.0;
  bool bulb = false;
  float expStartS = 1.0;
  float expEndS = 20.0;
  uint32_t focusMs = 0;
  bool expRamp = true;       // manual ramp: by stops (true) or linear seconds
  uint32_t holdShots = 0;
  uint32_t rampShots = 0;
  bool autoRamp = false;     // follow the light sensor instead of the manual ramp
  float maxStepEv = 0.33;    // auto ramp: max change per shot, in stops
  uint8_t sens = 5;          // lightning sensitivity 1..10
  bool useBle = false;
  uint32_t pressMs = 120;
  bool wifiOn = true;
  bool ledOn = true;
  String wifiPass;           // own password per device, kept only on the device         // status LED (turn off for night shots if it shows)
} cfg;

Preferences prefs;
WebServer server(80);

// ---------- Runtime state ----------
enum State { IDLE, START_DELAY, PRE_FOCUS, EXPOSING, WAIT_NEXT, ARMED };
State state = IDLE;
uint32_t shotsTaken = 0, missed = 0;
uint32_t phaseStart = 0, nextShotAt = 0, currentExpMs = 0, runStartedAt = 0;
uint32_t armAt = 0;                 // trigger modes: ignore triggers before this time
uint32_t lastActivity = 0;          // for auto power-off
bool testShot = false;
bool wifiDirty = false;

const char* stateName() {
  switch (state) {
    case IDLE: return "Idle";
    case START_DELAY: return "Start delay";
    case PRE_FOCUS: return "Focusing";
    case EXPOSING: return "Exposing";
    case WAIT_NEXT: return "Waiting";
    case ARMED: return cfg.mode == M_LIGHTNING ? "Watching sky" : "Waiting for Genie";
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
void pressBoth() {
  focusOn = shutterOn = true;
  digitalWrite(PIN_FOCUS, HIGH); digitalWrite(PIN_SHUTTER, HIGH);
  bleSendState();
}

// ---------- TSL2591 light sensor (Waveshare TSL25911 module) ----------
const uint8_t TSL_ADDR = 0x29;
const uint8_t TSL_GAIN[4]  = {0x00, 0x10, 0x20, 0x30};
const float   TSL_GAINF[4] = {1, 25, 428, 9876};
const uint8_t TSL_ATIME = 0x01;            // 200 ms integration
bool tslOk = false;
uint8_t tslGain = 1;
uint32_t tslNextRead = 0;
float logLux = 0, lux = 0;                 // smoothed
bool luxValid = false;

bool tslWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(TSL_ADDR);
  Wire.write(0xA0 | reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
bool tslRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(TSL_ADDR);
  Wire.write(0xA0 | reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(TSL_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
void tslSetGain() { tslWrite(0x01, TSL_GAIN[tslGain] | TSL_ATIME); tslNextRead = millis() + 450; }
void tslBegin() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  uint8_t id = 0;
  tslOk = tslRead(0x12, &id, 1) && id == 0x50;
  if (!tslOk) return;
  tslWrite(0x00, 0x03);                    // power on + ALS
  tslSetGain();
}
void tslPowerDown() { if (tslOk) tslWrite(0x00, 0x00); }

void tslPoll() {
  if (!tslOk || (int32_t)(millis() - tslNextRead) < 0) return;
  tslNextRead = millis() + 250;
  uint8_t d[4];
  if (!tslRead(0x14, d, 4)) return;
  uint16_t c0 = d[0] | (d[1] << 8), c1 = d[2] | (d[3] << 8);
  // auto gain: keep the reading in the useful range
  if (c0 > 60000 && tslGain > 0) { tslGain--; tslSetGain(); return; }
  if (c0 < 300 && tslGain < 3)   { tslGain++; tslSetGain(); return; }
  float cpl = (200.0f * TSL_GAINF[tslGain]) / 408.0f;
  float l = (c0 == 0) ? 0 : ((float)c0 - c1) * (1.0f - (float)c1 / c0) / cpl;
  if (l < 0.0001f) l = 0.0001f;
  float lg = logf(l);
  if (!luxValid) { logLux = lg; luxValid = true; }
  else logLux += 0.3f * (lg - logLux);     // ~1 s smoothing, in stops
  lux = expf(logLux);
}

// ---------- Phototransistor (lightning) + battery, sampled in their own task ----------
volatile int ptRaw = 0;                    // 0..4095, lower = brighter
volatile uint32_t batMv = 0;
volatile bool lightRun = false;            // lightning mode active
volatile bool lightArmed = false;          // ready to fire
volatile bool lightHit = false;
volatile uint32_t lightHitAt = 0;
volatile int lightThr = 165;
volatile bool lightCable = true;

void sensorTask(void*) {
  analogRead(PIN_PT);                      // first read sets the pin up for the ADC...
  gpio_pulldown_dis(GPIO_PT);
  gpio_pullup_en(GPIO_PT);                 // ...then turn the internal pull-up back on
  float base = analogRead(PIN_PT);
  uint32_t nextBat = 0;
  for (;;) {
    int v = (analogRead(PIN_PT) + analogRead(PIN_PT)) / 2;
    ptRaw = v;
    if (lightRun) {
      float drop = base - v;
      if (lightArmed && drop > lightThr) {
        if (lightCable) digitalWrite(PIN_SHUTTER, HIGH);   // fire right now, focus is already held
        lightArmed = false;
        lightHitAt = millis();
        lightHit = true;
      }
      base += (v - base) * (drop > lightThr ? 0.002f : 0.01f);
      vTaskDelay(1);                                       // ~1000 samples per second
    } else {
      base = v;
      vTaskDelay(pdMS_TO_TICKS(100));
    }
    if ((int32_t)(millis() - nextBat) >= 0) {
      nextBat = millis() + 5000;
      uint32_t s = 0;
      for (int i = 0; i < 8; i++) s += analogReadMilliVolts(PIN_BAT);
      batMv = s / 8 * 2;                                   // 100k/100k divider
    }
  }
}

int batPercent(uint32_t mv) {
  static const uint16_t T[][2] = {{4200,100},{4100,90},{4000,78},{3900,63},{3800,45},
                                  {3750,32},{3700,20},{3650,12},{3600,6},{3500,2},{3300,0}};
  if (mv >= T[0][0]) return 100;
  for (int i = 1; i < 11; i++)
    if (mv >= T[i][0])
      return T[i][1] + (int)((mv - T[i][0]) * (T[i-1][1] - T[i][1]) / (T[i-1][0] - T[i][0]));
  return 0;
}

// ---------- Genie input ----------
volatile bool genieHit = false;
volatile uint32_t genieAt = 0, geniePeriod = 0;
void IRAM_ATTR genieIsr() {
  uint32_t t = millis();
  if (t - genieAt < 50) return;            // debounce
  if (genieAt) geniePeriod = t - genieAt;
  genieAt = t;
  genieHit = true;
}

// ---------- Exposure ----------
float refLux = 0, lastExpS = 1;
bool autoActive = false;

float schedExpS(uint32_t i) {
  uint32_t ramp = cfg.rampShots;
  if (ramp == 0 && cfg.shots > cfg.holdShots) ramp = cfg.shots - cfg.holdShots;
  float t;
  if (i < cfg.holdShots) t = 0;
  else if (ramp <= 1) t = 1;
  else t = (float)(i - cfg.holdShots) / (float)(ramp - 1);
  if (ramp == 0) t = 0;
  if (t > 1) t = 1;
  float e0 = max(0.1f, cfg.expStartS), e1 = max(0.1f, cfg.expEndS);
  float e = cfg.expRamp ? e0 * powf(e1 / e0, t) : e0 + (e1 - e0) * t;
  return max(0.1f, e);
}

// Longest exposure that still leaves the camera time to save the photo
float maxExpS() {
  float m = max(0.1f, cfg.expEndS);
  if (cfg.mode == M_INTERVAL) m = min(m, cfg.intervalS - 1.5f);
  else if (cfg.mode == M_GENIE && geniePeriod > 0) m = min(m, geniePeriod / 1000.0f - 1.5f);
  return max(0.1f, m);
}

// Auto ramp: exposure follows the light, at most maxStepEv per shot
float autoExpS() {
  if (!luxValid || refLux <= 0) return lastExpS;
  float t = cfg.expStartS * refLux / lux;
  float k = powf(2.0f, cfg.maxStepEv);
  t = constrain(t, lastExpS / k, lastExpS * k);
  return constrain(t, 0.1f, maxExpS());
}

uint32_t exposureMs(uint32_t i) {
  if (cfg.mode == M_LIGHTNING || !cfg.bulb) return cfg.pressMs;
  float e = (cfg.autoRamp && autoActive) ? autoExpS() : schedExpS(i);
  return (uint32_t)(e * 1000.0f);
}

uint32_t intervalMs() { return (uint32_t)(cfg.intervalS * 1000.0f); }

// ---------- Persistence ----------
void loadSettings() {
  prefs.begin("ivm", true);
  cfg.mode      = prefs.getUChar("mode", cfg.mode);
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
  cfg.autoRamp  = prefs.getBool("auto", cfg.autoRamp);
  cfg.maxStepEv = prefs.getFloat("step", cfg.maxStepEv);
  cfg.sens      = prefs.getUChar("sens", cfg.sens);
  cfg.useBle    = prefs.getBool("ble", cfg.useBle);
  cfg.pressMs   = prefs.getUInt("press", cfg.pressMs);
  cfg.wifiOn    = prefs.getBool("wifi", cfg.wifiOn);
  cfg.ledOn     = prefs.getBool("led", cfg.ledOn);
  cfg.wifiPass  = prefs.getString("wpass", "");
  if (cfg.wifiPass.length() < 8) {                  // first start: make a random 10-character password
    const char* A = "abcdefghjkmnpqrstuvwxyz23456789";
    cfg.wifiPass = "";
    for (int i = 0; i < 10; i++) cfg.wifiPass += A[esp_random() % 31];
    prefs.end(); prefs.begin("ivm", false); prefs.putString("wpass", cfg.wifiPass);
  }
  bleAddr       = prefs.getString("bleaddr", "");
  bleAddrType   = prefs.getUChar("bletype", 0);
  prefs.end();
  if (cfg.mode > M_REMOTE) cfg.mode = M_INTERVAL;
}

void saveSettings() {
  prefs.begin("ivm", false);
  prefs.putUChar("mode", cfg.mode);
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
  prefs.putBool("auto", cfg.autoRamp);
  prefs.putFloat("step", cfg.maxStepEv);
  prefs.putUChar("sens", cfg.sens);
  prefs.putBool("ble", cfg.useBle);
  prefs.putUInt("press", cfg.pressMs);
  prefs.putBool("wifi", cfg.wifiOn);
  prefs.putBool("led", cfg.ledOn);
  prefs.putString("wpass", cfg.wifiPass);
  prefs.end();
}

// ---------- Control ----------
void armTrigger(uint32_t delayMs) {
  state = ARMED;
  armAt = millis() + delayMs;
  genieHit = false;
  lightHit = false;
  if (cfg.mode == M_LIGHTNING) {
    if (!cfg.useBle) { focusOn = true; digitalWrite(PIN_FOCUS, HIGH); }  // half-press: less shutter lag
    lightThr = 15 + (10 - constrain(cfg.sens, 1, 10)) * 30;
    lightCable = !cfg.useBle;
    lightRun = true;
  }
}

void doTestShot();
void ledFlash(uint32_t ms);
void startRun() {
  if (cfg.mode == M_REMOTE) { doTestShot(); return; }   // remote: one photo per press
  releaseAll();
  shotsTaken = 0; missed = 0;
  testShot = false;
  runStartedAt = phaseStart = lastActivity = millis();
  geniePeriod = 0; genieAt = 0;
  autoActive = cfg.bulb && cfg.autoRamp && tslOk && luxValid;
  refLux = lux;
  lastExpS = max(0.1f, cfg.expStartS);
  nextShotAt = millis() + (uint32_t)(cfg.delayS * 1000.0f);
  state = START_DELAY;
}

void stopRun() {
  lightRun = false; lightArmed = false;
  releaseAll();
  state = IDLE;
  testShot = false;
  lastActivity = millis();
}

void doTestShot() {
  if (state != IDLE) return;
  ledFlash(40);
  testShot = true;
  currentExpMs = exposureMs(0);
  nextShotAt = millis() + cfg.focusMs;
  if (cfg.focusMs > 0) { focus(true); state = PRE_FOCUS; }
  else { pressBoth(); phaseStart = millis(); state = EXPOSING; }
}

void beginExposure() {
  ledFlash(40);
  currentExpMs = exposureMs(shotsTaken);
  if (autoActive) lastExpS = currentExpMs / 1000.0f;
  pressBoth();
  phaseStart = millis();
  state = EXPOSING;
}

void endExposure(uint32_t now) {
  releaseAll();
  if (testShot) { testShot = false; state = IDLE; return; }
  shotsTaken++;
  if (cfg.shots != 0 && shotsTaken >= cfg.shots) { stopRun(); return; }
  if (cfg.mode != M_INTERVAL) { armTrigger(300); return; }
  uint32_t grid = nextShotAt + intervalMs();
  uint32_t earliest = now + MIN_GAP_MS + cfg.focusMs;
  nextShotAt = ((int32_t)(grid - earliest) >= 0) ? grid : earliest;
  state = WAIT_NEXT;
}

void tick() {
  uint32_t now = millis();
  switch (state) {
    case IDLE: break;

    case START_DELAY:
      if (cfg.mode != M_INTERVAL) {
        if ((int32_t)(now - nextShotAt) >= 0) armTrigger(0);
        break;
      }
      [[fallthrough]];
    case WAIT_NEXT:
      if (cfg.focusMs > 0 && (int32_t)(now - (nextShotAt - cfg.focusMs)) >= 0) {
        focus(true);
        state = PRE_FOCUS;
      } else if (cfg.focusMs == 0 && (int32_t)(now - nextShotAt) >= 0) {
        beginExposure();
      }
      break;

    case PRE_FOCUS:
      if ((int32_t)(now - nextShotAt) >= 0) {
        if (testShot) { shutter(true); phaseStart = now; state = EXPOSING; }
        else beginExposure();
      }
      break;

    case EXPOSING:
      if (now - phaseStart >= currentExpMs) endExposure(now);
      break;

    case ARMED:
      if (cfg.mode == M_LIGHTNING) {
        if (!lightArmed && !lightHit && (int32_t)(now - armAt) >= 0) lightArmed = true;
        if (lightHit) {
          lightHit = false;
          currentExpMs = cfg.pressMs;
          phaseStart = lightHitAt;
          ledFlash(40);
          if (cfg.useBle) pressBoth();
          else shutterOn = true;            // the sensor task already closed the shutter line
          state = EXPOSING;
          lastActivity = now;
        }
      } else if (genieHit) {
        genieHit = false;
        if ((int32_t)(genieAt - armAt) >= 0) { beginExposure(); lastActivity = now; }
      }
      break;
  }
  // a Genie pulse while the camera is still busy = missed photo
  if (cfg.mode == M_GENIE && genieHit && state == EXPOSING) { genieHit = false; missed++; }
}

// ---------- Button and power ----------
bool btnWasDown = false, btnIgnore = false, btnLong = false;
uint32_t btnDownAt = 0, btnUpAt = 0, btnEdgeAt = 0;
uint8_t clicks = 0;
void appSend(const char* prefix, const char* body);

void goToSleep() {
  stopRun();
  appSend("E", "Going to sleep");
  delay(100);
  while (digitalRead(PIN_BTN) == LOW) delay(10);   // wait until the button is released
  if (cfg.ledOn) for (int i = 0; i < 3; i++) { digitalWrite(PIN_LED, HIGH); delay(60); digitalWrite(PIN_LED, LOW); delay(120); }
  delay(50);
  digitalWrite(PIN_LED, LOW);
  tslPowerDown();
  WiFi.mode(WIFI_OFF);
  gpio_pulldown_dis(GPIO_BTN);
  gpio_pullup_en(GPIO_BTN);
  gpio_hold_en(GPIO_BTN);                          // keep the pull-up during sleep
  esp_deep_sleep_enable_gpio_wakeup(1ULL << GPIO_BTN, ESP_GPIO_WAKEUP_GPIO_LOW);
  esp_deep_sleep_start();
}

void handleButton() {
  uint32_t now = millis();
  bool down = digitalRead(PIN_BTN) == LOW;
  if (btnIgnore) { if (!down) btnIgnore = false; btnWasDown = down; return; }  // the press that woke us
  if (down != btnWasDown) {
    if (now - btnEdgeAt < 30) return;              // debounce
    btnEdgeAt = now;
    if (down) { btnDownAt = now; btnLong = false; }
    else if (!btnLong) { clicks++; btnUpAt = now; }
    btnWasDown = down;
    lastActivity = now;
  }
  if (down && !btnLong && now - btnDownAt > LONG_PRESS_MS) { btnLong = true; clicks = 0; goToSleep(); }
  if (!down && clicks && now - btnUpAt > 400) {
    if (clicks == 1) { if (state == IDLE) startRun(); else stopRun(); }
    else if (clicks >= 3 && !cfg.wifiOn) { cfg.wifiOn = true; saveSettings(); wifiDirty = true; }
    clicks = 0;
  }
}

// ---------- Status LED ----------
uint32_t ledOffAt = 0, beatNext = 0, cycleNext = 0;
uint8_t beatsLeft = 0;
void ledFlash(uint32_t ms) {
  if (!cfg.ledOn) return;
  digitalWrite(PIN_LED, HIGH);
  ledOffAt = millis() + ms; if (!ledOffAt) ledOffAt = 1;
}
void ledTick() {
  uint32_t now = millis();
  if (ledOffAt && (int32_t)(now - ledOffAt) >= 0) { digitalWrite(PIN_LED, LOW); ledOffAt = 0; }
  if (!cfg.ledOn) { if (!ledOffAt) digitalWrite(PIN_LED, LOW); beatsLeft = 0; return; }
  if ((int32_t)(now - cycleNext) >= 0) {
    uint8_t n = 0; uint32_t period = 3000;
    if (state == IDLE) n = 1;
    else if (state == ARMED) n = 2;
    else if (state == START_DELAY) { n = 1; period = 500; }
    if (state != EXPOSING && batMv > 2500 && batMv < 3500) n = 3;   // battery low
    beatsLeft = n; beatNext = now; cycleNext = now + period;
  }
  if (beatsLeft && !ledOffAt && (int32_t)(now - beatNext) >= 0) {
    ledFlash(30); beatsLeft--; beatNext = now + 250;
  }
}

bool wifiRestart = false;                          // password changed: restart the access point
void applyWifi() {
  if (wifiRestart && WiFi.getMode() != WIFI_OFF) { WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); }
  wifiRestart = false;
  if (cfg.wifiOn && WiFi.getMode() == WIFI_OFF) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, cfg.wifiPass.c_str());
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
  } else if (!cfg.wifiOn && WiFi.getMode() != WIFI_OFF) {
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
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
input[type=checkbox]{width:28px;height:28px}input[type=range]{padding:0}
button{width:100%;padding:clamp(14px,1.6vw,20px);font-size:inherit;border:0;border-radius:10px;margin-top:8px;color:#fff}
.btns{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}.btns button{margin:0}
@media(min-width:800px){.grid{display:grid;grid-template-columns:1fr 1fr;column-gap:40px}}
.go{background:#2e7d32}.stop{background:#c62828}.test{background:#455a64}.save{background:#1565c0}
#st{font-size:clamp(24px,4vw,44px);font-weight:600}.sub{color:#aaa;font-size:.85em;margin-top:4px;line-height:1.5}
.ble,.bulb,.man,.aut,.lt,.iv,.nl{display:none}
</style></head><body>
<h1 style="display:flex;align-items:center;gap:.4em"><svg viewBox="0 0 100 100" style="width:1.3em;height:1.3em"><path fill="currentColor" fill-rule="evenodd" d="M88.0,54.1 87.2,48.1 85.5,42.3 82.6,36.5 79.2,31.7 84.3,26.7 79.3,21.7 74.3,26.8 69.5,23.4 64.5,20.9 59.7,19.2 53.5,18.2 53.5,13.0 58.0,13.0 58.0,7.0 42.0,7.0 42.0,13.0 46.5,13.0 46.5,18.2 39.4,19.5 32.5,22.3 26.6,26.0 20.9,31.5 16.7,37.7 13.8,44.5 12.2,51.8 12.1,58.3 13.2,65.7 15.8,72.7 20.0,79.4 24.8,84.5 30.5,88.6 37.2,91.8 44.4,93.6 52.3,93.9 59.7,92.8 66.7,90.2 72.6,86.5 78.2,81.5 82.6,75.5 85.8,68.8 87.6,61.6 88.0,54.1ZM81.0,57.5 80.0,63.9 77.9,69.6 74.9,74.5 70.8,79.0 65.9,82.6 60.8,85.1 54.9,86.6 48.9,87.0 43.2,86.2 37.4,84.3 32.1,81.3 27.6,77.4 23.4,71.9 20.9,66.8 19.4,60.9 19.0,54.9 19.8,49.2 21.7,43.4 24.6,38.1 28.6,33.5 34.1,29.4 39.2,26.9 45.1,25.4 51.1,25.0 57.9,26.0 63.6,28.1 68.5,31.1 73.0,35.2 76.6,40.1 79.2,45.6 80.6,51.1 81.0,57.5ZM75.3,53.2 74.6,49.2 72.9,44.8 70.7,41.1 68.2,38.1 54.5,46.0 75.4,58.1 75.3,53.2ZM35.5,77.0 40.5,79.7 46.0,81.2 51.2,81.5 56.4,80.7 56.4,64.9 35.5,77.0ZM60.9,79.0 66.2,75.7 69.7,72.2 72.8,67.5 74.6,62.8 60.9,54.9 60.9,79.0ZM64.5,35.0 58.6,32.0 54.0,30.8 48.8,30.5 43.6,31.3 43.6,47.1 64.5,35.0ZM39.1,33.0 33.3,36.7 29.9,40.3 27.2,44.5 25.4,49.2 39.1,57.1 39.1,33.0ZM24.6,53.9 24.9,60.7 26.3,65.5 29.0,70.4 31.8,73.9 45.5,66.0 24.6,53.9Z"/></svg>Smart Intervalometer</h1>
<div class=card><div id=st>…</div><div class=sub id=info></div><div class=sub id=meas></div></div>
<div class=card>
<label>Mode<select id=mode onchange=vis()><option value=0>Interval</option><option value=1>Lightning</option><option value=2>Genie sync</option><option value=3>Remote</option></select></label>
<label>Camera link<select id=link onchange=vis()><option value=0>Cable</option><option value=1>Bluetooth</option></select></label>
<div class=ble><div class=sub id=bles></div>
<button class=test onclick="save().then(()=>fetch('/pair',{method:'POST'}))">Pair camera</button>
<div class=sub>Camera: Wireless settings › Bluetooth › Remote › Pairing, then press Pair.</div></div>
<div class=grid>
<label class=iv>Interval (s)<input id=intervalS type=number step=0.1 min=0.5></label>
<label>Shots (0 = ∞)<input id=shots type=number min=0></label>
<label>Start delay (s)<input id=delayS type=number step=0.1 min=0></label>
<label class=iv>Focus pre-press (ms)<input id=focusMs type=number min=0 step=50></label>
<label>Shutter press (ms)<input id=pressMs type=number min=50 max=3000 step=50></label>
<label class=lt><span>Sensitivity <b id=sv></b></span><input id=sens type=range min=1 max=10 oninput=sv.textContent=value></label>
<label class=nl>Bulb ramping<input id=bulb type=checkbox onchange=vis()></label>
<label class=bulb>Auto ramp (light sensor)<input id=autoRamp type=checkbox onchange=vis()></label>
<label class=bulb>Start exposure (s)<input id=expStartS type=number step=0.1 min=0.1></label>
<label class=bulb>Longest exposure (s)<input id=expEndS type=number step=0.1 min=0.1></label>
<label class=aut>Max change per shot (stops)<input id=maxStepEv type=number step=0.05 min=0.05 max=2></label>
<label class=man>Hold start for (shots)<input id=holdShots type=number min=0></label>
<label class=man>Ramp over (shots, 0 = rest)<input id=rampShots type=number min=0></label>
<label class=man>Ramp by stops<input id=expRamp type=checkbox onchange=est_()></label>
<label>Wi-Fi on<input id=wifiOn type=checkbox></label>
<label>Status LED<input id=ledOn type=checkbox></label>
<label>Wi-Fi password<input id=wifiPass type=text minlength=8 maxlength=32 autocomplete=off></label>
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
const F=['intervalS','shots','delayS','focusMs','pressMs','expStartS','expEndS','holdShots','rampShots','maxStepEv','sens'];
const B=['bulb','expRamp','autoRamp','wifiOn','ledOn'];
function show(c,on,d){document.querySelectorAll('.'+c).forEach(e=>e.style.display=on?(d||'flex'):'none')}
function vis(){const m=+mode.value,b=bulb.checked&&m!=1;
 show('ble',link.value=='1','block');show('iv',m==0);show('lt',m==1);show('nl',m!=1);
 show('bulb',b);show('aut',b&&autoRamp.checked);show('man',b&&!autoRamp.checked);
 if(m==3){['shots','delayS','autoRamp','expEndS','maxStepEv','holdShots','rampShots','expRamp'].forEach(i=>document.getElementById(i).closest('label').style.display='none');focusMs.closest('label').style.display='flex'}
 else{['shots','delayS'].forEach(i=>document.getElementById(i).closest('label').style.display='flex')}
 est_()}
function est_(){const n=+shots.value,i=+intervalS.value,m=+mode.value;let s='';
 if(m==1)s='Hold focus is on while watching. Use manual focus. Works best at dusk and night.';
 if(m==2)s='Set the Genie exposure time longer than your longest exposure.';
 if(m==3){est.innerHTML='Press the button once = 1 photo'+(bulb.checked?` of ${(+expStartS.value).toFixed(1)} s (bulb). Press again to stop it early.`:'.');return}
 if(m==0&&n>0){const t=n*i;s=`Run time ≈ ${Math.floor(t/3600)}h ${Math.round(t%3600/60)}m · ${(n/25).toFixed(1)} s of video @25fps`}
 if(bulb.checked&&m!=1){const a=Math.max(.1,+expStartS.value),b=Math.max(.1,+expEndS.value);
  if(autoRamp.checked)s+='<br>Auto ramp: the exposure follows the light sensor, from the start exposure up to the longest.';
  else{const r=+rampShots.value||Math.max(0,n-(+holdShots.value));const st=Math.log2(b/a);
  if(r>1)s+=`<br>Ramp: ${st.toFixed(1)} stops over ${r} shots`+(expRamp.checked?` · ${(st/(r-1)*3).toFixed(2)} thirds of a stop per shot`:'')}
  if(m==0&&Math.max(a,b)+1.5>i)s+='<br>⚠ Interval is too short for the longest exposure'}
 est.innerHTML=s}
F.forEach(f=>document.getElementById(f).addEventListener('input',est_));
async function load(){const c=await (await fetch('/config')).json();
 F.forEach(f=>document.getElementById(f).value=c[f]);B.forEach(f=>document.getElementById(f).checked=c[f]);
 wifiPass.value=c.wifiPass||'';mode.value=c.mode;link.value=c.useBle?'1':'0';sv.textContent=c.sens;vis()}
function save(){const p=new URLSearchParams();F.forEach(f=>p.append(f,document.getElementById(f).value));
 B.forEach(f=>p.append(f,document.getElementById(f).checked?1:0));p.append('useBle',link.value);if(/^[A-Za-z0-9]{8,32}$/.test(wifiPass.value))p.append('wifiPass',wifiPass.value);p.append('mode',mode.value);
 return fetch('/config',{method:'POST',body:p})}
async function poll(){try{const s=await (await fetch('/status')).json();
 st.textContent=s.state;let t=`Shots: ${s.taken}${s.total?' / '+s.total:''}`;
 if(s.state!='Idle'){if(s.next>0)t+=` · Next in ${s.next.toFixed(1)} s`;if(s.bulb)t+=` · Exp ${s.exp.toFixed(1)} s`;
 if(s.missed)t+=` · Missed ${s.missed}`;t+=` · Elapsed ${Math.floor(s.elapsed/60)}m ${s.elapsed%60}s`}
 if(s.useBle)t+=` · Bluetooth: ${s.ble}`;info.textContent=t;bles.textContent='Bluetooth: '+s.ble;
 meas.textContent=`Battery ${s.bat}% (${(s.mv/1000).toFixed(2)} V) · Light sensor ${s.lux<0?'not found':(s.lux<100?s.lux.toPrecision(2):Math.round(s.lux))+' lux'} · Sky ${s.pt}%`}
 catch(e){st.textContent='Disconnected'}}
load();setInterval(poll,1000);poll();
</script></body></html>)HTML";

void handleRoot() { server.send_P(200, "text/html", PAGE); }

// ---------- Shared config/status (used by Wi-Fi page and Bluetooth app) ----------
void configJson(char* buf, size_t n) {
  snprintf(buf, n,
    "{\"mode\":%u,\"intervalS\":%.2f,\"shots\":%u,\"delayS\":%.2f,\"focusMs\":%u,"
    "\"bulb\":%s,\"expStartS\":%.2f,\"expEndS\":%.2f,"
    "\"expRamp\":%s,\"holdShots\":%u,\"rampShots\":%u,\"autoRamp\":%s,\"maxStepEv\":%.2f,"
    "\"sens\":%u,\"useBle\":%s,\"pressMs\":%u,\"wifiOn\":%s,\"ledOn\":%s,\"wifiPass\":\"%s\"}",
    cfg.mode, cfg.intervalS, (unsigned)cfg.shots, cfg.delayS, (unsigned)cfg.focusMs,
    cfg.bulb ? "true" : "false", cfg.expStartS, cfg.expEndS,
    cfg.expRamp ? "true" : "false", (unsigned)cfg.holdShots, (unsigned)cfg.rampShots,
    cfg.autoRamp ? "true" : "false", cfg.maxStepEv, cfg.sens,
    cfg.useBle ? "true" : "false", (unsigned)cfg.pressMs, cfg.wifiOn ? "true" : "false",
    cfg.ledOn ? "true" : "false", cfg.wifiPass.c_str());
}

void statusJson(char* buf, size_t n) {
  uint32_t now = millis();
  float nextS = 0;
  if (state == START_DELAY || state == WAIT_NEXT || state == PRE_FOCUS)
    nextS = ((int32_t)(nextShotAt - now) > 0) ? (nextShotAt - now) / 1000.0f : 0;
  float expS = (state == EXPOSING ? currentExpMs : exposureMs(shotsTaken)) / 1000.0f;
  uint32_t elapsed = (state == IDLE) ? 0 : (now - runStartedAt) / 1000;
  int pt = (4095 - ptRaw) * 100 / 4095;
  snprintf(buf, n,
    "{\"state\":\"%s\",\"mode\":%u,\"taken\":%u,\"total\":%u,\"missed\":%u,\"next\":%.1f,\"exp\":%.1f,"
    "\"bulb\":%s,\"elapsed\":%u,\"useBle\":%s,\"ble\":\"%s\",\"bat\":%d,\"mv\":%u,"
    "\"lux\":%.4g,\"pt\":%d,\"wifi\":%s}",
    stateName(), cfg.mode, (unsigned)shotsTaken, (unsigned)cfg.shots, (unsigned)missed, nextS, expS,
    (cfg.bulb && cfg.mode != M_LIGHTNING) ? "true" : "false", (unsigned)elapsed,
    cfg.useBle ? "true" : "false", pairRequested ? "Searching" : bleStatus.c_str(),
    batPercent(batMv), (unsigned)batMv, (tslOk && luxValid) ? lux : -1.0f, pt,
    cfg.wifiOn ? "true" : "false");
}

template <typename Getter>
void applyConfig(Getter get) {
  String v;
  bool wifiWas = cfg.wifiOn;
  if (get("mode", v))      cfg.mode = (uint8_t)constrain(v.toInt(), 0L, 3L);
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
  if (get("autoRamp", v))  cfg.autoRamp = v.toInt() != 0;
  if (get("maxStepEv", v)) cfg.maxStepEv = constrain(v.toFloat(), 0.05f, 2.0f);
  if (get("sens", v))      cfg.sens = (uint8_t)constrain(v.toInt(), 1L, 10L);
  if (get("useBle", v))    cfg.useBle = v.toInt() != 0;
  if (get("pressMs", v))   cfg.pressMs = (uint32_t)constrain(v.toInt(), 50L, 3000L);
  if (get("wifiOn", v))    cfg.wifiOn = v.toInt() != 0;
  if (get("ledOn", v))     cfg.ledOn = v.toInt() != 0;
  if (get("wifiPass", v)) {                         // 8-32 letters/digits, else ignored
    bool ok = v.length() >= 8 && v.length() <= 32;
    for (size_t i = 0; ok && i < v.length(); i++) ok = isalnum((unsigned char)v[i]);
    if (ok && v != cfg.wifiPass) { cfg.wifiPass = v; wifiRestart = true; wifiDirty = true; }
  }
  if (cfg.wifiOn != wifiWas) wifiDirty = true;     // applied in loop(), after the reply is sent
  saveSettings();
}

void handleGetConfig() {
  char buf[640];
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
  char buf[640];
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

void appSendConfig() { char b[640]; configJson(b, sizeof(b)); appSend("C", b); }
void appSendStatus() { char b[640]; statusJson(b, sizeof(b)); appSend("S", b); }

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
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_FOCUS, LOW);
  digitalWrite(PIN_SHUTTER, LOW);
  gpio_hold_dis(GPIO_BTN);
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_GENIE, INPUT_PULLUP);
  Serial.begin(115200);

  // woken by the button: ignore that press until it is released
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO) btnIgnore = true;

  loadSettings();
  ledFlash(300);                                   // hello: one long flash at power-on
  tslBegin();
  xTaskCreate(sensorTask, "sensors", 3072, nullptr, 3, nullptr);
  attachInterrupt(digitalPinToInterrupt(PIN_GENIE), genieIsr, FALLING);

  NimBLEDevice::init(BLE_NAME);
  NimBLEDevice::setSecurityAuth(true, true, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_YESNO);
  if (bleAddr.length() == 17) bleStatus = "Paired (not connected)";
  setupAppLink();

  WiFi.mode(WIFI_OFF);
  applyWifi();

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
  lastActivity = millis();
  Serial.printf("Smart Intervalometer ready. Light sensor: %s\n", tslOk ? "OK" : "not found");
}

uint8_t lowBatCount = 0;
uint32_t lastBatCheck = 0;

void loop() {
  uint32_t now = millis();
  if (cfg.wifiOn) server.handleClient();
  if (wifiDirty) { wifiDirty = false; delay(200); applyWifi(); }
  handleButton();
  ledTick();
  tslPoll();
  tick();

  if (appCmdReady) { String c = appCmd; appCmdReady = false; handleAppCommand(c); lastActivity = now; }
  if (appConnected && now - lastAppStatus > 500) { lastAppStatus = now; appSendStatus(); }

  if (pairRequested) {
    if (appConnected) appSendStatus();
    blePair();
    pairRequested = false;
  }

  // Bluetooth camera: (re)connect while a run is active, never mid-exposure,
  // only when the next interval shot is at least 3 s away (trigger modes: any time armed)
  if (cfg.useBle && state != IDLE && state != EXPOSING && !bleConnected() &&
      now - lastConnectTry > 10000 &&
      (state == ARMED || (int32_t)(nextShotAt - now) > 3000)) {
    lastConnectTry = now;
    bleConnect();
  }

  // Power: sleep when the battery is empty, or after 30 min doing nothing
  if (now - lastBatCheck > 5000) {
    lastBatCheck = now;
    uint32_t mv = batMv;
    lowBatCount = (mv > 2500 && mv < 3350) ? lowBatCount + 1 : 0;   // < 2.5 V = no battery reading
    if (lowBatCount >= 3) goToSleep();
  }
  bool busy = state != IDLE || appConnected || (cfg.wifiOn && WiFi.softAPgetStationNum() > 0);
  if (busy) lastActivity = now;
  else if (now - lastActivity > IDLE_SLEEP_MS) goToSleep();

  delay(2);
}
