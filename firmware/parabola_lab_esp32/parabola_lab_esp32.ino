// Parabola Lab: ESP32 firmware v13
// Board: "ESP32 Dev Module"   Libraries: ESP32Servo (Kevin Harrington), Preferences (comes with the ESP32 core)
// Bluetooth link to the control page, with the same JSON lines as USB. The infrared gates, the timing laser and the
// receiver are supported by the code but are not used on the final launcher.
#include <ESP32Servo.h>
#include <Preferences.h>
#include <esp_system.h>
#include <driver/gpio.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>

// ---------- Bluetooth: the same JSON lines as the USB cable ----------
// BLE UART (Nordic UART service). The control page connects with its Connect button; then the USB cable is only
// needed for uploading new code, and the device runs from its own 5 V supply.
#define BLE_NAME    "ParabolaLab"
#define NUS_SERVICE "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // page -> ESP32 (write)
#define NUS_TX      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // ESP32 -> page (notify)
BLECharacteristic *bleTx = nullptr;
volatile bool bleConn = false;
portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;
char bleBuf[512];                       // bytes written by the page: filled in the BLE task, emptied in loop()
volatile uint16_t bleHead = 0, bleTail = 0;
String bleLine;

class SrvCb : public BLEServerCallbacks {
  void onConnect(BLEServer *s) override { bleConn = true; }
  void onDisconnect(BLEServer *s) override { bleConn = false; s->startAdvertising(); }   // ready for the next connection
};
class RxCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    String v = c->getValue();
    for (unsigned i = 0; i < v.length(); i++) {
      portENTER_CRITICAL(&bleMux);
      uint16_t nx = (bleHead + 1) % sizeof bleBuf;
      if (nx != bleTail) { bleBuf[bleHead] = v[i]; bleHead = nx; }
      portEXIT_CRITICAL(&bleMux);
    }
  }
};

// Every reply goes to USB and, when a page is connected over Bluetooth, to BLE in 20-byte notifications
class DualOut : public Print {
  char buf[200];
  size_t n = 0;
  void sendBle() {
    for (size_t i = 0; i < n; i += 20) { size_t k = n - i < 20 ? n - i : 20; bleTx->setValue((uint8_t *)buf + i, k); bleTx->notify(); delay(3); }
    n = 0;
  }
 public:
  size_t write(uint8_t c) override {
    Serial.write(c);
    if (!bleConn || !bleTx) { n = 0; return 1; }
    buf[n++] = (char)c;
    if (c == '\n' || n == sizeof buf) sendBle();
    return 1;
  }
};
DualOut Out;

void bleBegin() {
  BLEDevice::init(BLE_NAME);
  BLEServer *srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCb());
  BLEService *svc = srv->createService(NUS_SERVICE);
  bleTx = svc->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  bleTx->addDescriptor(new BLE2902());
  BLECharacteristic *rx = svc->createCharacteristic(NUS_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCb());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

// ---------- pins ----------
const int PIN_PITCH  = 18;  // MG996R signal, through 1k (R5): a servo plug put on backwards can't damage the pin
const int PIN_LSERVO = 19;  // SG90 signal (pointing laser, on the post under the barrel), through 1k (R6)
const int PIN_LASER  = 25;  // 1k -> Q1 2N2222 base: pointing laser. On while awake (off with {"off":1}, back on with a laser command)
const int PIN_TLASER = 26;  // 1k -> Q3 2N2222 base: timing laser. On while awake, off for 60 ms in the receiver test
const int PIN_READY  = 2;   // green READY LED (also the on-board LED)
const int PIN_G1     = 34;  // gate 1 (33 mm before the muzzle, the ball passes it first): FC-51 OUT. Input-only pin
const int PIN_G2     = 35;  // gate 2 (8 mm before the muzzle): FC-51 OUT. Power both from 3.3 V, never 5 V
const int RX_PINS[2] = {33, 32};  // laser receiver OUT (the MIDDLE pin of the 3-pin board), powered from 3.3 V: D33. If nothing drives
int       rxPin      = 33;        // D33 at start-up but something drives D32 (the v7-v9 wiring), D32 is used instead
const int PIN_BUZZ   = 16;  // 1k -> Q2 2N2222 base; buzzer (+) on 5V with a 1N4148 across it
#define BUZZ_PASSIVE 0      // 1 if the buzzer only clicks on DC (passive type): it is then driven with a 2.7 kHz tone

// ---------- calibration: edit after measuring ----------
// Nov 2026 CAD: the barrel hits the laser canon at ~53 deg and the protractor reads 0-50, so the range is 0-50.
const int   NA = 6;
const float ANGLES[NA]   = {0, 10, 20, 30, 40, 50};             // calibration points; any angle between them is interpolated
// 1230 us holds the barrel level. A smaller pulse raises it, about 9 us per degree; a higher pulse would tip the
// muzzle down, which must never happen.
int         PITCH_US[NA] = {1230, 1140, 1050, 960, 870, 780};    // pulse at each point (goes DOWN as the angle goes up)
const float ANGLE_MIN = 0, ANGLE_MAX = 50;                       // allowed range (raise only if the barrel really clears higher)
// CALIBRATION MODE: no stop at the top yet (500 = the servo's end), so jog up slowly and watch the laser holder.
// The bottom stop is 1270 (about 4 deg below level): the muzzle can't tip down.
const int   PITCH_MIN_US = 500, PITCH_MAX_US = 1270;
const int   LZ_MIN_US = 600, LZ_MAX_US = 2400;             // SG90 end stops are near 500 / 2500: stay clear so it never stalls
const int      LZ_BACKLASH_US    = 40;       // SG90 gear play: overshoot by this much, then come back, so every move ends from the same side
const uint32_t RX_TEST_AT_MS     = 100;      // after the laser moves: receiver self-test, then the ready beep, then arming
const uint32_t LAND_LOCKOUT_MS   = 300;      // after arming, ignore the receiver this long (a hand near the track)
// Gates: either polarity works. The level just before the shot counts as "clear", and the first change is the ball.
const float    GATE_S            = 0.0250;   // distance between the two gates in metres (calipers)
const uint32_t GATE_PAIR_US      = 500000;   // gate 2 must follow gate 1 within 0.5 s (slow enough to show with a finger)
const float    GATE_V_MIN = 0.04, GATE_V_MAX = 15.0;   // m/s; outside this it wasn't the ball
const uint32_t RX_LOCKOUT_US     = 100000;   // ignore the receiver for 100 ms after gate 2 (every flight is longer)
const uint32_t FLIGHT_TIMEOUT_US = 2000000;  // no landing seen 2 s after gate 2: give up on the time
const uint32_t ARM_TIMEOUT_MS    = 120000;   // armed and nothing landed in 2 min: disarm quietly
const uint32_t IDLE_MS           = 15UL * 60 * 1000;  // 15 min without a command: lasers off, servos released, until the next command

// ---------- timing receiver ----------
// Read with the ADC, so the KY-018 LDR and a digital laser-receiver module both work, either polarity.
// Before every shot the timing laser goes off for 60 ms. That gives the lit and dark levels, a threshold
// between them, and the time the sensor takes to cross it (an LDR needs a few ms), which comes off t_ms.
const int      RX_PCT       = 25;    // threshold 25 % of the way from lit to dark, early in the LDR's swing
const int      RX_MIN_SWING = 400;   // lit -> dark in ADC counts (of 4095); less: laser off-centre or too much room light
const uint32_t RX_SLOW_US   = 6000;  // a bounce can lift the ball out of the beam ~10 ms after it lands: warn above 6 ms
const int      RX_CONFIRM   = 3;     // readings in a row past the threshold make a break, so one noisy reading doesn't
const int      RX_N = 600, RX_DT_US = 100;  // self-test: 600 readings 100 µs apart = 60 ms with the laser off

// Pointing laser: servo pulse (µs) for dot positions on the ruler (cm), interpolated piecewise-linear. Measured by
// the team with the ruler (bigger pulse = dot further away). A table saved from the laptop page (in flash) takes
// priority; {"cal_laser":[]} comes back to this one.
const int   CAL_MAX = 16;
const int   CAL_N0  = 14;
const float CAL_CM0[CAL_N0] = {10.5, 13, 15, 19, 21, 26, 31, 35, 38, 41.5, 46.5, 51, 57, 59};
const int   CAL_US0[CAL_N0] = { 950, 1000, 1050, 1100, 1130, 1175, 1220, 1240, 1260, 1270, 1290, 1310, 1330, 1346};

struct Cal { int n; float cm[CAL_MAX]; int us[CAL_MAX]; } cal;
bool calSaved = false;
Preferences prefs;

Servo pitch, lservo;
volatile bool armed = false;
volatile uint32_t t1 = 0, t2 = 0;      // when the ball reached gate 1 / gate 2 (µs), 0 = not yet
volatile uint8_t g1Clear = 0, g2Clear = 0;   // each gate's level with no ball, read when arming
bool gatesOn = false, sentV = false;
uint32_t rxFirst = 0, liveEnd = 0;     // liveEnd: {"live":s} runs until then
uint32_t armStart = 0, armedAt = 0, lastCmd = 0;
int rxRun = 0, armStage = 0;          // armStage 1: laser moving, receiver test next · 2: ready beep, then arm
int pitchUs = 1500, lzUs = 1500;      // last pulses, sent again when the servos wake up
bool asleep = false;
String line;

int rxLit = 0, rxThr = 2048, rxPol = 1;   // rxPol +1: a cut beam reads higher than the lit level
uint32_t rxLatUs = 0;
bool rxOk = false;
uint16_t rxTr[RX_N];
uint32_t watchEnd = 0, wStart = 0;        // {"rx_watch":s}: every beam break is reported until watchEnd
bool wCut = false;
int wRun = 0;

// ---------- buzzer: short non-blocking patterns (on, off, on, ... ms, 0 = end) ----------
// The "ready" beep ends before the receiver starts watching.
const uint16_t BZ_BOOT[]  = {80, 0};
const uint16_t BZ_READY[] = {60, 0};
const uint16_t BZ_DONE[]  = {50, 70, 50, 0};
const uint16_t BZ_FAIL[]  = {400, 0};
const uint16_t BZ_WARN[]  = {40, 60, 40, 60, 40, 0};
const uint16_t *bzPat = nullptr;
uint8_t bzIdx = 0;
uint32_t bzT = 0;
bool muted = false;
#if BUZZ_PASSIVE
ESP32PWM buzzPwm;
void buzz(bool on) { buzzPwm.writeScaled(on && !muted ? 0.5 : 0.0); }
#else
void buzz(bool on) { digitalWrite(PIN_BUZZ, on && !muted ? HIGH : LOW); }
#endif
void beep(const uint16_t *p) { bzPat = p; bzIdx = 0; bzT = millis(); buzz(true); }
void buzzTick() {
  if (!bzPat || millis() - bzT < bzPat[bzIdx]) return;
  bzT = millis();
  if (!bzPat[++bzIdx]) { bzPat = nullptr; buzz(false); return; }
  buzz(bzIdx % 2 == 0);   // even steps sound, odd steps are pauses
}

// ---------- IR gates ----------
void IRAM_ATTR isrG1() { if (armed && !t1 && digitalRead(PIN_G1) != g1Clear) t1 = micros(); }
void IRAM_ATTR isrG2() { if (armed && t1 && !t2 && digitalRead(PIN_G2) != g2Clear) t2 = micros(); }
void resetGates() { noInterrupts(); t1 = 0; t2 = 0; interrupts(); }

// An FC-51 output sits at 0 V or 3.3 V. D34/D35 have no pull resistors, so an open pin drifts in between:
// 25 ms (more than one mains cycle) of clean levels means something is connected.
bool gateDriven(int pin) {
  bool ok = true;
  for (int i = 0; i < 50; i++) { int a = analogRead(pin); if (a > 700 && a < 3300) ok = false; delayMicroseconds(500); }
  pinMode(pin, INPUT);   // analogRead took the pin: back to digital
  return ok;
}
void gatesOff() {
  if (gatesOn) { detachInterrupt(digitalPinToInterrupt(PIN_G1)); detachInterrupt(digitalPinToInterrupt(PIN_G2)); }
  gatesOn = false;
}
void resetShot() { resetGates(); rxRun = 0; sentV = false; }

void calDefaults() {
  cal.n = CAL_N0;
  for (int i = 0; i < CAL_N0; i++) { cal.cm[i] = CAL_CM0[i]; cal.us[i] = CAL_US0[i]; }
  calSaved = false;
}

void loadCal() {
  Cal c;
  prefs.begin("plab", false);
  bool ok = prefs.getBytes("cal", &c, sizeof c) == sizeof c && c.n >= 2 && c.n <= CAL_MAX;
  prefs.end();
  if (ok) { cal = c; calSaved = true; }
}

void printCal() {
  Out.print("{\"cal_laser\":[");
  for (int i = 0; i < cal.n; i++) Out.printf("%s[%.1f,%d]", i ? "," : "", cal.cm[i], cal.us[i]);
  Out.printf("],\"saved\":%d}\n", calSaved);
}

// {"cal_laser":[[cm,us],...]} with cm increasing; {"cal_laser":[]} goes back to the table above
void setCal(const String& s) {
  int at = s.indexOf(':', s.indexOf("\"cal_laser\""));
  if (at < 0) { Out.println("{\"err\":\"cal_laser needs a list\"}"); return; }
  const char* p = s.c_str() + at;
  float v[2 * CAL_MAX + 1];
  int k = 0;
  while (*p && k <= 2 * CAL_MAX) {
    char* e;
    float x = strtof(p, &e);
    if (e != p) { v[k++] = x; p = e; } else p++;
  }
  if (k == 0) {
    calDefaults();
    prefs.begin("plab", false); prefs.remove("cal"); prefs.end();
    printCal();
    return;
  }
  int n = k / 2;
  bool ok = k % 2 == 0 && n >= 2 && n <= CAL_MAX;
  for (int i = 0; ok && i < n; i++)
    ok = v[2 * i + 1] >= LZ_MIN_US && v[2 * i + 1] <= LZ_MAX_US && (i == 0 || v[2 * i] > v[2 * i - 2]);
  if (!ok) { Out.printf("{\"err\":\"cal_laser: 2-16 [cm,us] pairs, cm increasing, us %d-%d\"}\n", LZ_MIN_US, LZ_MAX_US); return; }
  cal.n = n;
  for (int i = 0; i < n; i++) { cal.cm[i] = v[2 * i]; cal.us[i] = (int)lroundf(v[2 * i + 1]); }
  prefs.begin("plab", false); prefs.putBytes("cal", &cal, sizeof cal); prefs.end();
  calSaved = true;
  printCal();
}

// piecewise-linear; past either end it continues the first / last segment
int laserUs(float cm) {
  int i = 1;
  while (i < cal.n - 1 && cm > cal.cm[i]) i++;
  float u = cal.us[i - 1] + (cal.us[i] - cal.us[i - 1]) * (cm - cal.cm[i - 1]) / (cal.cm[i] - cal.cm[i - 1]);
  return constrain((int)lroundf(u), LZ_MIN_US, LZ_MAX_US);
}

// any angle in the allowed range, e.g. 47.5: piecewise-linear between the calibrated pulses
void setAngle(float deg) {
  if (!(deg >= ANGLE_MIN && deg <= ANGLE_MAX)) {
    Out.printf("{\"err\":\"angle must be %.0f-%.0f\"}\n", ANGLE_MIN, ANGLE_MAX);
    return;
  }
  int i = 1;
  while (i < NA - 1 && deg > ANGLES[i]) i++;
  float u = PITCH_US[i - 1] + (PITCH_US[i] - PITCH_US[i - 1]) * (deg - ANGLES[i - 1]) / (ANGLES[i] - ANGLES[i - 1]);
  pitchUs = constrain((int)lroundf(u), PITCH_MIN_US, PITCH_MAX_US);
  pitch.writeMicroseconds(pitchUs);
  Out.printf("{\"ok\":\"angle\",\"deg\":%.1f,\"us\":%d}\n", deg, pitchUs);
}

// same final direction for every move (calibration and shots), so the gear play always sits on one side
void writeLaser(int us) {
  lzUs = constrain(us, LZ_MIN_US, LZ_MAX_US);
  lservo.writeMicroseconds(constrain(lzUs + LZ_BACKLASH_US, LZ_MIN_US, LZ_MAX_US));
  delay(150);
  lservo.writeMicroseconds(lzUs);
}

// ---------- timing receiver ----------
int rxRead(int n) { long s = 0; for (int i = 0; i < n; i++) s += analogRead(rxPin); return s / n; }
// The receiver's output only pulls down: 0 V while it sees the laser, nothing at all in the dark. The ESP32's own
// pull-up makes "nothing" read as 4095. The first analogRead after a pinMode clears the pull, so it comes after one.
void rxPull() { analogRead(rxPin); gpio_pullup_en((gpio_num_t)rxPin); delay(2); }
// true when nothing drives the pin: it follows its own pull-up and pull-down
bool pinFloats(int pin, int *u = nullptr, int *d = nullptr) {
  pinMode(pin, INPUT_PULLUP);   delay(5); int up = digitalRead(pin);
  pinMode(pin, INPUT_PULLDOWN); delay(5); int dn = digitalRead(pin);
  pinMode(pin, INPUT);          // no pulls again, analogRead takes the pin back
  if (u) *u = up;
  if (d) *d = dn;
  return up == 1 && dn == 0;
}
// What is on the pin, from how fast its own ~45k pull-up can raise it:
//   LINK_OPEN  goes high at once: nothing there but a wire
//   LINK_DEAD  takes milliseconds: it is charging the receiver board's 100 nF capacitor, so the wire reaches the
//              board but the board has no supply (or its wires are in the wrong order)
//   LINK_LIVE  won't follow the pull-up or the pull-down: something really drives it
enum { LINK_OPEN, LINK_DEAD, LINK_LIVE };
int rxLink(int pin, uint32_t *riseUs = nullptr) {
  pinMode(pin, INPUT_PULLDOWN); delay(25);
  int st = LINK_LIVE; uint32_t us = 0;
  if (digitalRead(pin) == LOW) {
    pinMode(pin, INPUT_PULLUP);
    uint32_t t0 = micros();
    while (digitalRead(pin) == LOW && micros() - t0 < 40000) {}
    us = micros() - t0;
    if (digitalRead(pin) == HIGH) st = us < 200 ? LINK_OPEN : LINK_DEAD;
  }
  pinMode(pin, INPUT);
  if (riseUs) *riseUs = us;
  return st;
}
void pickRx() { rxPin = rxLink(RX_PINS[0]) == LINK_OPEN && rxLink(RX_PINS[1]) != LINK_OPEN ? RX_PINS[1] : RX_PINS[0]; rxPull(); }

// {"live":s}: bench test. Nothing has to be mounted: hold a gate's clear and black LEDs face to face, or shine any
// laser on the receiver, and watch the page. 8 reports a second; quick changes between two reports are still counted.
// Gate level 0 = the black diode sees the IR beam, 1 = beam cut (or the two aren't facing each other).
int  lvG[2], lvN[2], lvLo, lvHi;
bool lvOk[2];
int  lvRx;              // LINK_* of the receiver
uint32_t lvRise = 0;
uint32_t lvAt = 0, lvChk = 0, lvT1 = 0, lvEdge[2];
void liveCheck() {   // which gates are really connected; repeated, so a wire fixed during the test shows up
  lvOk[0] = gateDriven(PIN_G1); lvOk[1] = gateDriven(PIN_G2);
  lvChk = millis();
}
void liveStart(int sec) {
  lvN[0] = lvN[1] = 0; lvT1 = 0; lvLo = 4095; lvHi = 0; lvEdge[0] = lvEdge[1] = millis();
  liveCheck();
  pickRx(); lvRx = rxLink(rxPin, &lvRise); rxPull();
  lvG[0] = digitalRead(PIN_G1); lvG[1] = digitalRead(PIN_G2);
  liveEnd = millis() + sec * 1000UL;
}
void liveTick() {
  if ((int32_t)(millis() - liveEnd) >= 0) { liveEnd = 0; digitalWrite(PIN_TLASER, HIGH); Out.println("{\"ok\":\"live_end\"}"); return; }
  lastCmd = millis();   // no sleep during a test
  if (millis() - lvChk > 2000) liveCheck();
  const int P[2] = {PIN_G1, PIN_G2};
  for (int i = 0; i < 2; i++) {
    int l = digitalRead(P[i]);
    if (l == lvG[i] || millis() - lvEdge[i] < 3) continue;   // 3 ms: a comparator chatters while the beam is half cut
    lvG[i] = l; lvEdge[i] = millis(); lvN[i]++;
    if (!l) continue;
    if (i == 0) lvT1 = micros() | 1;                         // gate 1 cut, then gate 2: the same sum as in a real shot
    else if (lvT1) {
      uint32_t dt = micros() - lvT1; lvT1 = 0;
      if (dt < 3000000) Out.printf("{\"hand\":{\"dt_ms\":%.1f,\"v\":%.3f}}\n", dt / 1000.0f, GATE_S / (dt * 1e-6f));
    }
  }
  int a = analogRead(rxPin);
  if (a < lvLo) lvLo = a;
  if (a > lvHi) lvHi = a;
  if (millis() - lvAt < 125) return;
  lvAt = millis();
  Out.printf("{\"live\":{\"g\":[%d,%d],\"n\":[%d,%d],\"ok\":[%d,%d],\"rx\":%d,\"lo\":%d,\"hi\":%d,\"rx_ok\":%d,\"st\":%d,\"rise\":%lu,\"pin\":%d,\"tl\":%d}}\n",
             lvG[0], lvG[1], lvN[0], lvN[1], lvOk[0], lvOk[1], a, lvLo, lvHi, 1, lvRx, (unsigned long)lvRise, rxPin, digitalRead(PIN_TLASER));
  lvLo = 4095; lvHi = 0;
}
bool rxCut(int a) { return (a - rxThr) * rxPol > 0; }   // past the threshold, towards dark

// Laser off for 60 ms and back on: lit and dark levels, threshold, and the sensor's delay to cross it.
// If the receiver doesn't see the laser clearly, rxOk is false and the last good values stay.
void rxSelfTest() {
  int lit = rxRead(32);
  digitalWrite(PIN_TLASER, LOW);
  uint32_t t0 = micros();
  for (int i = 0; i < RX_N; i++) {
    while (micros() - t0 < (uint32_t)i * RX_DT_US) {}
    rxTr[i] = analogRead(rxPin);
  }
  digitalWrite(PIN_TLASER, HIGH);
  long d = 0;
  for (int i = RX_N - 20; i < RX_N; i++) d += rxTr[i];
  int dark = d / 20, swing = dark - lit, pol = swing >= 0 ? 1 : -1, thr = lit + swing * RX_PCT / 100, at = -1;
  for (int i = 0, run = 0; i < RX_N && at < 0; i++) {
    if ((rxTr[i] - thr) * pol > 0) { if (++run == RX_CONFIRM) at = i - RX_CONFIRM + 1; }
    else run = 0;
  }
  rxOk = abs(swing) >= RX_MIN_SWING && at >= 0;
  if (rxOk) { rxLit = lit; rxThr = thr; rxPol = pol; rxLatUs = (uint32_t)at * RX_DT_US; }
  // give the sensor up to 300 ms to see the laser again (an LDR recovers in a few ms)
  for (uint32_t w = millis(); rxOk && millis() - w < 300 && rxCut(rxRead(4)); ) {}
  Out.printf("{\"rx\":{\"lit\":%d,\"dark\":%d,\"thr\":%d,\"lat_us\":%ld,\"ok\":%d}}\n",
                lit, dark, thr, at < 0 ? -1L : (long)at * RX_DT_US, rxOk);
}

// disarm; the pointing laser stays on (it is on whenever the device is awake)
void finishShot() {
  if (liveEnd) { liveEnd = 0; digitalWrite(PIN_TLASER, HIGH); }
  armed = false;
  armStage = 0;
  gatesOff();
  digitalWrite(PIN_READY, LOW);
}

// {"rx_test":n}: n self-tests in a row, the bench test of the receiver. Disarms first
void rxTest(int n) {
  finishShot();
  watchEnd = 0;
  for (int i = 0; i < constrain(n, 1, 10); i++) { rxSelfTest(); delay(200); feedLoopWDT(); }
  Out.println("{\"ok\":\"rx_test\"}");
}

// {"rx_watch":s}: for s seconds, report how long every beam break lasts (drop test, alignment)
void rxWatch(int s) {
  finishShot();
  rxSelfTest();
  if (!rxOk) { Out.println("{\"warn\":\"rx_weak\"}"); return; }
  s = constrain(s, 1, 120);
  watchEnd = millis() + s * 1000UL;
  wCut = false; wRun = 0;
  Out.printf("{\"ok\":\"rx_watch\",\"s\":%d}\n", s);
}

// {"rx_scan":n}: wiring check of the receiver, slower than the self-test.
// n times: timing laser on 400 ms, then off 400 ms, average of each. Then the pin with a pull-up and a
// pull-down: if it follows them, nothing drives it (wire off, wrong pin, or the sensor has no power).
void rxScan(int n) {
  finishShot();
  watchEnd = 0;
  for (int i = 0; i < constrain(n, 1, 5); i++) {
    digitalWrite(PIN_TLASER, HIGH); delay(400); int on = rxRead(32);
    digitalWrite(PIN_TLASER, LOW);  delay(400); int off = rxRead(32);
    Out.printf("{\"rx_scan\":{\"laser_on\":%d,\"laser_off\":%d}}\n", on, off);
    feedLoopWDT();
  }
  digitalWrite(PIN_TLASER, HIGH);
  int up, dn; bool fl = pinFloats(rxPin, &up, &dn);
  uint32_t us; int st = rxLink(rxPin, &us); rxPull();
  Out.printf("{\"rx_pin\":{\"pin\":%d,\"pullup\":%d,\"pulldown\":%d,\"floating\":%d,\"st\":%d,\"rise\":%lu}}\n", rxPin, up, dn, fl, st, (unsigned long)us);
  feedLoopWDT();
  // which analog pin follows the timing laser? Finds a sensor wire on the wrong pin. Pins the firmware drives
  // or the gates use are left out. Two on/off rounds must agree, so a floating pin's noise doesn't count.
  const int P[] = {33, 32, 36, 39, 27, 14, 12, 13, 4, 15};
  const int NP = sizeof(P) / sizeof(P[0]);
  int on[2][NP], off[2][NP];
  for (int r = 0; r < 2; r++) {
    digitalWrite(PIN_TLASER, HIGH); delay(350);
    for (int k = 0; k < NP; k++) { long s = 0; for (int j = 0; j < 8; j++) s += analogRead(P[k]); on[r][k] = s / 8; }
    digitalWrite(PIN_TLASER, LOW);  delay(350);
    for (int k = 0; k < NP; k++) { long s = 0; for (int j = 0; j < 8; j++) s += analogRead(P[k]); off[r][k] = s / 8; }
    feedLoopWDT();
  }
  digitalWrite(PIN_TLASER, HIGH);
  char buf[420]; int len = 0; buf[0] = 0;
  for (int k = 0; k < NP; k++) {
    int d0 = off[0][k] - on[0][k], d1 = off[1][k] - on[1][k];
    if (abs(d0) >= 200 && abs(d1) >= 200 && (d0 > 0) == (d1 > 0) && len < (int)sizeof(buf) - 50)
      len += snprintf(buf + len, sizeof(buf) - len, "%s{\"pin\":%d,\"on\":%d,\"off\":%d}", len ? "," : "", P[k], on[1][k], off[1][k]);
  }
  Out.printf("{\"rx_find\":[%s]}\n", buf);
}

void watchTick() {
  if ((int32_t)(millis() - watchEnd) >= 0) { watchEnd = 0; Out.println("{\"ok\":\"rx_watch_end\"}"); return; }
  bool c = rxCut(analogRead(rxPin));
  if (c == wCut) { wRun = 0; return; }
  if (++wRun < RX_CONFIRM) return;
  wCut = c; wRun = 0;
  if (c) wStart = micros();
  else Out.printf("{\"rx_break\":%.1f}\n", (micros() - wStart) / 1000.0f);
}

// point the laser at the predicted landing spot; the receiver test, ready beep and arming follow
void setLaser(float cm) {
  int us = laserUs(cm);
  bool extrap = cm < cal.cm[0] || cm > cal.cm[cal.n - 1];
  finishShot();
  watchEnd = 0; liveEnd = 0;
  writeLaser(us);
  digitalWrite(PIN_LASER, HIGH);
  armed = false;
  armStage = 1;
  armStart = millis();
  Out.printf("{\"ok\":\"laser\",\"cm\":%.1f,\"us\":%d,\"extrap\":%d,\"cal\":%d}\n", cm, us, extrap, calSaved);
}

void arm() {
  armStage = 0;
  bool d1 = gateDriven(PIN_G1), d2 = gateDriven(PIN_G2);
  g1Clear = digitalRead(PIN_G1); g2Clear = digitalRead(PIN_G2);
  resetShot();
  armed = true;
  armedAt = millis();
  if (d1 && d2) {   // interrupts only during a shot, and only with both gates connected
    attachInterrupt(digitalPinToInterrupt(PIN_G1), isrG1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_G2), isrG2, CHANGE);
    gatesOn = true;
  }
  digitalWrite(PIN_READY, HIGH);
  // g = connected, l = level: 1 before the shot means that gate doesn't see its beam, so it will miss the ball
  Out.printf("{\"ok\":\"armed\",\"g1\":%d,\"g2\":%d,\"l1\":%d,\"l2\":%d,\"rx\":%d}\n", d1, d2, g1Clear, g2Clear, rxOk);
  if (rxOk && rxCut(rxRead(4))) { Out.println("{\"warn\":\"blocked\",\"rx\":1}"); beep(BZ_WARN); }
}

// 15 min without a command: lasers off and servos released (no hum, no heat); the next command wakes it
void sleepNow() {
  finishShot();
  watchEnd = 0; liveEnd = 0;
  digitalWrite(PIN_TLASER, LOW);
  digitalWrite(PIN_LASER, LOW);
  pitch.detach();
  lservo.detach();
  asleep = true;
  Out.println("{\"ok\":\"sleep\"}");
}

void wake() {
  if (!asleep) return;
  asleep = false;
  pitch.attach(PIN_PITCH, 500, 2500);    pitch.writeMicroseconds(pitchUs);
  lservo.attach(PIN_LSERVO, 500, 2500);  lservo.writeMicroseconds(lzUs);
  digitalWrite(PIN_TLASER, HIGH);
  digitalWrite(PIN_LASER, HIGH);
  Out.println("{\"ok\":\"wake\"}");
}

// sent at boot, so the laptop page can say why the ESP32 restarted
const char* resetWhy() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "power";      // also the EN button, an upload, and the page opening the port
    case ESP_RST_BROWNOUT: return "brownout";   // the 3.3 V dipped: weak USB cable or port
    case ESP_RST_PANIC:    return "crash";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "watchdog";
    case ESP_RST_SW:       return "software";
    default:               return "other";
  }
}

float numAfter(const String& s, const char* key) {
  int i = s.indexOf(key);
  if (i < 0) return NAN;
  i = s.indexOf(':', i);
  return s.substring(i + 1).toFloat();
}

void handle(const String& s) {
  float v;
  lastCmd = millis();
  wake();
  if      (s.indexOf("\"cal_laser\"") >= 0)         setCal(s);
  else if (s.indexOf("\"cal_get\"") >= 0)           printCal();
  else if (!isnan(v = numAfter(s, "\"angle\"")))    setAngle(v);
  else if (!isnan(v = numAfter(s, "\"laser_cm\""))) setLaser(v);
  else if (!isnan(v = numAfter(s, "\"pitch_us\""))) {
    pitchUs = constrain((int)v, PITCH_MIN_US, PITCH_MAX_US);
    pitch.writeMicroseconds(pitchUs);
    Out.printf("{\"ok\":\"pitch_us\",\"us\":%d}\n", pitchUs);
  }
  else if (!isnan(v = numAfter(s, "\"laser_us\""))) { writeLaser((int)v); digitalWrite(PIN_LASER, HIGH); Out.printf("{\"ok\":\"laser_us\",\"us\":%d}\n", lzUs); }
  else if (!isnan(v = numAfter(s, "\"rx_test\"")))  rxTest((int)v);
  else if (!isnan(v = numAfter(s, "\"rx_watch\""))) rxWatch((int)v);
  else if (!isnan(v = numAfter(s, "\"rx_scan\"")))  rxScan((int)v);
  else if (!isnan(v = numAfter(s, "\"live\""))) {
    finishShot(); watchEnd = 0;
    if (v > 0) { Out.println("{\"ok\":\"live\"}"); liveStart(constrain((int)v, 1, 600)); }
    else { if (liveEnd) digitalWrite(PIN_TLASER, HIGH); liveEnd = 0; Out.println("{\"ok\":\"live_end\"}"); }
  }
  else if (!isnan(v = numAfter(s, "\"tlaser\""))) { digitalWrite(PIN_TLASER, v != 0 ? HIGH : LOW); Out.printf("{\"ok\":\"tlaser\",\"on\":%d}\n", v != 0); }
  else if (!isnan(v = numAfter(s, "\"mute\"")))     { muted = v != 0; buzz(false); Out.printf("{\"ok\":\"mute\",\"on\":%d}\n", muted); }
  else if (s.indexOf("\"beep\"") >= 0) { beep(BZ_DONE); Out.println("{\"ok\":\"beep\"}"); }
  else if (s.indexOf("\"off\"") >= 0)  { finishShot(); watchEnd = 0; liveEnd = 0; digitalWrite(PIN_LASER, LOW); Out.println("{\"ok\":\"off\"}"); }
  else if (!isnan(v = numAfter(s, "\"laser\"")))   { digitalWrite(PIN_LASER, v != 0 ? HIGH : LOW); Out.printf("{\"ok\":\"laser\",\"on\":%d}\n", v != 0); }
  else if (s.indexOf("\"test\"") >= 0) {
    int a = rxRead(4);
    bool busy = armed;   // the connection test would take the pins away from a running shot
    int c1 = busy ? gatesOn : gateDriven(PIN_G1), c2 = busy ? gatesOn : gateDriven(PIN_G2);
    Out.printf("{\"rx_adc\":%d,\"rx_cut\":%d,\"rx_gpio\":%d,\"laser\":%d,\"tlaser\":%d,\"g1\":%d,\"g2\":%d,\"g1_ok\":%d,\"g2_ok\":%d}\n",
               a, rxOk && rxCut(a), rxPin, digitalRead(PIN_LASER), digitalRead(PIN_TLASER), digitalRead(PIN_G1), digitalRead(PIN_G2), c1, c2);
  }
  else Out.println("{\"err\":\"unknown command\"}");
}

void setup() {
  Serial.begin(115200);
  bleBegin();
  calDefaults();
  loadCal();
  pinMode(PIN_LASER, OUTPUT);  pinMode(PIN_TLASER, OUTPUT);  pinMode(PIN_READY, OUTPUT);
  digitalWrite(PIN_TLASER, HIGH);   // both lasers on while awake; the receiver pin is set up by analogRead, with no pull-up
  digitalWrite(PIN_LASER, HIGH);
  analogReadResolution(12);
  pinMode(PIN_G1, INPUT);      pinMode(PIN_G2, INPUT);
  pitch.setPeriodHertz(50);    pitch.attach(PIN_PITCH, 500, 2500);
  lservo.setPeriodHertz(50);   lservo.attach(PIN_LSERVO, 500, 2500);
#if BUZZ_PASSIVE
  buzzPwm.attachPin(PIN_BUZZ, 2700, 10);
#else
  pinMode(PIN_BUZZ, OUTPUT);
#endif
  buzz(false);
  setAngle(45);
  pickRx();
  delay(300);                  // the LDR settles under the laser before its first test
  rxSelfTest();
  if (!rxOk) Out.println("{\"warn\":\"rx_weak\"}");
  enableLoopWDT();             // if the loop ever hangs, the ESP32 restarts itself after 5 s
  lastCmd = millis();
  Out.printf("{\"ready\":1,\"fw\":13,\"cal\":%d,\"reset\":\"%s\",\"rx_gpio\":%d}\n", calSaved, resetWhy(), rxPin);
  beep(BZ_BOOT);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { line.trim(); if (line.length()) handle(line); line = ""; }
    else if (c != '\r' && line.length() < 400) line += c;   // a runaway line can't eat the memory
  }
  while (bleTail != bleHead) {   // the same parser for lines that came over Bluetooth
    portENTER_CRITICAL(&bleMux); char c = bleBuf[bleTail]; bleTail = (bleTail + 1) % sizeof bleBuf; portEXIT_CRITICAL(&bleMux);
    if (c == '\n') { bleLine.trim(); if (bleLine.length()) handle(bleLine); bleLine = ""; }
    else if (c != '\r' && bleLine.length() < 400) bleLine += c;
  }
  buzzTick();
  if (watchEnd) watchTick();
  if (liveEnd) liveTick();
  if (!asleep && millis() - lastCmd > IDLE_MS) sleepNow();
  if (armStage == 1 && millis() - armStart >= RX_TEST_AT_MS) {   // receiver test, then the ready beep (or the warning)
    rxSelfTest();
    if (!rxOk) Out.println("{\"warn\":\"rx_weak\"}");
    else if (rxLatUs > RX_SLOW_US) Out.printf("{\"warn\":\"rx_slow\",\"lat_us\":%lu}\n", (unsigned long)rxLatUs);
    beep(rxOk && rxLatUs <= RX_SLOW_US ? BZ_READY : BZ_WARN);
    armStage = 2;
  }
  if (armStage == 2 && !bzPat) arm();   // the beep is over before the receiver starts watching
  if (!armed) return;

  if (gatesOn && !sentV) {
    noInterrupts(); uint32_t a = t1, b = t2; interrupts();
    if (a && !b && micros() - a > GATE_PAIR_US) { resetGates(); Out.println("{\"warn\":\"slow\"}"); return; }   // gate 1 alone: a finger or a glitch, keep waiting
    if (b) {   // mean speed between the gates; the page converts it to the speed at the muzzle
      float v = GATE_S / ((b - a) * 1e-6f);
      if (!(v >= GATE_V_MIN && v <= GATE_V_MAX)) { Out.printf("{\"warn\":\"gates\",\"v\":%.2f}\n", v); resetGates(); return; }
      sentV = true; rxRun = 0;
      Out.printf("{\"v0\":%.3f,\"dt_us\":%lu}\n", v, (unsigned long)(b - a));
      if (!rxOk) { Out.println("{\"t_ms\":null,\"why\":\"rx\"}"); finishShot(); beep(BZ_DONE); return; }   // speed only
    }
  }

  if (sentV) {   // the ball is flying: t_ms = gate 2 -> first beam break, minus the sensor's own delay
    uint32_t now = micros(), b = t2;
    if (now - b > FLIGHT_TIMEOUT_US) { Out.println("{\"t_ms\":null,\"why\":\"timeout\"}"); finishShot(); beep(BZ_FAIL); return; }
    if (now - b < RX_LOCKOUT_US) return;
    if (!rxCut(analogRead(rxPin))) { rxRun = 0; return; }
    if (!rxRun++) rxFirst = now;
    if (rxRun < RX_CONFIRM) return;
    Out.printf("{\"landed\":1,\"t_ms\":%.2f,\"lat_us\":%lu}\n", (rxFirst - b - rxLatUs) / 1000.0f, (unsigned long)rxLatUs);
    finishShot(); beep(BZ_DONE);
    return;
  }

  // no speed (gates not connected, or they missed the ball): the receiver still tells when the ball lands
  if (millis() - armedAt > ARM_TIMEOUT_MS) { finishShot(); Out.println("{\"ok\":\"disarmed\"}"); return; }
  if (!rxOk || millis() - armedAt < LAND_LOCKOUT_MS) return;
  if (rxCut(analogRead(rxPin))) { if (++rxRun >= RX_CONFIRM) { Out.println("{\"landed\":1}"); finishShot(); beep(BZ_DONE); } }
  else rxRun = 0;
}
