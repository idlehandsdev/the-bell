// THE BELL: muon detecting Christmas ornament, firmware for the v1.0 board. ESP32-S3-WROOM-1, Arduino-ESP32 core.
// Arduino IDE: board "ESP32S3 Dev Module", USB CDC On Boot: Enabled, Flash Size 8MB,
// Partition Scheme "8M with spiffs (3MB APP/1.5MB SPIFFS)". Serial monitor 115200.
// After the first USB upload you can update over Wi-Fi: download firmware.bin (GitHub Releases) and pick it under
// FIRMWARE > UPLOAD on the bell's web page. (CHECK FOR UPDATE only works if you run your own update server.)
//
// Pin map (v1.0 board):
//   HIT_A IO4, HIT_B IO5 (comparator -> ~20 us peak-hold, active high)
//   PWM_TH IO6 (100k/1uF RC -> shared comparator threshold, 0..3.3 V)
//   BSENSE IO7 (VBAT/2), BIAS_EN IO18 (MIC2288 enable, 100k pull-down = OFF at boot)
//   LED R/G/B IO38/39/40 (AO3400 low-side, HIGH = on), SERVO IO41, PIEZO IO2/IO1 (v0.14, bridge drive)
//
// WEB PAGE (http://muonbell.local, or http://192.168.4.1 on the MUON-BELL hotspot, password muonbell):
//   live rates (10x/s), a scrolling hit raster (A, B, A·B), an activity console that says what every
//   button does, controls, self-test / sweep (run in the background), Wi-Fi setup, firmware upload.
//
// Serial commands (type + Enter): b, t <mV>, selftest, sweep, k, r g u w o, s, p, v, forget

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include "soc/gpio_reg.h"
#include "driver/gpio.h"
#include "version.h"
#include "types.h"
// Optional update server for CHECK FOR UPDATE (serves /version.json + /firmware.bin). Empty = off.
// Put  #define MUON_UPDATE_HOST "http://your-server:port"  in a local_config.h next to this file (not in git).
#if __has_include("local_config.h")
#include "local_config.h"
#endif
#ifndef MUON_UPDATE_HOST
#define MUON_UPDATE_HOST ""
#endif
const char *UPDATE_HOST = MUON_UPDATE_HOST;
const char *AP_SSID = "MUON-BELL", *AP_PASS = "muonbell";
Preferences prefs;
WebServer web(80);

constexpr int PIN_HIT_A = 4, PIN_HIT_B = 5, PIN_TH = 6, PIN_BSENSE = 7, PIN_BIAS_EN = 18;
constexpr int PIN_R = 38, PIN_G = 39, PIN_B = 40, PIN_SERVO = 41, PIN_PZ1 = 2, PIN_PZ2 = 1;
constexpr uint32_t COINC_US = 15;                  // coincidence window; peak-hold keeps HIT high ~20 us

// ---------------------------------------------------------------- hits (ISR)
volatile uint32_t cA = 0, cB = 0, cAB = 0;         // cumulative, never reset
volatile uint32_t lastA = 0, lastB = 0;            // micros() of last edge
volatile bool coincPend = false, singlePend = false;
volatile bool testPend = false;                     // RING test button: fake muon flash for filming
volatile uint32_t singleT = 0;
constexpr int EVN = 512;                           // event ring for the live raster
volatile uint32_t evMs[EVN]; volatile char evTy[EVN]; volatile uint32_t evSeq = 0;
static void IRAM_ATTR pushEv(char t) { uint32_t i = evSeq % EVN; evMs[i] = millis(); evTy[i] = t; evSeq = evSeq + 1; }
// diagnostics (v19): who fired first, A-B time gap, was the other HIT still high, did the edge follow a piezo click
extern uint32_t lastClickUs;
volatile uint32_t dStaleA = 0, dStaleB = 0;   // ISR ran but its own HIT pin was already LOW (edge serviced late / phantom)
volatile uint32_t dAfirst = 0, dBfirst = 0, dLvl = 0, dClkA = 0, dClkB = 0, dDt[5] = {0, 0, 0, 0, 0};   // dt bins: <1,<3,<6,<10,<15 us
static inline void IRAM_ATTR diagC(uint32_t dt, bool aFirst, int otherPin) {
  if (aFirst) dAfirst = dAfirst + 1; else dBfirst = dBfirst + 1;
  int k = dt < 1 ? 0 : dt < 3 ? 1 : dt < 6 ? 2 : dt < 10 ? 3 : 4; dDt[k] = dDt[k] + 1;
  if ((REG_READ(GPIO_IN_REG) >> otherPin) & 1) dLvl = dLvl + 1;
}
// v23: glitch-proof hits. A real hit holds its HIT line high ~20 us (peak-hold), so the pin must still read HIGH
// when the ISR runs (~2 us later). A few-ns spike that only trips the edge detector is rejected (counted as a glitch),
// and a coincidence needs BOTH HIT lines high at the same moment.
static inline bool IRAM_ATTR hiPin(int p) { return (REG_READ(GPIO_IN_REG) >> p) & 1; }
void IRAM_ATTR isrA() { uint32_t t = micros();
  if (!hiPin(PIN_HIT_A)) { dStaleA = dStaleA + 1; return; }               // glitch: not a hit
  cA = cA + 1; lastA = t; pushEv('A');
  if (t - lastClickUs < 40) dClkA = dClkA + 1;
  if (t - lastB < COINC_US && hiPin(PIN_HIT_B)) { cAB = cAB + 1; coincPend = true; singlePend = false; pushEv('C'); diagC(t - lastB, false, PIN_HIT_B); } else { singlePend = true; singleT = t; } }
void IRAM_ATTR isrB() { uint32_t t = micros();
  if (!hiPin(PIN_HIT_B)) { dStaleB = dStaleB + 1; return; }
  cB = cB + 1; lastB = t; pushEv('B');
  if (t - lastClickUs < 40) dClkB = dClkB + 1;
  if (t - lastA < COINC_US && hiPin(PIN_HIT_A)) { cAB = cAB + 1; coincPend = true; singlePend = false; pushEv('C'); diagC(t - lastA, true, PIN_HIT_A); } else { singlePend = true; singleT = t; } }

// ---------------------------------------------------------------- activity log (console on the page + serial)
constexpr int LOGN = 120, LOGW = 140;
char logBuf[LOGN][LOGW]; uint32_t logSeq = 0;
SemaphoreHandle_t logMx;
void logf(const char *fmt, ...) {
  char tmp[LOGW]; va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof tmp, fmt, ap); va_end(ap);
  Serial.println(tmp);
  if (!logMx) return;
  xSemaphoreTake(logMx, portMAX_DELAY);
  snprintf(logBuf[logSeq % LOGN], LOGW, "%7.1f  %.120s", millis() / 1000.0f, tmp); logSeq++;
  xSemaphoreGive(logMx);
}

// ---------------------------------------------------------------- hardware helpers
bool bias = false; float thMv = 120;
bool baseR = 0, baseG = 0, baseB = 0, ticks = true, flashes = true, clicks = true;
volatile bool busy = false; char busyWhat[48] = "";
void setTh(float mv) { thMv = constrain(mv, 0, 3300); ledcWrite(PIN_TH, (uint32_t)(thMv / 3300.0f * 4095.0f)); }
void setBias(bool on) { bias = on; digitalWrite(PIN_BIAS_EN, on ? HIGH : LOW); }
// LEDs on LEDC PWM (25 kHz: no flicker/banding on camera). 256 = fully on (no switching edges), 0 = off.
constexpr uint32_t TEAL_B = 110;                   // muon colour: full green + this much blue (0..256)
void rawRGB(uint32_t r, uint32_t g, uint32_t b) { ledcWrite(PIN_R, r); ledcWrite(PIN_G, g); ledcWrite(PIN_B, b); }
void rawLed(bool r, bool g, bool b) { rawRGB(r ? 256 : 0, g ? 256 : 0, b ? 256 : 0); }
void muonLed() { rawRGB(0, 256, TEAL_B); }
void led(bool r, bool g, bool b) { baseR = r; baseG = g; baseB = b; rawLed(r, g, b); }
void servoUs(int us) { ledcWrite(PIN_SERVO, (uint32_t)us * 16383UL / 20000UL); }
// ---- bell wiggle: amplitude (deg each side of centre), wiggles per ring, stroke speed, dwell at each end
int16_t ringAmp = 20, ringCenter = 0;      // degrees; centre trim -45..45
uint8_t ringWiggles = 1;                   // back-and-forth cycles per ring
uint16_t ringStrokeMs = 80, ringDwellMs = 140;   // time to travel one stroke; wait at the end for the clapper
volatile bool ringing = false;
inline int degToUs(float deg) { return 1500 + (int)(deg * 10.5f); }    // SG90-ish: ~10.5 us per degree
void ringTask(void *) {
  float pos = ringCenter;
  auto moveTo = [&](float target) {        // ramp so 'speed' means something
    int steps = max(1, ringStrokeMs / 5);
    float start = pos;
    for (int k = 1; k <= steps; k++) { pos = start + (target - start) * k / steps; servoUs(degToUs(pos)); vTaskDelay(pdMS_TO_TICKS(5)); }
  };
  servoUs(degToUs(pos)); vTaskDelay(pdMS_TO_TICKS(20));
  for (int w = 0; w < ringWiggles; w++) {
    moveTo(ringCenter + ringAmp); vTaskDelay(pdMS_TO_TICKS(ringDwellMs));
    moveTo(ringCenter - ringAmp); vTaskDelay(pdMS_TO_TICKS(ringDwellMs));
  }
  moveTo(ringCenter); vTaskDelay(pdMS_TO_TICKS(150));
  ledcWrite(PIN_SERVO, 0);                 // limp: no hum between rings
  ringing = false; vTaskDelete(nullptr);
}
void flick() {
  if (ringing) return;
  ringing = true; xTaskCreatePinnedToCore(ringTask, "ring", 3072, nullptr, 1, nullptr, 1);
}
void beep() {
  for (int i = 0; i < 400; i++) {
    digitalWrite(PIN_PZ1, HIGH); digitalWrite(PIN_PZ2, LOW); delayMicroseconds(125);
    digitalWrite(PIN_PZ1, LOW);  digitalWrite(PIN_PZ2, HIGH); delayMicroseconds(125);
  }
  digitalWrite(PIN_PZ2, LOW);
}
// Geiger-style click: ONE fast edge on the piezo per hit. The bridge flips polarity (IO2/IO1 swap),
// a ~6.6 V step across the disc = a sharp "tick", no tone. Piezo is capacitive, so holding DC costs nothing.
bool pzState = false;
uint32_t clickSeq = 0, lastClickUs = 0;
void clickEvents() {
  if (!clicks) { clickSeq = evSeq; return; }
  if (evSeq != clickSeq && micros() - lastClickUs > 2000) {      // max ~500 clicks/s, then it buzzes like a Geiger counter
    clickSeq = evSeq; lastClickUs = micros(); pzState = !pzState;
    digitalWrite(PIN_PZ1, pzState); digitalWrite(PIN_PZ2, !pzState);
  }
}
float vbat() { return analogReadMilliVolts(PIN_BSENSE) * 2.0f / 1000.0f; }

// LED events: green flash on a coincidence, short red tick on a single (declared after 40 us with no partner)
extern uint16_t ringGapS;                          // min gap also limits the green flash
uint32_t lastGreenMs = 0; bool greenOnce = false;
uint32_t ledUntil = 0, nextTickOk = 0; bool ledBusy = false;
void ledEvents() {
  uint32_t now = millis();
  if (testPend) { testPend = false; muonLed(); ledUntil = now + 250; ledBusy = true; }   // always flashes, even with GREEN FLASH off
  else if (coincPend) { coincPend = false; singlePend = false;
    if (flashes && (!greenOnce || now - lastGreenMs >= ringGapS * 1000UL)) { greenOnce = true; lastGreenMs = now; muonLed(); ledUntil = now + 250; ledBusy = true; } }
  else if (singlePend && (micros() - singleT) > 40) {
    singlePend = false;
    if (ticks && !ledBusy && now >= nextTickOk) { rawLed(1, 0, 0); ledUntil = now + 12; nextTickOk = now + 45; ledBusy = true; }
  }
  if (ledBusy && (int32_t)(now - ledUntil) >= 0) { ledBusy = false; rawLed(baseR, baseG, baseB); }
}

// ---------------------------------------------------------------- live rates (sampled every 100 ms)
struct Snap { uint32_t ms, a, b, ab; };
Snap h100[11]; int h100i = 0;                      // 1 s window at 100 ms
Snap h1s[61];  int h1si = 0;                       // 60 s window at 1 s
float rA = 0, rB = 0, rAB = 0, rABmin = 0;
float hiA = 0, hiB = 0;                            // fraction of time HIT_A/B sit HIGH (stuck high = flooded / over threshold)
void sampleLevels() {
  static uint32_t t = 0, nA = 0, nB = 0, n = 0;
  uint32_t now = micros();
  if (now - t < 500) return;                       // sample every 0.5 ms
  t = now; n++; nA += digitalRead(PIN_HIT_A); nB += digitalRead(PIN_HIT_B);
  if (n >= 400) { hiA = nA / (float)n; hiB = nB / (float)n; n = nA = nB = 0; }   // update every ~0.2 s
}
void sampleRates() {
  static uint32_t t100 = 0, t1s = 0;
  uint32_t now = millis();
  if (now - t100 >= 100) {
    t100 = now; h100[h100i] = {now, cA, cB, cAB}; Snap &o = h100[(h100i + 1) % 11]; h100i = (h100i + 1) % 11;
    float dt = (now - o.ms) / 1000.0f;
    if (o.ms && dt > 0) { rA = (cA - o.a) / dt; rB = (cB - o.b) / dt; rAB = (cAB - o.ab) / dt; }
  }
  if (now - t1s >= 1000) {
    t1s = now; h1s[h1si] = {now, cA, cB, cAB}; Snap &o = h1s[(h1si + 1) % 61]; h1si = (h1si + 1) % 61;
    float dt = (now - o.ms) / 60000.0f;
    if (o.ms && dt > 0) rABmin = (cAB - o.ab) / dt;
    if (!busy) Serial.printf("A %6.0f/s  B %6.0f/s  AB %5.1f/min  th %.0f mV  bias %s\n", rA, rB, rABmin, thMv, bias ? "ON" : "off");
  }
}

// ---------------------------------------------------------------- settings + lifetime stats (flash, "bell" namespace)
uint8_t wifiMode = 0;          // 0 = SLEEPY (connected, modem sleep; full power while the page is open), 1 = ALWAYS ON, 2 = OFF WHEN IDLE (BOOT wakes it)
uint16_t awakeMin = 5;         // ornament mode: Wi-Fi stays on this long after boot / BOOT press / last page poll
bool biasBoot = true;          // bias on at power-up
uint16_t ringEvery = 1;        // ring the bell on every Nth muon
bool bellOn = true;            // BELL button: auto-ring on muons
uint16_t ringGapS = 0;        // ...but not more often than this
uint32_t lifeA0 = 0, lifeB0 = 0, lifeAB0 = 0, lifeUp0 = 0;
constexpr int HOURS = 48; uint16_t hourly[HOURS]; uint8_t hourIdx = 0; uint32_t hourStartAB = 0, hourStartMs = 0;
void loadAll() {
  thMv = prefs.getFloat("th", 120); ticks = prefs.getBool("ticks", true); flashes = prefs.getBool("flash", true);
  wifiMode = prefs.getUChar("wmode", 0); awakeMin = prefs.getUShort("awake", 5); biasBoot = prefs.getBool("biasboot", true);
  ringEvery = prefs.getUShort("ringn", 1); ringGapS = prefs.getUShort("ringgap", 0);
  bellOn = prefs.getBool("bellon", true); if (ringEvery == 0) ringEvery = 1;
  ringAmp = prefs.getShort("ramp", 20); ringCenter = prefs.getShort("rctr", 0); ringWiggles = prefs.getUChar("rwig", 1);
  ringStrokeMs = prefs.getUShort("rspd", 80); ringDwellMs = prefs.getUShort("rdwl", 140);
  uint8_t col = prefs.getUChar("led", 0); baseR = col & 1; baseG = col & 2; baseB = col & 4;
  lifeA0 = prefs.getULong("lA", 0); lifeB0 = prefs.getULong("lB", 0); lifeAB0 = prefs.getULong("lAB", 0); lifeUp0 = prefs.getULong("lUp", 0);
  memset(hourly, 0, sizeof hourly); prefs.getBytes("hourly", hourly, sizeof hourly); hourIdx = prefs.getUChar("hidx", 0) % HOURS;
}
void saveLed() { prefs.putUChar("led", (baseR ? 1 : 0) | (baseG ? 2 : 0) | (baseB ? 4 : 0)); }
void saveStats() {
  prefs.putULong("lA", lifeA0 + cA); prefs.putULong("lB", lifeB0 + cB); prefs.putULong("lAB", lifeAB0 + cAB);
  prefs.putULong("lUp", lifeUp0 + millis() / 1000);
  hourly[hourIdx] = cAB - hourStartAB;
  prefs.putBytes("hourly", hourly, sizeof hourly); prefs.putUChar("hidx", hourIdx);
}
void hourTick() {
  static uint32_t tSave = 0;
  uint32_t now = millis();
  if (now - hourStartMs >= 3600000UL) {
    hourly[hourIdx] = cAB - hourStartAB; hourIdx = (hourIdx + 1) % HOURS; hourly[hourIdx] = 0;
    hourStartAB = cAB; hourStartMs = now; saveStats();
  }
  if (now - tSave >= 600000UL) { tSave = now; saveStats(); }
}
void safeRestart() { saveStats(); delay(300); ESP.restart(); }

uint32_t ringSeen = 0, lastRingMs = 0, ringCount = 0;
uint32_t d0A = 0, d0B = 0, d0AB = 0, d0Ms = 0;          // diag baseline (DIAG reset)
void ringEvents() {
  if (cAB == ringSeen) return;
  uint32_t n = cAB - ringSeen; ringSeen = cAB;
  if (!bellOn || !ringEvery || busy) return;
  ringCount += n;
  if (ringCount >= ringEvery && millis() - lastRingMs >= ringGapS * 1000UL) { ringCount = 0; lastRingMs = millis(); flick(); }   // flick() skips if still swinging
}

// quiet mode for measurements: no LED flashes, no clicks (they can trigger the SiPMs themselves)
Quiet goQuiet() { Quiet q{ticks, flashes, clicks, baseR, baseG, baseB}; ticks = false; flashes = false; clicks = false; rawLed(0, 0, 0); baseR = baseG = baseB = 0; return q; }
void endQuiet(const Quiet &q) { ticks = q.t; flashes = q.f; clicks = q.c; led(q.r, q.g, q.b); }

// ---------------------------------------------------------------- background jobs (self-test, sweep, update)
void measure(int mv, uint32_t ms, uint32_t &a, uint32_t &b, uint32_t &ab) {
  setTh(mv); vTaskDelay(pdMS_TO_TICKS(600));
  uint32_t a0 = cA, b0 = cB, ab0 = cAB; vTaskDelay(pdMS_TO_TICKS(ms));
  a = cA - a0; b = cB - b0; ab = cAB - ab0;
}

void selftestTask(void *) {
  bool wasBias = bias; float wasTh = thMv; Quiet q = goQuiet();
  const int TH[] = {15, 25, 40, 60, 90, 130, 200, 300, 450}; const int NT = 9;
  uint32_t offA[NT], offB[NT], x;
  logf("SELF-TEST start (~60 s). LEDs off during measurements.");
  logf("1) bias OFF: counts here = electronics noise, not light");
  logf("   th_mV      A      B   (per 2 s)");
  setBias(false); vTaskDelay(pdMS_TO_TICKS(500));
  for (int i = 0; i < NT; i++) {
    snprintf(busyWhat, sizeof busyWhat, "self-test 1/3: %d mV", TH[i]);
    measure(TH[i], 2000, offA[i], offB[i], x); logf("   %5d %6lu %6lu", TH[i], (unsigned long)offA[i], (unsigned long)offB[i]);
  }
  int fA = -1, fB = -1;
  for (int i = 0; i < NT; i++) { if (fA < 0 && offA[i] == 0) fA = TH[i]; if (fB < 0 && offB[i] == 0) fB = TH[i]; }
  logf("   electronics quiet above: A %d mV, B %d mV%s", fA, fB, (fA < 0 || fB < 0) ? "  NOT QUIET: oscillation/chatter" : "");
  logf("2) bias ON (~29 V): SiPM dark counts + any light getting in");
  logf("   th_mV      A      B    AB   accidental");
  setBias(true); vTaskDelay(pdMS_TO_TICKS(1500));
  for (int i = 0; i < NT; i++) {
    snprintf(busyWhat, sizeof busyWhat, "self-test 2/3: %d mV", TH[i]);
    uint32_t a, b, ab; measure(TH[i], 2000, a, b, ab);
    float acc = 2 * COINC_US * 1e-6f * (a / 2.0f) * (b / 2.0f) * 2.0f;
    logf("   %5d %6lu %6lu %5lu   %.2f", TH[i], (unsigned long)a, (unsigned long)b, (unsigned long)ab, acc);
  }
  int lt = max(max(fA, fB), 40);
  snprintf(busyWhat, sizeof busyWhat, "self-test 3/3: LED leak");
  uint32_t a0, b0, ab0, a1, b1, ab1;
  rawLed(0, 0, 0); measure(lt, 3000, a0, b0, ab0);
  rawLed(1, 1, 1); measure(lt, 3000, a1, b1, ab1); rawLed(0, 0, 0);
  logf("3) own-LED leak at %d mV (3 s): off A %lu B %lu | white A %lu B %lu", lt, (unsigned long)a0, (unsigned long)b0, (unsigned long)a1, (unsigned long)b1);
  auto leak = [](uint32_t off, uint32_t on) { return on > off * 1.3f + 10; };
  logf("   A: %s   B: %s", leak(a0, a1) ? "LEAK" : "sealed", leak(b0, b1) ? "LEAK" : "sealed");
  if (b0 + b1 == 0) logf("   NOTE: B read 0 throughout. Uncover SiPM B with bias ON: still 0 = B channel dead.");
  if (a0 + a1 == 0) logf("   NOTE: A read 0 throughout. Uncover SiPM A with bias ON: still 0 = A channel dead.");
  logf("4) by hand: threshold %d mV, shine a torch around the blocker seams and watch the raster.", lt);
  setTh(wasTh); setBias(wasBias); endQuiet(q);
  logf("SELF-TEST done. Bias back %s, threshold %.0f mV.", bias ? "ON" : "OFF", thMv);
  busy = false; vTaskDelete(nullptr);
}

void sweepTask(void *) {
  float wasTh = thMv;
  if (!bias) { logf("SWEEP needs bias ON. Press BIAS first."); busy = false; vTaskDelete(nullptr); }
  Quiet q = goQuiet();
  logf("SWEEP 20..400 mV, 5 s per step (~2 min). LEDs + clicks off during the sweep."); logf("   th_mV      A      B    AB");
  for (int mv = 20; mv <= 400; mv += 20) {
    snprintf(busyWhat, sizeof busyWhat, "sweep: %d mV", mv);
    uint32_t a, b, ab; measure(mv, 5000, a, b, ab);
    logf("   %5d %6lu %6lu %5lu", mv, (unsigned long)a, (unsigned long)b, (unsigned long)ab);
  }
  setTh(wasTh); endQuiet(q); logf("SWEEP done. Threshold back to %.0f mV.", thMv);
  busy = false; vTaskDelete(nullptr);
}

void updateTask(void *) {
  logf("UPDATE: bias off, downloading %s/firmware.bin", UPDATE_HOST);
  setBias(false); rawLed(0, 0, 1);
  WiFiClient c; httpUpdate.rebootOnUpdate(false);
  httpUpdate.onProgress([](int cur, int tot) {
    static int lastPct = -10; int pct = tot ? cur * 100 / tot : 0;
    if (pct >= lastPct + 10) { lastPct = pct; logf("UPDATE: %d%%", pct); snprintf(busyWhat, sizeof busyWhat, "updating %d%%", pct); }
  });
  t_httpUpdate_return r = httpUpdate.update(c, String(UPDATE_HOST) + "/firmware.bin");
  if (r == HTTP_UPDATE_OK) { logf("UPDATE: done, rebooting in 2 s. The page reloads by itself."); vTaskDelay(pdMS_TO_TICKS(2000)); safeRestart(); }
  rawLed(1, 0, 0); logf("UPDATE failed: %s", httpUpdate.getLastErrorString().c_str());
  busy = false; vTaskDelete(nullptr);
}

bool startJob(TaskFunction_t fn, const char *what) {
  if (busy) { logf("busy (%s), try again when it finishes", busyWhat); return false; }
  busy = true; strncpy(busyWhat, what, sizeof busyWhat - 1);
  xTaskCreatePinnedToCore(fn, what, 8192, nullptr, 1, nullptr, 1);
  return true;
}

// ---------------------------------------------------------------- web page
const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta name=viewport content="width=device-width,initial-scale=1">
<title>THE BELL</title><style>
body{background:#0b0c0a;color:#e9e6d6;font:15px monospace;margin:12px;max-width:760px}
h1{font:700 26px Georgia,serif;margin:0}small,.dim{color:#8a8f7a}
.g{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;margin:10px 0}.c{background:#13150f;border:1px solid #2a2d22;border-radius:8px;padding:8px;text-align:center}
.n{font-size:30px;color:#2ee6c8}.u{font-size:11px;color:#8a8f7a}
canvas{width:100%;height:150px;background:#070806;border:1px solid #2a2d22;border-radius:8px;display:block}
button{background:#13150f;color:#ffb238;border:1px solid #ffb238;border-radius:6px;padding:11px 8px;margin:3px 1px;font:inherit;min-width:64px}
button:disabled{opacity:.35}button.on{background:#ffb238;color:#0b0c0a}
#log{background:#070806;border:1px solid #2a2d22;border-radius:8px;height:230px;overflow-y:auto;padding:8px;font-size:12px;white-space:pre;color:#cfe8c9}
#busy{color:#ffb238}input{width:100%}
input[type=text],input[type=password]{box-sizing:border-box;background:#0f110c;color:#e9e6d6;border:1px solid #2a2d22;border-radius:6px;padding:10px;margin:4px 0;font:inherit}
hr{border:0;border-top:1px solid #2a2d22;margin:14px 0}</style></head><body>
<h1>THE BELL</h1><small>muon ornament // v<span id=fw></span> // <span id=net></span></small>
<div class=g><div class=c>A<div class=n id=ra>-</div><div class=u>hits/s</div></div><div class=c>B<div class=n id=rb>-</div><div class=u>hits/s</div></div>
<div class=c>A&middot;B<div class=n id=rab>-</div><div class=u>per min (last 60 s) &middot; chance &asymp; <span id=acc>-</span>/min</div></div></div>
<canvas id=cv></canvas>
<div class=dim style="font-size:12px;margin:4px 0 8px">last 10 s &middot; rows: <span style="color:#ff5a4a">A</span> &middot; <span style="color:#ffb238">B</span> &middot; <span style="color:#2ee6c8">A&middot;B muon</span> &middot; totals A <b id=ca>-</b> B <b id=cb>-</b> A&middot;B <b id=cab>-</b></div>
<div id=flood style="color:#ff5a4a;font-weight:700"></div><div>bias <b id=bias>-</b> &middot; threshold <b id=thv>-</b> mV &middot; VBAT <b id=v>-</b> &middot; <span id=busy></span></div>
<input type=range id=th min=10 max=600 step=5 onchange="go('th?mv='+this.value)">
<button id=bb onclick="go('bias')">BIAS</button><button class=job onclick="go('selftest')">SELF-TEST</button><button class=job onclick="go('sweep')">SWEEP</button><button onclick="go('ring')">RING</button><button onclick="go('beep')">BEEP</button><br>
<button onclick="go('led?c=r')">RED</button><button onclick="go('led?c=g')">GREEN</button><button onclick="go('led?c=u')">BLUE</button><button onclick="go('led?c=w')">WHITE</button><button onclick="go('led?c=o')">OFF</button><button id=tk onclick="go('ticks')">RED TICKS</button><button id=ck onclick="go('clicks')">CLICKS</button><button id=fl onclick="go('flashes')">GREEN FLASH</button><button id=bl onclick="go('bell')">BELL</button>
<div style="display:flex;justify-content:space-between;align-items:end;margin-top:10px"><small>CONSOLE</small><button style="min-width:0;padding:4px 8px" onclick="log.textContent=''">CLEAR</button></div>
<div id=log></div>
<hr><small>ORNAMENT</small> <span id=stl class=dim></span><br>
<div style="margin:6px 0">lifetime: <b id=lab>-</b> muons &middot; <b id=la>-</b> A &middot; <b id=lb>-</b> B &middot; running <b id=lup>-</b></div>
<canvas id=hc style="height:70px"></canvas><div class=dim style="font-size:12px">muons per hour, last 48 h (right = this hour)</div>
<div style="margin-top:8px"><button id=m0 onclick="go('mode?m=0');setTimeout(st,300)">SLEEPY</button><button id=m1 onclick="go('mode?m=1');setTimeout(st,300)">ALWAYS ON</button><button id=m2 onclick="go('mode?m=2');setTimeout(st,300)">OFF WHEN IDLE</button><button onclick="if(confirm('Turn Wi-Fi off now? Press BOOT on the board to bring it back.'))go('wifioff')">WI-FI OFF NOW</button></div>
<div style="display:grid;grid-template-columns:auto 80px;gap:6px;align-items:center;margin-top:6px">
<span>off-when-idle window (min)</span><input type=number id=aw min=1 max=120 onchange="go('cfg?awake='+this.value)">
<span>bias ON at power-up</span><input type=checkbox id=bbx onchange="go('cfg?biasboot='+(this.checked?1:0))" style="width:auto"></div>
<button onclick="if(confirm('Reset lifetime stats?'))go('resetstats')">RESET STATS</button>
<hr><small>DIAGNOSTICS</small> <button onclick="go('diagreset')">RESET DIAG</button> <button onclick="go('pwrtest?k=cpu')">CPU 80/240 x20</button> <button onclick="go('pwrtest?k=wifi')">WI-FI SLEEP x20</button> <button onclick="go('pwrtest?k=both')">BOTH x20</button><pre id=dg style="font-size:12px;white-space:pre-wrap">-</pre>
<hr><small>BELL</small> <span class=dim style="font-size:12px">settings save automatically; swing sliders test-ring on release</span>
<div id=bellp style="display:grid;grid-template-columns:110px 1fr 70px;gap:6px;align-items:center;margin-top:6px"></div>
<button onclick="go('ring')">TEST RING</button>
<hr><small>WI-FI</small>
<form method=post action=/wifi><input type=text name=ssid placeholder="network name" autocapitalize=none autocorrect=off>
<input type=password name=pass placeholder="password"><button>CONNECT</button></form>
<button onclick="if(confirm('Forget saved Wi-Fi?'))go('forget')">FORGET WI-FI</button>
<hr><small>FIRMWARE</small> v<span id=fwv2></span> <span id=updmsg></span><br><button class=job onclick="chk()">CHECK FOR UPDATE</button>
<div style="margin-top:8px"><input type=file id=fwf accept=".bin"> <button class=job onclick="upl()">UPLOAD .bin</button> <span id=uplmsg></span></div>
<script>
let es=0,ls=0,evs=[],fails=0;const W=10000;
function go(u){fetch('/'+u)}
function chk(){updmsg.textContent='checking...';fetch('/checkupdate').then(r=>r.json()).then(j=>{
 if(j.error){updmsg.textContent=j.error;return}
 if(j.latest>j.current)updmsg.innerHTML='v'+j.latest+' available '+(j.notes?'('+j.notes+') ':'')+'<button onclick="doUp()">UPDATE</button>';
 else updmsg.textContent='up to date (server v'+j.latest+')'})}
function upl(){const f=fwf.files[0];if(!f){uplmsg.textContent='pick firmware.bin first';return}
 if(!confirm('Install '+f.name+'? The bell turns the bias off, flashes, and reboots.'))return;
 const x=new XMLHttpRequest(),fd=new FormData();fd.append('fw',f,f.name);
 x.upload.onprogress=e=>{if(e.lengthComputable)uplmsg.textContent='uploading '+Math.round(100*e.loaded/e.total)+'%'};
 x.onload=()=>{uplmsg.textContent=x.responseText};x.onerror=()=>{uplmsg.textContent='upload failed'};
 x.open('POST','/upload');x.send(fd)}
function doUp(){if(confirm('Install the update? The bell reboots when done.')){updmsg.textContent='see console';go('doupdate')}}
function fmt(x){return x>=100?Math.round(x):x.toFixed(1)}
function poll(){fetch('/live?e='+es+'&l='+ls).then(r=>r.json()).then(s=>{fails=0;
 ra.textContent=fmt(s.ra);rb.textContent=fmt(s.rb);rab.textContent=s.rabm.toFixed(1);acc.textContent=(2*15e-6*s.ra*s.rb*60).toFixed(1);ca.textContent=s.ca;cb.textContent=s.cb;cab.textContent=s.cab;
 bias.textContent=s.bias?'ON':'off';bb.className=s.bias?'on':'';tk.className=s.ticks?'on':'';ck.className=s.clicks?'on':'';fl.className=s.flashes?'on':'';bl.className=s.bell?'on':'';thv.textContent=s.th;v.textContent=s.v.toFixed(2)+' V';
 fw.textContent=s.fw;fwv2.textContent=s.fw;net.textContent=s.net;if(document.activeElement!==th)th.value=s.th;
 let fz=[];if(s.hia>0.5)fz.push('A');if(s.hib>0.5)fz.push('B');
 flood.textContent=fz.length?'⚠ '+fz.join(' + ')+' stuck HIGH ('+Math.round(100*Math.max(s.hia,s.hib))+'% of the time): too much light (leak) or threshold below the amp DC level. No pulses can be counted.':'';
 busy.textContent=s.busy?'BUSY: '+s.busy:'';document.querySelectorAll('.job').forEach(b=>b.disabled=!!s.busy);
 const off=Date.now()-s.now;for(const e of s.ev)evs.push([e[0]+off,e[1]]);es=s.es;
 if(s.log.length){const atBot=log.scrollTop+log.clientHeight>=log.scrollHeight-20;log.textContent+=s.log.join('\n')+'\n';if(atBot)log.scrollTop=log.scrollHeight}ls=s.ls;
}).catch(()=>{if(++fails==3)log.textContent+='-- lost connection (rebooting?) --\n'}).finally(()=>setTimeout(poll,120))}
function draw(){const c=cv,x=c.getContext('2d'),w=c.width=c.clientWidth*devicePixelRatio,h=c.height=c.clientHeight*devicePixelRatio,t=Date.now();
 evs=evs.filter(e=>t-e[0]<W);const rows={A:[h*.2,'#ff5a4a'],B:[h*.5,'#ffb238'],C:[h*.8,'#2ee6c8']};
 x.strokeStyle='#1c1f17';for(let i=1;i<10;i++){const px=w-i*w/10;x.beginPath();x.moveTo(px,0);x.lineTo(px,h);x.stroke()}
 for(const e of evs){const r=rows[e[1]];if(!r)continue;const px=w-(t-e[0])/W*w;x.fillStyle=r[1];
  if(e[1]=='C'){x.globalAlpha=1;x.fillRect(px-2,0,4,h);}else{x.globalAlpha=Math.max(.25,1-(t-e[0])/W);x.fillRect(px-1,r[0]-h*.12,2,h*.24)}}
 x.globalAlpha=1;requestAnimationFrame(draw)}
const BELL=[['ringn','ring every',1,20,1,' muon(s)',1],['ringgap','min gap',0,120,1,' s',1],['ramp','swing angle',1,80,1,'°'],['rctr','centre trim',-45,45,1,'°'],['rwig','wiggles',1,10,1,'x'],['rspd','stroke time',5,600,5,' ms'],['rdwl','dwell at end',0,800,10,' ms']];
bellp.innerHTML=BELL.map(b=>`<span>${b[1]}</span><input type=range id=s_${b[0]} min=${b[2]} max=${b[3]} step=${b[4]} oninput="this.dataset.t=Date.now();o_${b[0]}.textContent=this.value+'${b[5]}'" onchange="this.dataset.t=Date.now();go('cfg?${b[0]}='+this.value+(b[6]?'':'&test=1'))"><b id=o_${b[0]}>-</b>`).join('');
function hms(s){const d=Math.floor(s/86400),h=Math.floor(s%86400/3600),m=Math.floor(s%3600/60);return (d?d+'d ':'')+h+'h '+m+'m'}
function st(){fetch('/stats').then(r=>r.json()).then(s=>{lab.textContent=s.lifeAB;la.textContent=s.lifeA;lb.textContent=s.lifeB;lup.textContent=hms(s.lifeUp);
 m0.className=s.wmode==0?'on':'';m1.className=s.wmode==1?'on':'';m2.className=s.wmode==2?'on':'';
 stl.textContent=['(Wi-Fi low-power, wakes when you open this page)','(Wi-Fi always full power)','(Wi-Fi turns off '+s.awake+' min after you close this page; BOOT wakes it)'][s.wmode];
 for(const [el,v] of [[aw,s.awake]])if(document.activeElement!==el)el.value=v;bbx.checked=!!s.biasboot;
 for(const b of BELL){const el=document.getElementById('s_'+b[0]);if(document.activeElement!==el&&!(Date.now()-(el.dataset.t||0)<15000)){el.value=s[b[0]];document.getElementById('o_'+b[0]).textContent=s[b[0]]+b[5]}}
 const c=hc,x=c.getContext('2d'),w=c.width=c.clientWidth*devicePixelRatio,h=c.height=c.clientHeight*devicePixelRatio,mx=Math.max(1,...s.hourly),bw=w/s.hourly.length;
 s.hourly.forEach((v,i)=>{x.fillStyle=i==s.hourly.length-1?'#ffb238':'#2ee6c8';const bh=v/mx*(h-4);x.fillRect(i*bw+1,h-bh,bw-2,bh)})})}
function dgf(){fetch('/diag').then(r=>r.json()).then(d=>{const m=Math.max(d.min,1e-3),pc=(x,y)=>y?Math.round(100*x/y)+'%':'-';
 dg.textContent='since reset '+d.min.toFixed(1)+' min | A '+d.a+'  B '+d.b+'  A·B '+d.ab+' ('+(d.ab/m).toFixed(1)+'/min)\n'+
 'B alone '+(d.b-d.ab)+'  A alone '+(d.a-d.ab)+' | A·B/B '+pc(d.ab,d.b)+'\n'+
 'A·B: A first '+d.af+', B first '+d.bf+' | other HIT still high '+pc(d.lvl,d.ab)+'\n'+
 'A-B gap us  <1:'+d.dt[0]+'  1-3:'+d.dt[1]+'  3-6:'+d.dt[2]+'  6-10:'+d.dt[3]+'  10-15:'+d.dt[4]+'\n'+
 'edges <40us after a piezo click: A '+d.ca+' ('+pc(d.ca,d.a)+')  B '+d.cb+' ('+pc(d.cb,d.b)+')  [clicks '+(d.clicks?'on':'off')+']\n'+
 'Wi-Fi RSSI '+d.rssi+' dBm  ch '+d.ch+'  AP '+d.ap+' | CPU '+d.mhz+' MHz\n'+
 'glitches rejected (edge but pin already low): A '+d.sa+'  B '+d.sb+' | int cfg A '+d.ra+' B '+d.rb})}
poll();draw();st();dgf();setInterval(st,10000);setInterval(dgf,2000);
</script></body></html>)HTML";

String netInfo = "";
void sendLive() {
  touchWifi();
  uint32_t eSince = web.arg("e").toInt(), lSince = web.arg("l").toInt();
  String j; j.reserve(4096);
  char b[200];
  String n = netInfo; n.replace("\"", "'");
  snprintf(b, sizeof b, "{\"now\":%lu,\"ra\":%.1f,\"rb\":%.1f,\"rab\":%.2f,\"rabm\":%.2f,\"ca\":%lu,\"cb\":%lu,\"cab\":%lu,",
           (unsigned long)millis(), rA, rB, rAB, rABmin, (unsigned long)cA, (unsigned long)cB, (unsigned long)cAB); j += b;
  snprintf(b, sizeof b, "\"hia\":%.2f,\"hib\":%.2f,\"bias\":%d,\"ticks\":%d,\"clicks\":%d,\"flashes\":%d,\"bell\":%d,\"th\":%.0f,\"v\":%.2f,\"fw\":%d,\"busy\":\"%s\",\"net\":\"", hiA, hiB, bias, ticks, clicks, flashes, bellOn, thMv, vbat(), FW_VERSION, busy ? busyWhat : "");
  j += b; j += n; j += "\",\"ev\":[";
  uint32_t es = evSeq, start = eSince;
  if (es - start > 150 || start > es) start = es > 150 ? es - 150 : 0;   // cap: at high rates show the newest 150
  if (eSince == 0) start = es;                                             // first poll: start fresh
  for (uint32_t s = start; s < es; s++) {
    uint32_t i = s % EVN; snprintf(b, sizeof b, "%s[%lu,\"%c\"]", s == start ? "" : ",", (unsigned long)evMs[i], evTy[i]); j += b;
  }
  snprintf(b, sizeof b, "],\"es\":%lu,\"log\":[", (unsigned long)es); j += b;
  xSemaphoreTake(logMx, portMAX_DELAY);
  uint32_t ls = logSeq, l0 = lSince;
  if (ls - l0 > LOGN || l0 > ls) l0 = ls > LOGN ? ls - LOGN : 0;
  for (uint32_t s = l0; s < ls; s++) {
    String t = logBuf[s % LOGN]; t.replace("\\", "/"); t.replace("\"", "'");
    if (s != l0) j += ","; j += "\""; j += t; j += "\"";
  }
  xSemaphoreGive(logMx);
  snprintf(b, sizeof b, "],\"ls\":%lu}", (unsigned long)ls); j += b;
  web.send(200, "application/json", j);
}

bool wifiUp = false, wifiAwake = true; uint32_t wifiUntil = 0, lastReqMs = 0;
void wifiPower(bool awake) {                       // full power (snappy page) vs modem sleep (~25 mA less... a lot less)
  if (awake == wifiAwake) return;
  wifiAwake = awake; logf("power: %s", awake ? "page open -> 240 MHz, Wi-Fi full" : "idle -> 80 MHz, modem sleep");
  if (awake) { setCpuFrequencyMhz(240); WiFi.setSleep(false); }
  else { WiFi.setSleep(true); setCpuFrequencyMhz(80); }
}
void touchWifi() { wifiUntil = millis() + awakeMin * 60000UL; lastReqMs = millis(); if (wifiUp) wifiPower(true); }
void wifiStart() {
  if (wifiUp) { touchWifi(); return; }
  setCpuFrequencyMhz(240);
  String ss = prefs.getString("ssid", ""), pw = prefs.getString("pass", "");
  bool home = false;
  if (ss.length()) {
    WiFi.mode(WIFI_STA); WiFi.setHostname("muonbell"); WiFi.setSleep(false);   // no modem sleep while testing
    WiFi.setAutoReconnect(true); WiFi.begin(ss.c_str(), pw.c_str());
    Serial.printf("Wi-Fi: joining %s", ss.c_str());
    for (int i = 0; i < 60 && WiFi.status() != WL_CONNECTED; i++) { delay(250); Serial.print("."); }
    Serial.println();
    home = WiFi.status() == WL_CONNECTED;
  }
  if (home) {
    netInfo = ss + " / " + WiFi.localIP().toString();
    logf("Wi-Fi: on %s, http://muonbell.local or http://%s", ss.c_str(), WiFi.localIP().toString().c_str());
    logf("Wi-Fi link: RSSI %d dBm, channel %d, AP %s", WiFi.RSSI(), WiFi.channel(), WiFi.BSSIDstr().c_str());
  } else {
    WiFi.disconnect(true); WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS); WiFi.setSleep(false);
    netInfo = String("hotspot ") + AP_SSID + " / " + WiFi.softAPIP().toString() + (ss.length() ? String(" (couldn't join ") + ss + ")" : String(""));
    logf("Wi-Fi: hotspot %s / %s, http://%s%s", AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str(), ss.length() ? " (couldn't join saved network)" : "");
  }
  if (MDNS.begin("muonbell")) MDNS.addService("http", "tcp", 80);
  ArduinoOTA.begin();
  web.begin();
  wifiUp = true; wifiAwake = false; touchWifi();
  if (wifiMode == 0) logf("SLEEPY mode: Wi-Fi stays connected in modem sleep; full power while the page is open.");
  if (wifiMode == 2) logf("OFF-WHEN-IDLE mode: Wi-Fi turns off %u min after the last page visit. Press BOOT to wake it.", awakeMin);
}
void wifiStop() {
  if (!wifiUp) return;
  logf("Wi-Fi off (off-when-idle mode). Still counting. Press BOOT to bring the page back.");
  saveStats();
  web.stop(); ArduinoOTA.end(); MDNS.end();
  WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
  setCpuFrequencyMhz(80);
  wifiUp = false; wifiAwake = false;
}
void routesSetup() {
  ArduinoOTA.setHostname("muonbell");
  ArduinoOTA.onStart([] { saveStats(); setBias(false); rawLed(0, 0, 1); logf("IDE upload started, bias off"); });
  web.on("/", [] { web.send_P(200, "text/html", PAGE); });
  web.on("/live", sendLive);
  web.on("/wifi", HTTP_POST, [] {
    String ns = web.arg("ssid"), np = web.arg("pass"); ns.trim();
    if (!ns.length()) { web.send(400, "text/plain", "network name missing"); return; }
    prefs.putString("ssid", ns); prefs.putString("pass", np);
    logf("Wi-Fi: saved '%s', rebooting to join it", ns.c_str());
    web.send(200, "text/html", String("<body style='background:#0b0c0a;color:#e9e6d6;font:16px monospace;padding:16px'>Saved. Rebooting and joining <b>") + ns +
             "</b>.<br><br>Switch your phone back to that network, then open <b>http://muonbell.local</b>.<br>If it can't connect, MUON-BELL comes back.</body>");
    delay(800); safeRestart();
  });
  web.on("/forget", [] { prefs.remove("ssid"); prefs.remove("pass"); logf("Wi-Fi: forgotten, rebooting into the hotspot"); web.send(200, "text/plain", "ok"); delay(500); safeRestart(); });
  web.on("/checkupdate", [] {
    if (WiFi.getMode() != WIFI_STA) { web.send(200, "application/json", "{\"error\":\"join your home Wi-Fi first (below)\"}"); return; }
    if (!UPDATE_HOST[0]) { web.send(200, "application/json", "{\"error\":\"no update server set: use UPLOAD .bin below\"}"); return; }
    logf("UPDATE: checking %s/version.json", UPDATE_HOST);
    HTTPClient h; h.setTimeout(4000); h.begin(String(UPDATE_HOST) + "/version.json");
    int code = h.GET();
    if (code != 200) { logf("UPDATE: server not reachable (%d)", code); web.send(200, "application/json", String("{\"error\":\"update server not reachable (") + code + ")\"}"); h.end(); return; }
    String body = h.getString(); h.end();
    int latest = 0; int i = body.indexOf("\"version\""); if (i >= 0) latest = body.substring(body.indexOf(':', i) + 1).toInt();
    String notes = ""; int k = body.indexOf("\"notes\"");
    if (k >= 0) { int q1 = body.indexOf('"', body.indexOf(':', k) + 1); int q2 = body.indexOf('"', q1 + 1); if (q1 > 0 && q2 > q1) notes = body.substring(q1 + 1, q2); }
    notes.replace("\\", ""); notes.replace("\"", "'");
    logf("UPDATE: this is v%d, server has v%d%s", FW_VERSION, latest, latest > FW_VERSION ? " (newer)" : "");
    web.send(200, "application/json", String("{\"current\":") + FW_VERSION + ",\"latest\":" + latest + ",\"notes\":\"" + notes + "\"}");
  });
  // firmware upload from the browser (no server needed): POST multipart "fw" = firmware.bin
  web.on("/upload", HTTP_POST, [] {
    bool ok = !Update.hasError();
    web.send(200, "text/plain", ok ? "done, rebooting..." : String("FAILED: ") + Update.errorString());
    logf(ok ? "UPLOAD: done, rebooting" : "UPLOAD: failed (%s)", Update.errorString());
    if (ok) { delay(500); safeRestart(); }
  }, [] {
    HTTPUpload &u = web.upload(); touchWifi();
    if (u.status == UPLOAD_FILE_START) {
      setBias(false); logf("UPLOAD: %s, bias off, flashing...", u.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) logf("UPLOAD: begin failed (%s)", Update.errorString());
    } else if (u.status == UPLOAD_FILE_WRITE) {
      if (Update.write(u.buf, u.currentSize) != u.currentSize) logf("UPLOAD: write failed (%s)", Update.errorString());
    } else if (u.status == UPLOAD_FILE_END) {
      if (Update.end(true)) logf("UPLOAD: %u bytes OK", (unsigned)u.totalSize); else logf("UPLOAD: end failed (%s)", Update.errorString());
    } else if (u.status == UPLOAD_FILE_ABORTED) { Update.abort(); logf("UPLOAD: aborted"); }
  });
  web.on("/doupdate", [] {
    if (WiFi.getMode() != WIFI_STA) { web.send(200, "text/plain", "join your home Wi-Fi first"); return; }
    web.send(200, "text/plain", startJob(updateTask, "update") ? "started, watch the console" : "busy");
  });
  web.on("/selftest", [] { web.send(200, "text/plain", startJob(selftestTask, "self-test") ? "started" : "busy"); });
  web.on("/sweep", [] { web.send(200, "text/plain", startJob(sweepTask, "sweep") ? "started" : "busy"); });
  web.on("/bias", [] {
    if (busy) { logf("busy (%s): bias not changed", busyWhat); web.send(200, "text/plain", "busy"); return; }
    setBias(!bias);
    logf(bias ? "BIAS ON: boost enabled (IO18 high), SiPMs at ~29 V. Keep them covered." : "BIAS OFF: boost disabled, SiPMs unpowered.");
    web.send(200, "text/plain", "ok");
  });
  web.on("/th", [] { setTh(web.arg("mv").toFloat()); prefs.putFloat("th", thMv); logf("THRESHOLD %.0f mV (PWM on IO6, settles in ~0.5 s)", thMv); web.send(200, "text/plain", "ok"); });
  web.on("/clicks", [] { clicks = !clicks; prefs.putBool("clicks", clicks); logf("CLICKS %s (piezo tick on every hit)", clicks ? "on" : "off"); web.send(200, "text/plain", "ok"); });
  web.on("/ticks", [] { ticks = !ticks; prefs.putBool("ticks", ticks); logf("RED TICKS %s (green muon flashes always on)", ticks ? "on" : "off"); web.send(200, "text/plain", "ok"); });
  web.on("/ring", [] { web.send(200, "text/plain", "ok"); logf("RING: %u wiggle(s), +/-%d deg around %d, %u ms strokes, %u ms dwell", ringWiggles, ringAmp, ringCenter, ringStrokeMs, ringDwellMs); testPend = true; flick(); });
  web.on("/beep", [] { web.send(200, "text/plain", "ok"); logf("BEEP: piezo 4 kHz, 100 ms"); beep(); });
  web.on("/led", [] {
    String c = web.arg("c");
    if (c == "r") led(1, 0, 0); else if (c == "g") led(0, 1, 0); else if (c == "u") led(0, 0, 1);
    else if (c == "w") led(1, 1, 1); else led(0, 0, 0);
    saveLed();
    logf("LED %s", c == "r" ? "red" : c == "g" ? "green" : c == "u" ? "blue" : c == "w" ? "white" : "off");
    web.send(200, "text/plain", "ok");
  });
  web.on("/bell", [] { bellOn = !bellOn; prefs.putBool("bellon", bellOn); logf("BELL %s (every %u muon(s), min gap %u s)", bellOn ? "ON" : "OFF", ringEvery, ringGapS); web.send(200, "text/plain", "ok"); });
  web.on("/flashes", [] { flashes = !flashes; prefs.putBool("flash", flashes); logf("GREEN MUON FLASH %s", flashes ? "on" : "off"); web.send(200, "text/plain", "ok"); });
  web.on("/mode", [] {
    wifiMode = constrain(web.arg("m").toInt(), 0, 2); prefs.putUChar("wmode", wifiMode);
    logf("Wi-Fi mode: %s", wifiMode == 1 ? "ALWAYS ON (~135 mA)" : wifiMode == 2 ? "OFF WHEN IDLE (~40 mA when off, BOOT wakes it)" : "SLEEPY (connected, low power, full power while the page is open)");
    touchWifi(); web.send(200, "text/plain", "ok");
  });
  web.on("/cfg", [] {
    if (web.hasArg("awake")) { awakeMin = constrain(web.arg("awake").toInt(), 1, 120); prefs.putUShort("awake", awakeMin); touchWifi(); logf("awake window %u min", awakeMin); }
    if (web.hasArg("ringn")) { ringEvery = constrain(web.arg("ringn").toInt(), 1, 100); prefs.putUShort("ringn", ringEvery); logf("BELL: ring every %u muon(s)", ringEvery); }
    if (web.hasArg("ringgap")) { ringGapS = constrain(web.arg("ringgap").toInt(), 0, 3600); prefs.putUShort("ringgap", ringGapS); logf("BELL: at most one ring per %u s", ringGapS); }
    if (web.hasArg("ramp")) { ringAmp = constrain(web.arg("ramp").toInt(), 1, 80); prefs.putShort("ramp", ringAmp); }
    if (web.hasArg("rctr")) { ringCenter = constrain(web.arg("rctr").toInt(), -45, 45); prefs.putShort("rctr", ringCenter); }
    if (web.hasArg("rwig")) { ringWiggles = constrain(web.arg("rwig").toInt(), 1, 10); prefs.putUChar("rwig", ringWiggles); }
    if (web.hasArg("rspd")) { ringStrokeMs = constrain(web.arg("rspd").toInt(), 5, 1000); prefs.putUShort("rspd", ringStrokeMs); }
    if (web.hasArg("rdwl")) { ringDwellMs = constrain(web.arg("rdwl").toInt(), 0, 2000); prefs.putUShort("rdwl", ringDwellMs); }
    if (web.hasArg("ramp") || web.hasArg("rctr") || web.hasArg("rwig") || web.hasArg("rspd") || web.hasArg("rdwl"))
      logf("BELL: +/-%d deg around %d, %u wiggle(s), %u ms strokes, %u ms dwell", ringAmp, ringCenter, ringWiggles, ringStrokeMs, ringDwellMs);
    if (web.hasArg("test")) flick();
    if (web.hasArg("biasboot")) { biasBoot = web.arg("biasboot").toInt(); prefs.putBool("biasboot", biasBoot); logf("bias at power-up: %s", biasBoot ? "ON" : "OFF"); }
    web.send(200, "text/plain", "ok");
  });
  web.on("/wifioff", [] { web.send(200, "text/plain", "ok"); delay(200); wifiStop(); });
  web.on("/resetstats", [] {
    lifeA0 = lifeB0 = lifeAB0 = lifeUp0 = 0; memset(hourly, 0, sizeof hourly); hourIdx = 0;
    noInterrupts(); cA = 0; cB = 0; cAB = 0; d0A = d0B = d0AB = 0; dAfirst = dBfirst = dLvl = dClkA = dClkB = 0; for (auto &x : dDt) x = 0; interrupts(); d0Ms = millis(); hourStartAB = 0; hourStartMs = millis(); ringSeen = 0;
    memset((void *)h100, 0, sizeof h100); memset((void *)h1s, 0, sizeof h1s); rA = rB = rAB = rABmin = 0;
    saveStats(); logf("STATS reset"); web.send(200, "text/plain", "ok");
  });
  web.on("/pwrtest", [] {                     // v22: hammer the SLEEPY transitions instead of waiting 30 s for each one
    String k = web.arg("k"); web.send(200, "text/plain", "ok");
    uint32_t b0 = cB, ab0 = cAB, sb0 = dStaleB;
    logf("PWRTEST %s: 20 cycles...", k.c_str());
    for (int i = 0; i < 20; i++) {
      if (k == "cpu" || k == "both") setCpuFrequencyMhz(80);
      if (k == "wifi" || k == "both") WiFi.setSleep(true);
      delay(250);
      if (k == "wifi" || k == "both") WiFi.setSleep(false);
      if (k == "cpu" || k == "both") setCpuFrequencyMhz(240);
      delay(250);
    }
    wifiAwake = true;
    logf("PWRTEST %s done: during test B %lu, AB %lu, late B %lu. Watch B alone now.", k.c_str(),
         (unsigned long)(cB - b0), (unsigned long)(cAB - ab0), (unsigned long)(dStaleB - sb0));
  });
  web.on("/diagreset", [] {
    noInterrupts(); d0A = cA; d0B = cB; d0AB = cAB; dAfirst = dBfirst = dLvl = dClkA = dClkB = dStaleA = dStaleB = 0; for (auto &x : dDt) x = 0; interrupts();
    d0Ms = millis(); logf("DIAG reset"); web.send(200, "text/plain", "ok");
  });
  web.on("/diag", [] {
    touchWifi();
    char b[520]; bool sta = WiFi.status() == WL_CONNECTED;
    snprintf(b, sizeof b, "{\"min\":%.2f,\"a\":%lu,\"b\":%lu,\"ab\":%lu,\"af\":%lu,\"bf\":%lu,\"lvl\":%lu,\"ca\":%lu,\"cb\":%lu,\"dt\":[%lu,%lu,%lu,%lu,%lu],"
             "\"rssi\":%d,\"ch\":%d,\"ap\":\"%s\",\"clicks\":%d,\"mhz\":%lu,\"sa\":%lu,\"sb\":%lu,\"ra\":\"%08lx\",\"rb\":\"%08lx\"}",
             (millis() - d0Ms) / 60000.0f, (unsigned long)(cA - d0A), (unsigned long)(cB - d0B), (unsigned long)(cAB - d0AB),
             (unsigned long)dAfirst, (unsigned long)dBfirst, (unsigned long)dLvl, (unsigned long)dClkA, (unsigned long)dClkB,
             (unsigned long)dDt[0], (unsigned long)dDt[1], (unsigned long)dDt[2], (unsigned long)dDt[3], (unsigned long)dDt[4],
             sta ? WiFi.RSSI() : 0, WiFi.channel(), sta ? WiFi.BSSIDstr().c_str() : "-", clicks, (unsigned long)getCpuFrequencyMhz(), (unsigned long)dStaleA, (unsigned long)dStaleB,
             (unsigned long)REG_READ(GPIO_PIN0_REG + 4 * PIN_HIT_A), (unsigned long)REG_READ(GPIO_PIN0_REG + 4 * PIN_HIT_B));
    web.send(200, "application/json", b);
  });
  web.on("/stats", [] {
    touchWifi();
    String j = "{\"lifeA\":" + String(lifeA0 + cA) + ",\"lifeB\":" + String(lifeB0 + cB) + ",\"lifeAB\":" + String(lifeAB0 + cAB) +
               ",\"lifeUp\":" + String(lifeUp0 + millis() / 1000) + ",\"up\":" + String(millis() / 1000) + ",\"hourly\":[";
    uint16_t cur = cAB - hourStartAB;
    for (int k = HOURS - 1; k >= 0; k--) {
      int i = (hourIdx - k + HOURS) % HOURS; j += String(k == 0 ? cur : hourly[i]); if (k) j += ",";
    }
    j += "],\"wmode\":" + String(wifiMode) + ",\"awake\":" + String(awakeMin) + ",\"ringn\":" + String(ringEvery) +
         ",\"ringgap\":" + String(ringGapS) + ",\"biasboot\":" + String(biasBoot ? 1 : 0) +
         ",\"ramp\":" + String(ringAmp) + ",\"rctr\":" + String(ringCenter) + ",\"rwig\":" + String(ringWiggles) +
         ",\"rspd\":" + String(ringStrokeMs) + ",\"rdwl\":" + String(ringDwellMs) + "}";
    web.send(200, "application/json", j);
  });
}

void setup() {
  Serial.begin(115200);
  logMx = xSemaphoreCreateMutex();
  pinMode(PIN_BIAS_EN, OUTPUT); setBias(false);
  ledcAttach(PIN_R, 25000, 8); ledcAttach(PIN_G, 25000, 8); ledcAttach(PIN_B, 25000, 8); led(0, 0, 0);
  pinMode(PIN_PZ1, OUTPUT); pinMode(PIN_PZ2, OUTPUT); digitalWrite(PIN_PZ1, LOW); digitalWrite(PIN_PZ2, LOW);
  ledcAttach(PIN_TH, 20000, 12); setTh(thMv);
  ledcAttach(PIN_SERVO, 50, 14); ledcWrite(PIN_SERVO, 0);
  analogSetPinAttenuation(PIN_BSENSE, ADC_11db);
  pinMode(PIN_HIT_A, INPUT); pinMode(PIN_HIT_B, INPUT);
  attachInterrupt(PIN_HIT_A, isrA, RISING);
  attachInterrupt(PIN_HIT_B, isrB, RISING);
  delay(1500);
  logf("THE BELL firmware v%d booted. Bias OFF. Threshold %.0f mV.", FW_VERSION, thMv);
  prefs.begin("bell", false);
  loadAll(); clicks = prefs.getBool("clicks", true);
  setTh(thMv);
  muonLed(); delay(300); rawLed(baseR, baseG, baseB);
  hourStartMs = millis();
  pinMode(0, INPUT_PULLUP);
  if (biasBoot) { setBias(true); logf("bias ON at power-up (setting)"); }
  logf("settings: threshold %.0f mV, Wi-Fi mode %s, ring every %u, lifetime muons %lu", thMv, wifiMode == 1 ? "ALWAYS ON" : wifiMode == 2 ? "OFF WHEN IDLE" : "SLEEPY", ringEvery, (unsigned long)lifeAB0);
  routesSetup();
  wifiStart();
}

String line;
// v21: watch the HIT pin interrupt config and log a per-minute timeline, to catch the "B only shows up as A.B" flip
uint32_t pinRegBoot[2] = {0, 0};
void hitWatch() {
  static uint32_t t1 = 0, tm = 0, pa = 0, pb = 0, pab = 0, psa = 0, psb = 0;
  uint32_t now = millis();
  if (now - t1 >= 1000) {
    t1 = now;
    const int pins[2] = {PIN_HIT_A, PIN_HIT_B};
    for (int k = 0; k < 2; k++) {
      uint32_t r = REG_READ(GPIO_PIN0_REG + 4 * pins[k]);
      if (!pinRegBoot[k]) pinRegBoot[k] = r;
      else if (r != pinRegBoot[k]) {
        logf("!! HIT_%c (IO%d) interrupt config changed: 0x%08lx -> 0x%08lx, re-arming", 'A' + k, pins[k], (unsigned long)pinRegBoot[k], (unsigned long)r);
        gpio_set_intr_type((gpio_num_t)pins[k], GPIO_INTR_POSEDGE); gpio_intr_enable((gpio_num_t)pins[k]);
        logf("   now 0x%08lx", (unsigned long)REG_READ(GPIO_PIN0_REG + 4 * pins[k]));
      }
    }
  }
  if (now - tm >= 60000) {
    tm = now;
    uint32_t a = cA, b = cB, ab = cAB, sa = dStaleA, sb = dStaleB;
    uint32_t da = a - pa, db = b - pb, dab = ab - pab;
    logf("1 min: A %lu (alone %ld) B %lu (alone %ld) AB %lu | late A %lu B %lu | %lu MHz %s",
         (unsigned long)da, (long)da - (long)dab, (unsigned long)db, (long)db - (long)dab, (unsigned long)dab,
         (unsigned long)(sa - psa), (unsigned long)(sb - psb), (unsigned long)getCpuFrequencyMhz(), wifiAwake ? "awake" : "sleep");
    pa = a; pb = b; pab = ab; psa = sa; psb = sb;
  }
}
void loop() {
  hitWatch();
  if (wifiUp) { web.handleClient(); ArduinoOTA.handle(); }
  static bool bootPrev = true; bool bootNow = digitalRead(0);
  if (!bootNow && bootPrev) { logf("BOOT pressed: Wi-Fi on"); rawLed(0, 0, 1); delay(150); rawLed(baseR, baseG, baseB); wifiStart(); }
  bootPrev = bootNow;
  if (wifiUp && wifiMode == 2 && !busy && (int32_t)(millis() - wifiUntil) > 0) wifiStop();
  if (wifiUp && wifiMode == 0 && wifiAwake && !busy && WiFi.getMode() == WIFI_STA && millis() - lastReqMs > 30000) wifiPower(false);
  if (wifiUp && wifiMode == 1) wifiPower(true);
  hourTick();
  ringEvents();
  static uint32_t tWifi = 0;
  if (wifiUp && WiFi.getMode() == WIFI_STA && WiFi.status() != WL_CONNECTED && millis() - tWifi > 10000) { tWifi = millis(); WiFi.reconnect(); }
  ledEvents();
  sampleRates();
  sampleLevels();
  clickEvents();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line == "b") { setBias(!bias); logf("BIAS %s", bias ? "ON (~29 V)" : "OFF"); }
      else if (line.startsWith("t ")) { setTh(line.substring(2).toFloat()); logf("THRESHOLD %.0f mV", thMv); }
      else if (line == "sweep") startJob(sweepTask, "sweep");
      else if (line == "selftest") startJob(selftestTask, "self-test");
      else if (line == "c") { clicks = !clicks; logf("CLICKS %s", clicks ? "on" : "off"); }
      else if (line == "k") { ticks = !ticks; logf("RED TICKS %s", ticks ? "on" : "off"); }
      else if (line == "r") led(1, 0, 0); else if (line == "g") led(0, 1, 0); else if (line == "u") led(0, 0, 1);
      else if (line == "w") led(1, 1, 1); else if (line == "o") led(0, 0, 0);
      else if (line == "s") flick();
      else if (line == "p") beep();
      else if (line == "v") logf("VBAT %.2f V", vbat());
      else if (line == "forget") { prefs.remove("ssid"); prefs.remove("pass"); logf("Wi-Fi forgotten, rebooting"); safeRestart(); }
      line = "";
    } else line += c;
  }
}
