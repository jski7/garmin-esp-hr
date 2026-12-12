/**
 * ESP32-C3 — Garmin BLE HR broadcast → WS2812B
 *
 * On the watch: Settings → Sensors & Accessories → Broadcast Heart Rate (or
 * during an activity: controls → Broadcast HR). The watch advertises the
 * standard Heart Rate Service (0x180D); this firmware scans, auto-connects,
 * and drives a 120-pixel WS2812B strip on GPIO 4 (60 face + 60 mirrored back).
 *
 * Uses Adafruit NeoPixel (not FastLED) — FastLED's RMT5 path often WDT-loops
 * on ESP32-C3 during addLeds / first show.
 */

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <NimBLEDevice.h>
#include <cmath>

#include "config.h"

// ── BLE UUIDs (Bluetooth SIG) ───────────────────────────────────────────────
static NimBLEUUID uuidHrService("180D");
static NimBLEUUID uuidHrMeasurement("2A37");

// ── Shared state (BLE notify ↔ animation loop) ──────────────────────────────
static volatile uint16_t gHeartRate = 0;
static volatile bool     gHrFresh   = false;
static volatile bool     gConnected = false;
static volatile bool     gDoConnect = false;

static NimBLEAddress gPeerAddress;
static bool          gHavePeer = false;
static NimBLEClient* gClient   = nullptr;

static Adafruit_NeoPixel strip(kNumLeds, kLedPin, NEO_GRB + NEO_KHZ800);

// ── HR color gradient (stop every 10 bpm) ───────────────────────────────────
struct ColorStop {
  uint16_t bpm;
  uint8_t  r, g, b;
};

// Rest bands: high-contrast calm hues every 5 bpm (meditation).
// Then warm → hot through training zones (10 bpm).
static const ColorStop kColorStops[] = {
  {40,  110,  20, 200},  // violet
  {45,   70,  40, 240},  // blue-violet
  {50,   25,  70, 255},  // royal blue
  {55,    0, 120, 255},  // azure
  {60,    0, 175, 240},  // sky
  {65,    0, 210, 200},  // cyan
  {70,    0, 220, 150},  // aqua
  {75,   10, 230, 110},  // teal-green
  {80,   30, 230,  70},  // emerald
  {85,   80, 230,  45},  // spring green
  {90,  140, 225,  35},  // lime
  {95,  175, 215,  30},  // yellow-green
  {100, 210, 200,  28},  // warm chartreuse — leaving deep rest
  {110, 230, 190,  25},
  {120, 255, 170,  20},  // easy — gold
  {130, 255, 140,  20},
  {140, 255, 110,  20},  // aerobic — amber
  {150, 255,  80,  25},
  {160, 255,  50,  30},  // threshold — orange-red
  {170, 255,  30,  45},
  {180, 255,  18,  70},  // max — red
  {190, 255,  12, 110},
  {200, 255,   8, 150},  // anaerobic — magenta
};

static constexpr size_t kNumColorStops = sizeof(kColorStops) / sizeof(kColorStops[0]);

static uint32_t rgbToColor(float r, float g, float b) {
  return strip.Color(static_cast<uint8_t>(constrain(r, 0.0f, 255.0f)),
                     static_cast<uint8_t>(constrain(g, 0.0f, 255.0f)),
                     static_cast<uint8_t>(constrain(b, 0.0f, 255.0f)));
}

// Continuous color from BPM — lerps between neighboring 10-bpm stops.
static void colorFromBpm(float bpm, float& r, float& g, float& b) {
  if (bpm <= 0.0f) {
    r = 20; g = 40; b = 80;  // idle / disconnected
    return;
  }
  if (bpm <= kColorStops[0].bpm) {
    r = kColorStops[0].r; g = kColorStops[0].g; b = kColorStops[0].b;
    return;
  }
  if (bpm >= kColorStops[kNumColorStops - 1].bpm) {
    const ColorStop& s = kColorStops[kNumColorStops - 1];
    r = s.r; g = s.g; b = s.b;
    return;
  }
  for (size_t i = 0; i + 1 < kNumColorStops; i++) {
    const ColorStop& a = kColorStops[i];
    const ColorStop& c = kColorStops[i + 1];
    if (bpm >= a.bpm && bpm <= c.bpm) {
      const float t = (bpm - a.bpm) / static_cast<float>(c.bpm - a.bpm);
      // smoothstep for softer mid-band blends
      const float u = t * t * (3.0f - 2.0f * t);
      r = a.r + (c.r - a.r) * u;
      g = a.g + (c.g - a.g) * u;
      b = a.b + (c.b - a.b) * u;
      return;
    }
  }
}

static uint32_t scaleColor(uint32_t c, float bright) {
  bright = constrain(bright, 0.0f, 1.0f);
  const uint8_t r = static_cast<uint8_t>(((c >> 16) & 0xFF) * bright);
  const uint8_t g = static_cast<uint8_t>(((c >> 8) & 0xFF) * bright);
  const uint8_t b = static_cast<uint8_t>((c & 0xFF) * bright);
  return strip.Color(r, g, b);
}

static uint32_t blendColor(uint32_t a, uint32_t b, float t) {
  t = constrain(t, 0.0f, 1.0f);
  const uint8_t ar = (a >> 16) & 0xFF, ag = (a >> 8) & 0xFF, ab = a & 0xFF;
  const uint8_t br = (b >> 16) & 0xFF, bg = (b >> 8) & 0xFF, bb = b & 0xFF;
  return strip.Color(static_cast<uint8_t>(ar + (br - ar) * t),
                     static_cast<uint8_t>(ag + (bg - ag) * t),
                     static_cast<uint8_t>(ab + (bb - ab) * t));
}

// ── Parse Heart Rate Measurement (Bluetooth SIG format) ─────────────────────
static uint16_t parseHeartRate(const uint8_t* data, size_t len) {
  if (len < 2) return 0;
  const uint8_t flags = data[0];
  if (flags & 0x01) {
    if (len < 3) return 0;
    return static_cast<uint16_t>(data[1] | (data[2] << 8));
  }
  return data[1];
}

static void onHrNotify(NimBLERemoteCharacteristic* /*chr*/, uint8_t* data, size_t len,
                       bool /*isNotify*/) {
  const uint16_t bpm = parseHeartRate(data, len);
  gHeartRate = bpm;
  gHrFresh   = true;
  Serial.printf("[HR] %u bpm\n", bpm);
}

// ── Client callbacks ────────────────────────────────────────────────────────
class ClientCallbacks : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient* /*c*/) override {
    Serial.println("[BLE] Connected");
    gConnected = true;
  }

  void onDisconnect(NimBLEClient* /*c*/, int reason) override {
    Serial.printf("[BLE] Disconnected (%d) — rescanning\n", reason);
    gConnected = false;
    gHeartRate = 0;
    gHrFresh   = false;
    gHavePeer  = false;
    NimBLEDevice::getScan()->start(0, false, true);
  }
} clientCallbacks;

// ── Scan callbacks ──────────────────────────────────────────────────────────
class ScanCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
    if (gDoConnect || gConnected || gHavePeer) {
      return;
    }
    if (!advertisedDevice->isAdvertisingService(uuidHrService)) {
      return;
    }

    // Copy address NOW — with maxResults(0) the advertisedDevice pointer is
    // only valid inside this callback (caused intermittent NULL connect).
    gPeerAddress = advertisedDevice->getAddress();
    gHavePeer    = true;

    Serial.printf("[SCAN] HR device: %s  %s  RSSI %d\n",
                  advertisedDevice->getName().c_str(),
                  gPeerAddress.toString().c_str(),
                  advertisedDevice->getRSSI());

    NimBLEDevice::getScan()->stop();
    gDoConnect = true;
  }

  void onScanEnd(const NimBLEScanResults& /*results*/, int reason) override {
    if (!gConnected && !gDoConnect) {
      Serial.printf("[SCAN] Ended (%d) — restart\n", reason);
      NimBLEDevice::getScan()->start(0, false, true);
    }
  }
} scanCallbacks;

// ── Connect + subscribe ─────────────────────────────────────────────────────
static bool connectAndSubscribe() {
  if (!gHavePeer) return false;

  NimBLEClient* client = NimBLEDevice::getClientByPeerAddress(gPeerAddress);
  if (!client) {
    client = NimBLEDevice::getDisconnectedClient();
  }
  if (!client) {
    if (NimBLEDevice::getCreatedClientCount() >= MYNEWT_VAL(BLE_MAX_CONNECTIONS)) {
      Serial.println("[BLE] Max clients reached");
      return false;
    }
    client = NimBLEDevice::createClient();
    client->setClientCallbacks(&clientCallbacks, false);
    client->setConnectionParams(24, 40, 0, 400);
    client->setConnectTimeout(8 * 1000);
  }

  if (!client->isConnected()) {
    Serial.printf("[BLE] Connecting to %s…\n", gPeerAddress.toString().c_str());
    if (!client->connect(gPeerAddress)) {
      Serial.println("[BLE] Connect failed");
      gHavePeer = false;
      NimBLEDevice::deleteClient(client);
      return false;
    }
  }

  gClient = client;
  Serial.printf("[BLE] Link up: %s RSSI %d\n",
                client->getPeerAddress().toString().c_str(), client->getRssi());

  NimBLERemoteService* svc = client->getService(uuidHrService);
  if (!svc) {
    Serial.println("[BLE] Heart Rate service missing");
    client->disconnect();
    gHavePeer = false;
    return false;
  }

  NimBLERemoteCharacteristic* chr = svc->getCharacteristic(uuidHrMeasurement);
  if (!chr || !chr->canNotify()) {
    Serial.println("[BLE] HR Measurement notify unavailable");
    client->disconnect();
    gHavePeer = false;
    return false;
  }

  if (!chr->subscribe(true, onHrNotify)) {
    Serial.println("[BLE] Subscribe failed");
    client->disconnect();
    gHavePeer = false;
    return false;
  }

  Serial.println("[BLE] Subscribed to HR notifications");
  return true;
}

// ── LED animation ───────────────────────────────────────────────────────────
// Exact BPM → color target + pulse target; smoothed BPM / RGB for animation.
static float    gPulseBpm   = 0.0f;
static float    gPulsePhase = 0.0f;  // 0…1 within one beat
static float    gColorR = 20, gColorG = 40, gColorB = 80;
static bool     gColorInit  = false;
static float    gTrendLagBpm = 0.0f;   // slower lag for rise/fall detection
static float    gBarCenter   = (kFaceLeds - 1) * 0.5f;
static float    gBarR = 20, gBarG = 40, gBarB = 80;
static bool     gBarInit     = false;
static uint32_t gAnimLastMs  = 0;

static void renderLeds() {
  const uint32_t nowMs = millis();
  float dt = (gAnimLastMs == 0) ? 0.02f : (nowMs - gAnimLastMs) * 0.001f;
  gAnimLastMs = nowMs;
  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.1f) dt = 0.1f;

  const uint16_t bpmExact  = gHeartRate;
  const bool     connected = gConnected;

  // Stay dark until Garmin is connected (and we have HR)
  if (!connected || bpmExact == 0) {
    gPulseBpm    = 0.0f;
    gTrendLagBpm = 0.0f;
    gPulsePhase  = 0.0f;
    gColorInit   = false;
    gBarInit     = false;
    strip.clear();
    strip.show();
    return;
  }

  const float t = nowMs * 0.001f;

  // Target color from exact BPM; ease RGB toward it
  float tr, tg, tb;
  colorFromBpm(static_cast<float>(bpmExact), tr, tg, tb);
  if (!gColorInit) {
    gColorR = tr; gColorG = tg; gColorB = tb;
    gColorInit = true;
  } else {
    const float ca = 1.0f - expf(-dt / kColorEaseSec);
    gColorR += (tr - gColorR) * ca;
    gColorG += (tg - gColorG) * ca;
    gColorB += (tb - gColorB) * ca;
  }
  const uint32_t base = rgbToColor(gColorR, gColorG, gColorB);

  float pulse = 0.55f;
  float trend = 0.0f;  // -1 falling … 0 stable … +1 rising

  if (bpmExact >= 30 && bpmExact <= 240) {
    const float target = static_cast<float>(bpmExact);
    if (gPulseBpm < 30.0f) {
      gPulseBpm    = target;
      gTrendLagBpm = target;
      gPulsePhase  = 0.0f;
    } else {
      const float a = 1.0f - expf(-dt / kPulseBpmSmoothSec);
      gPulseBpm += (target - gPulseBpm) * a;
      const float la = 1.0f - expf(-dt / kTrendLagSec);
      gTrendLagBpm += (target - gTrendLagBpm) * la;
    }

    float dBpm = target - gTrendLagBpm;
    if (fabsf(dBpm) < kTrendDeadzoneBpm) {
      dBpm = 0.0f;
    }
    trend = constrain(dBpm / kTrendFullBpm, -1.0f, 1.0f);

    const float period = 60.0f / gPulseBpm;
    gPulsePhase += dt / period;
    if (gPulsePhase >= 1.0f) {
      gPulsePhase -= floorf(gPulsePhase);
    }

    float u = (gPulseBpm - kPulseDecayBpmLo) / (kPulseDecayBpmHi - kPulseDecayBpmLo);
    u = constrain(u, 0.0f, 1.0f);
    const float decayK = kPulseDecayKSlow + u * (kPulseDecayKFast - kPulseDecayKSlow);

    pulse = expf(-gPulsePhase * decayK);
    pulse = kPulseDepth * pulse + (1.0f - kPulseDepth);
    pulse *= kPulseLevel;
  }

  // Trend bar: center when stable, toward end when rising, toward start when falling
  const float halfW   = (kTrendBarWidth - 1) * 0.5f;
  const float mid     = (kFaceLeds - 1) * 0.5f;
  const float travel  = mid - halfW;
  const float targetBar = mid + trend * travel;
  if (!gBarInit) {
    gBarCenter = targetBar;
    gBarInit   = true;
  } else {
    const float pa = 1.0f - expf(-dt / kTrendPosEaseSec);
    gBarCenter += (targetBar - gBarCenter) * pa;
  }

  float barTr, barTg, barTb;
  const float lookBpm = static_cast<float>(bpmExact) + trend * kTrendColorShiftBpm;
  colorFromBpm(lookBpm, barTr, barTg, barTb);
  {
    const float ba = 1.0f - expf(-dt / kTrendColorEaseSec);
    gBarR += (barTr - gBarR) * ba;
    gBarG += (barTg - gBarG) * ba;
    gBarB += (barTb - gBarB) * ba;
  }
  const uint32_t barColor = rgbToColor(gBarR, gBarG, gBarB);

  const float waveTravel = t * kSineTravelHz * TWO_PI;

  // Render front face (0 … kFaceLeds-1)
  for (uint16_t i = 0; i < kFaceLeds; i++) {
    const float pos  = static_cast<float>(i) / static_cast<float>(kFaceLeds);
    const float wave = 0.5f + 0.5f * sinf(pos * kSineSpatialFreq * TWO_PI + waveTravel);
    float bright     = pulse * ((1.0f - kSineDepth) + kSineDepth * wave);
    uint32_t pix     = scaleColor(base, bright);

    const float d = static_cast<float>(i) - gBarCenter;
    if (fabsf(d) <= halfW + 0.01f) {
      const float lobe = 0.5f + 0.5f * cosf((d / halfW) * (PI * 0.5f));
      const uint32_t barPix = scaleColor(barColor, kTrendBarBright * lobe);
      pix = blendColor(pix, barPix, lobe * kTrendBarMix);
    }

    strip.setPixelColor(i, pix);
  }

  const uint32_t tip = scaleColor(base, constrain(pulse + 0.15f, 0.0f, 1.0f));
  strip.setPixelColor(0, tip);
  strip.setPixelColor(kFaceLeds - 1, tip);

  // Mirror onto back half: 60←59, 61←58, … 119←0
  for (uint16_t i = 0; i < kFaceLeds; i++) {
    strip.setPixelColor(kFaceLeds + i, strip.getPixelColor(kFaceLeds - 1 - i));
  }

  strip.show();
}

// ── Arduino entry ───────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);  // never block waiting for a USB host
#endif

  // Start hardware immediately — do not wait for Serial (monitor optional)
  strip.begin();
  strip.setBrightness(kLedBrightnessMax);
  strip.clear();
  strip.show();

  NimBLEDevice::init("C3-HR");
  NimBLEDevice::setPower(3);  // dBm

  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCallbacks, false);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(50);
  scan->setMaxResults(0);
  scan->start(0, false, true);

  Serial.println();
  Serial.println("=== C3_HR — Garmin BLE HR → WS2812B ===");
  Serial.println("[LED] ok");
  Serial.println("[BLE] scanning for Heart Rate broadcasters…");
  Serial.println("      Enable Broadcast HR on the Garmin watch.");
}

void loop() {
  static uint32_t lastStatusMs = 0;
  if (millis() - lastStatusMs > 5000) {
    lastStatusMs = millis();
    Serial.printf("[STAT] connected=%d hr=%u\n", gConnected ? 1 : 0, (unsigned)gHeartRate);
  }

  if (gDoConnect) {
    gDoConnect = false;
    if (!connectAndSubscribe()) {
      Serial.println("[BLE] Will rescan shortly");
      delay(500);
      NimBLEDevice::getScan()->start(0, false, true);
    }
  }

  renderLeds();
  delay(20);  // ~50 fps — leaves time for BLE / WDT
}
