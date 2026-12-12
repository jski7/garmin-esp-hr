#pragma once

// WS2812B strip — first half is the face; second half mirrors it (back-to-back)
static constexpr uint8_t  kLedPin    = 4;
static constexpr uint16_t kFaceLeds  = 60;                 // animated / front side
static constexpr uint16_t kNumLeds   = kFaceLeds * 2;      // 120 physical
static constexpr uint8_t  kLedBrightnessMax = 180;  // 0–255 global cap

// Color gradient: one stop every 10 bpm (see colorFromBpm in main.cpp).
// Displayed RGB eases toward the target so zone changes fade, not snap.
static constexpr float kColorEaseSec = 1.2f;

// Animation feel
static constexpr float kSineSpatialFreq = 1.6f;   // waves across the strip
static constexpr float kSineTravelHz    = 0.35f;  // how fast the wave drifts
static constexpr float kPulseDepth     = 0.65f;  // deeper dim between beats
static constexpr float kPulseLevel     = 0.52f;  // overall pulse brightness (bar stays bright)
static constexpr float kSineDepth      = 0.35f;  // spatial sine amplitude on top of pulse
// Pulse timing eases toward new BPM (zones / serial still use exact HR)
static constexpr float kPulseBpmSmoothSec = 1.8f;
// Envelope exp(-phase * k): smaller k = slower fade within the beat
static constexpr float kPulseDecayKSlow = 2.0f;   // ~50 bpm — linger
static constexpr float kPulseDecayKFast = 5.5f;   // ~180 bpm — snappy
static constexpr float kPulseDecayBpmLo = 50.0f;
static constexpr float kPulseDecayBpmHi = 180.0f;

// Trend bar — 5-pixel sine bump; position tracks rising/falling HR
static constexpr uint8_t kTrendBarWidth     = 5;
static constexpr float   kTrendLagSec      = 2.8f;   // lag used to sense rise/fall
static constexpr float   kTrendFullBpm     = 4.0f;   // Δbpm for full travel to end
static constexpr float   kTrendDeadzoneBpm = 0.7f;   // treat as stable inside this
static constexpr float   kTrendPosEaseSec  = 1.6f;   // bar position smoothing
static constexpr float   kTrendColorEaseSec = 1.0f;
static constexpr float   kTrendColorShiftBpm = 12.0f; // higher/lower zone look-ahead
static constexpr float   kTrendBarBright    = 1.0f;   // constant (does not pulse)
static constexpr float   kTrendBarMix       = 0.92f;  // how strongly bar replaces base
