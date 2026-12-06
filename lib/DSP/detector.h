// SynapSense seizure detector (Deliverable 5, classification stage)
//
// Targets the CLONIC phase of a generalized tonic-clonic seizure as seen from the wrist:
// strong, rhythmic, 2-7 Hz shaking with large rotation, sustained for many seconds.
//
// Stage 1 - per window (every ~2 s): is this window a "candidate"?
//   all of: enough linear energy, enough rotation, dominant frequency 2-7.5 Hz on BOTH the
//           accelerometer and the gyroscope (the jerks and the wrist rotation share one rhythm;
//           running fails this: foot strikes put ~2.8 Hz into accel, but the arm rotates at ~1.4 Hz),
//           rhythmic (periodicity), energy concentrated in 2-8 Hz, usable data
// Stage 2 - over time: leaky counter
//   candidate -> score + 1, otherwise score - 1 (never below 0)
//   score >= onset_score -> SEIZURE (alert). Windows are 4.9 s long and overlap every 2 s.
//   onset_score 3 -> alert ~5 s after steady shaking starts (simulation: 5.1 s).
//   Trade-off: a steady 2 s shake can now alert; a 1 s jolt does not. Use 7 for ~13 s
//   (fewer alerts on brief shaking).
//   while in SEIZURE, thresholds are relaxed (hysteresis) so the alert doesn't flicker
//   score back to 0 -> event over -> COOLDOWN (no new alert for ~60 s)
//
// Everything is in "windows" (one per ~2 s) so it runs the same on a laptop.
#pragma once
#include <stdint.h>
#include "dsp.h"

namespace dsp {

// ---------------- tunable thresholds ----------------
// Starting values from simulated signals. Re-tune with recordings from tools/features.py.
struct DetectorConfig {
    float min_acc_rms     = 0.25f;  // g, band-passed |a|. sim: convulsion 0.50, walk 0.11, brush 0.06
    float min_gyr_rms     = 50.0f;  // dps, band-passed |w|. sim: convulsion 93, walk 17, brush 12
    float min_freq_hz     = 2.0f;   // walking arm swing is ~1-2 Hz
    float max_freq_hz     = 7.5f;
    float min_periodicity = 0.60f;  // rhythmic; random movement / impacts are low
    float min_band_ratio  = 0.60f;  // most power inside 2-8 Hz
    float hysteresis      = 0.70f;  // in SEIZURE, energy thresholds are multiplied by this
    uint8_t onset_score   = 3;      // alert ~5 s after shaking starts (see note above)
    uint8_t max_score     = 5;      // cap, so the event clears ~10 s after shaking stops
    uint16_t cooldown_windows = 30; // ~60 s without a new alert after an event ends
};

enum class DetState : uint8_t { IDLE = 0, SUSPECT = 1, SEIZURE = 2, COOLDOWN = 3 };

// Why a window was NOT a candidate (bitmask, 0 = candidate). Handy for tuning.
enum : uint8_t {
    R_QUALITY = 1 << 0,  // flat / sensor fault / restarted window
    R_ENERGY  = 1 << 1,  // acc RMS too low
    R_ROTATE  = 1 << 2,  // gyro RMS too low
    R_FREQ    = 1 << 3,  // accel or gyro dominant frequency outside range
    R_RHYTHM  = 1 << 4,  // periodicity too low
    R_BAND    = 1 << 5,  // power not concentrated in 2-8 Hz
};

struct Detection {
    DetState state;
    bool     candidate;  // this window looked like convulsive shaking
    uint8_t  reasons;    // R_* bits explaining a non-candidate
    uint8_t  score;      // leaky counter value
    bool     onset;      // true on the single window where the alert starts
    bool     ended;      // true on the single window where the event ends
    uint32_t event_windows;  // length of the current/last event, in windows
};

class SeizureDetector {
public:
    explicit SeizureDetector(const DetectorConfig& c = DetectorConfig()) : cfg_(c) {}
    Detection update(const WindowResult& r);
    DetState  state() const { return state_; }
    const DetectorConfig& config() const { return cfg_; }

private:
    uint8_t check(const WindowResult& r, float energy_scale) const;

    DetectorConfig cfg_;
    DetState state_   = DetState::IDLE;
    uint8_t  score_   = 0;
    uint16_t cooldown_ = 0;
    uint32_t event_windows_ = 0;
};

const char* state_name(DetState s);

}  // namespace dsp
