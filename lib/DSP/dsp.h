// SynapSense signal processing (Deliverable 5)
//
// Input : ImuWindow from imuCopyLatestWindow() - 256 six-axis samples at 52 Hz (~4.9 s)
// Output: one WindowResult every ~2 s (every HOP new samples)
//
// Per window:
//   gyro bias removal -> |a|, |w| and each axis -> 2-8 Hz band-pass -> quality check -> features
//   - RMS and peak-to-peak use the band-passed MAGNITUDE (orientation-independent energy)
//   - dominant frequency, periodicity and band ratio use the DOMINANT AXIS (axis with the most
//     band-passed energy). Magnitude can't be used for these: |sin| repeats twice per cycle,
//     so a 3.5 Hz convulsion would read as 7 Hz and 1.8 Hz walking as 3.6 Hz.
//
// No Arduino/mbed calls in here, so the same code is tested on a laptop (test_host/).
#pragma once
#include <stdint.h>
#include "imu_fifo.h"   // ImuSample, ImuWindow, IMU_WINDOW_SIZE (plain structs only)

namespace dsp {

constexpr float FS     = 52.0f;            // IMU FIFO output data rate (imu_fifo.cpp IMU_ODR_HZ)
constexpr int   WIN    = IMU_WINDOW_SIZE;  // 256 samples = 4.9 s
constexpr int   HOP    = 104;              // ~2 s of new samples between results
constexpr int   SETTLE = 26;               // first 0.5 s of filter output skipped (start-up transient)
constexpr int   NFFT   = 256;

// Gyro calibration: a window counts as still if gyro jitter < 2 dps (variance < 4).
// After CALIB_MAX_ATTEMPTS (~10 s) without a still window, use the stillest one seen.
// (A small bias error barely matters: the band-pass filter removes constant offsets.)
constexpr float CALIB_MAX_VAR      = 4.0f;
constexpr int   CALIB_MAX_ATTEMPTS = 5;

// Feature limits
constexpr float BAND_LO = 2.0f, BAND_HI = 8.0f;   // "seizure band"
constexpr float TOT_LO  = 0.5f, TOT_HI  = 20.0f;  // total-power range
constexpr int   LAG_MIN = 6, LAG_MAX = 26;        // autocorr lags = 8.7 Hz .. 2 Hz at 52 Hz

// Must match the ranges set in imu_fifo.cpp (accelRange / gyroRange)
constexpr float ACC_RANGE_G   = 4.0f;
constexpr float GYR_RANGE_DPS = 500.0f;
constexpr float ACC_CLIP_G    = 0.98f * ACC_RANGE_G;
constexpr float GYR_CLIP_DPS  = 0.98f * GYR_RANGE_DPS;

// Quality flags (bitmask). 0 = good window.
enum : uint8_t {
    Q_OK      = 0,
    Q_CLIP    = 1 << 1,  // samples hit the sensor range limit
    Q_RESTART = 1 << 2,  // ring was cleared (FIFO error recovery) since the last result
    Q_FLAT    = 1 << 3,  // no motion at all (still, or off the wrist)
    Q_RANGE   = 1 << 4,  // at rest but |a| is far from 1 g -> sensor problem
};

struct Biquad {
    float b0, b1, b2, a1, a2;
    float z1 = 0.0f, z2 = 0.0f;
    float step(float x) {   // direct form II transposed
        float y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
    void reset() { z1 = z2 = 0.0f; }
};

// 2nd-order Butterworth band-pass 2-8 Hz at fs = 52 Hz.
// scipy.signal.butter(2, [2, 8], btype='band', fs=52, output='sos')
struct BandPass {
    Biquad s[2] = {
        {0.0856047055f, 0.1712094110f, 0.0856047055f, -0.9515246233f, 0.4683455299f},
        {1.0000000000f, -2.0000000000f, 1.0000000000f, -1.7058710644f, 0.7720036072f},
    };
    float step(float x) { return s[1].step(s[0].step(x)); }
    void reset() { s[0].reset(); s[1].reset(); }
};

struct Features {
    float   rms;          // energy of the band-passed magnitude
    float   dom_freq;     // Hz, strongest frequency in 0.5-20 Hz (dominant axis)
    float   periodicity;  // 0..1, peak normalized autocorrelation at 2-8 Hz lags (dominant axis)
    float   band_ratio;   // 0..1, share of power inside 2-8 Hz (dominant axis)
    float   p2p;          // peak-to-peak of the band-passed magnitude
    uint8_t axis;         // dominant axis (0=x, 1=y, 2=z)
};

struct WindowResult {
    uint32_t last_sequence;  // sequence number of the newest sample
    Features acc;            // accelerometer (g)
    Features gyr;            // gyroscope (deg/s)
    uint8_t  quality;        // Q_* bitmask
};

// Helpers (public so the laptop test can use them)
float rms(const float* x, int n);
float peak_to_peak(const float* x, int n);
float periodicity(const float* x, int n);
void  band_pass(const float* in, float* out, int n);   // mean removed first, fresh filter state
void  spectrum_features(const float* raw, int n, float* dom_freq, float* band_ratio);

class SignalProcessor {
public:
    // Feed the latest window (call as often as you like).
    // First calibrates the gyro bias from a still window, then returns true
    // every HOP new samples with a filled-in `out`.
    bool update(const ImuWindow& w, WindowResult& out);

    bool  calibrated() const { return calibrated_; }
    int   calib_attempts() const { return calib_attempts_; }
    float last_calib_jitter_dps() const { return last_jitter_; }   // gyro std of the last attempt
    bool  calib_was_fallback() const { return calib_fallback_; }
    void  gyro_bias(float& bx, float& by, float& bz) const { bx = gbx_; by = gby_; bz = gbz_; }

private:
    bool try_calibrate(const ImuWindow& w);
    void process(const ImuWindow& w, WindowResult& out, bool restarted);

    bool     calibrated_ = false;
    bool     calib_fallback_ = false;
    int      calib_attempts_ = 0;
    float    last_jitter_ = 0.0f;
    float    best_var_ = 1e30f;
    float    best_bx_ = 0, best_by_ = 0, best_bz_ = 0;
    bool     have_last_  = false;
    uint32_t last_seq_   = 0;
    uint32_t last_gen_   = 0;
    float    gbx_ = 0, gby_ = 0, gbz_ = 0;
};

}  // namespace dsp
