#include "dsp.h"
#include <math.h>

namespace dsp {

static constexpr float PI_F = 3.14159265358979f;

// ---------------- helpers ----------------

float rms(const float* x, int n) {
    float s = 0.0f;
    for (int i = 0; i < n; i++) s += x[i] * x[i];
    return sqrtf(s / n);
}

float peak_to_peak(const float* x, int n) {
    float lo = x[0], hi = x[0];
    for (int i = 1; i < n; i++) {
        if (x[i] < lo) lo = x[i];
        if (x[i] > hi) hi = x[i];
    }
    return hi - lo;
}

// Peak normalized autocorrelation over lags matching 2-8 Hz. 1 = perfectly rhythmic.
float periodicity(const float* x, int n) {
    float mean = 0.0f;
    for (int i = 0; i < n; i++) mean += x[i];
    mean /= n;
    float r0 = 0.0f;
    for (int i = 0; i < n; i++) r0 += (x[i] - mean) * (x[i] - mean);
    if (r0 < 1e-9f) return 0.0f;

    float best = 0.0f;
    for (int k = LAG_MIN; k <= LAG_MAX; k++) {
        float r = 0.0f;
        for (int i = 0; i + k < n; i++) r += (x[i] - mean) * (x[i + k] - mean);
        r = (r / r0) * ((float)n / (float)(n - k));   // compensate for fewer overlapping terms
        if (r > best) best = r;
    }
    return best > 1.0f ? 1.0f : best;
}

// The window is processed on its own each time (overlapping windows), so the
// filter starts fresh. Removing the mean first avoids a big start-up step from
// gravity; the remaining transient is skipped via SETTLE.
void band_pass(const float* in, float* out, int n) {
    float mean = 0.0f;
    for (int i = 0; i < n; i++) mean += in[i];
    mean /= n;
    BandPass bp;
    for (int i = 0; i < n; i++) out[i] = bp.step(in[i] - mean);
}

// In-place iterative radix-2 FFT (n = power of 2)
static void fft(float* re, float* im, int n) {
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        float ang = -2.0f * PI_F / len;
        float wr = cosf(ang), wi = sinf(ang);
        for (int i = 0; i < n; i += len) {
            float cr = 1.0f, ci = 0.0f;
            for (int k = 0; k < len / 2; k++) {
                int a = i + k, b = i + k + len / 2;
                float tr = re[b] * cr - im[b] * ci;
                float ti = re[b] * ci + im[b] * cr;
                re[b] = re[a] - tr; im[b] = im[a] - ti;
                re[a] += tr;        im[a] += ti;
                float ncr = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = ncr;
            }
        }
    }
}

// Dominant frequency and 2-8 Hz power share (mean removed, Hann window).
void spectrum_features(const float* raw, int n, float* dom_freq, float* band_ratio) {
    static float re[NFFT], im[NFFT];
    float mean = 0.0f;
    for (int i = 0; i < n; i++) mean += raw[i];
    mean /= n;
    for (int i = 0; i < NFFT; i++) {
        if (i < n) {
            float w = 0.5f - 0.5f * cosf(2.0f * PI_F * i / (n - 1));
            re[i] = (raw[i] - mean) * w;
        } else {
            re[i] = 0.0f;
        }
        im[i] = 0.0f;
    }
    fft(re, im, NFFT);

    const float df = FS / NFFT;   // ~0.2 Hz per bin
    float best_p = -1.0f, best_f = 0.0f, band = 0.0f, total = 0.0f;
    for (int k = 1; k < NFFT / 2; k++) {
        float f = k * df;
        if (f < TOT_LO || f > TOT_HI) continue;
        float p = re[k] * re[k] + im[k] * im[k];
        total += p;
        if (f >= BAND_LO && f <= BAND_HI) band += p;
        if (p > best_p) { best_p = p; best_f = f; }
    }
    *dom_freq   = (total > 1e-12f) ? best_f : 0.0f;
    *band_ratio = (total > 1e-12f) ? band / total : 0.0f;
}

// mag_f / axis_f: band-passed, already past the settling samples (length nf)
// axis_raw: full raw window (length nr)
static Features features_for(const float* mag_f, const float* const axis_raw[3],
                             const float* const axis_f[3], int nf, int nr) {
    Features f;
    f.rms = rms(mag_f, nf);
    f.p2p = peak_to_peak(mag_f, nf);

    int best = 0;
    float best_e = -1.0f;
    for (int k = 0; k < 3; k++) {
        float e = rms(axis_f[k], nf);
        if (e > best_e) { best_e = e; best = k; }
    }
    f.axis        = (uint8_t)best;
    f.periodicity = periodicity(axis_f[best], nf);
    spectrum_features(axis_raw[best], nr, &f.dom_freq, &f.band_ratio);
    return f;
}

// ---------------- processor ----------------

bool SignalProcessor::try_calibrate(const ImuWindow& w) {
    float sx = 0, sy = 0, sz = 0, sq = 0;
    for (int i = 0; i < WIN; i++) {
        const ImuSample& s = w.samples[i];
        sx += s.gx; sy += s.gy; sz += s.gz;
        sq += s.gx * s.gx + s.gy * s.gy + s.gz * s.gz;
    }
    float mx = sx / WIN, my = sy / WIN, mz = sz / WIN;
    float var = sq / WIN - (mx * mx + my * my + mz * mz);
    if (var < 0) var = 0;

    calib_attempts_++;
    last_jitter_ = sqrtf(var);
    if (var < best_var_) { best_var_ = var; best_bx_ = mx; best_by_ = my; best_bz_ = mz; }

    if (var <= CALIB_MAX_VAR) {               // still enough
        gbx_ = mx; gby_ = my; gbz_ = mz;
        return true;
    }
    if (calib_attempts_ >= CALIB_MAX_ATTEMPTS) {   // give up waiting: use the stillest window
        gbx_ = best_bx_; gby_ = best_by_; gbz_ = best_bz_;
        calib_fallback_ = true;
        return true;
    }
    return false;
}

bool SignalProcessor::update(const ImuWindow& w, WindowResult& out) {
    bool restarted = have_last_ && w.generation != last_gen_;
    bool enough_new = !have_last_ || restarted || (w.lastSequence - last_seq_) >= (uint32_t)HOP;
    if (!enough_new) return false;

    have_last_ = true;
    last_seq_  = w.lastSequence;
    last_gen_  = w.generation;

    if (!calibrated_) {
        calibrated_ = try_calibrate(w);
        return false;
    }
    process(w, out, restarted);
    return true;
}

void SignalProcessor::process(const ImuWindow& w, WindowResult& out, bool restarted) {
    // static: ~16 KB of working buffers kept off the thread stack
    static float am[WIN], wm[WIN], ar[3][WIN], gr[3][WIN];
    static float amf[WIN], wmf[WIN], arf[3][WIN], grf[3][WIN];

    int clips = 0;
    for (int i = 0; i < WIN; i++) {
        const ImuSample& s = w.samples[i];
        if (fabsf(s.ax) >= ACC_CLIP_G || fabsf(s.ay) >= ACC_CLIP_G || fabsf(s.az) >= ACC_CLIP_G ||
            fabsf(s.gx) >= GYR_CLIP_DPS || fabsf(s.gy) >= GYR_CLIP_DPS || fabsf(s.gz) >= GYR_CLIP_DPS)
            clips++;

        float gx = s.gx - gbx_, gy = s.gy - gby_, gz = s.gz - gbz_;
        ar[0][i] = s.ax; ar[1][i] = s.ay; ar[2][i] = s.az;
        gr[0][i] = gx;   gr[1][i] = gy;   gr[2][i] = gz;
        am[i] = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
        wm[i] = sqrtf(gx * gx + gy * gy + gz * gz);
    }

    band_pass(am, amf, WIN);
    band_pass(wm, wmf, WIN);
    for (int k = 0; k < 3; k++) {
        band_pass(ar[k], arf[k], WIN);
        band_pass(gr[k], grf[k], WIN);
    }

    const int nf = WIN - SETTLE;
    const float* const a_raw[3] = {ar[0], ar[1], ar[2]};
    const float* const g_raw[3] = {gr[0], gr[1], gr[2]};
    const float* const a_flt[3] = {arf[0] + SETTLE, arf[1] + SETTLE, arf[2] + SETTLE};
    const float* const g_flt[3] = {grf[0] + SETTLE, grf[1] + SETTLE, grf[2] + SETTLE};

    out.last_sequence = w.lastSequence;
    out.acc = features_for(amf + SETTLE, a_raw, a_flt, nf, WIN);
    out.gyr = features_for(wmf + SETTLE, g_raw, g_flt, nf, WIN);

    // ---- quality check ----
    uint8_t q = Q_OK;
    if (clips > 5) q |= Q_CLIP;
    if (restarted) q |= Q_RESTART;

    float mean = 0.0f, wmean = 0.0f;
    for (int i = 0; i < WIN; i++) { mean += am[i]; wmean += wm[i]; }
    mean /= WIN; wmean /= WIN;
    float var = 0.0f;
    for (int i = 0; i < WIN; i++) var += (am[i] - mean) * (am[i] - mean);
    float sd = sqrtf(var / WIN);

    if (sd < 0.005f && wmean < 1.0f) q |= Q_FLAT;
    if (sd < 0.05f && (mean < 0.8f || mean > 1.2f)) q |= Q_RANGE;
    out.quality = q;
}

}  // namespace dsp
