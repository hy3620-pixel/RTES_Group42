// Laptop test for lib/DSP. Simulates the IMU ring buffer: 52 Hz samples, clamped to the
// sensor ranges, last 256 copied into an ImuWindow every 100 ms (like loop() does).
//
// Build & run (from test_host/):
//   g++ -O2 -I../lib/DSP -I../lib/IMU test_dsp.cpp ../lib/DSP/dsp.cpp -o test_dsp && ./test_dsp
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <random>
#include "dsp.h"

using namespace dsp;
static const float PI = 3.14159265f;
typedef ImuSample (*Gen)(float t, std::mt19937& rng);

static float nz(std::mt19937& r, float s) { std::normal_distribution<float> d(0, s); return d(r); }

static ImuSample rest(float, std::mt19937& r) {
    return {nz(r, .003f), nz(r, .003f), 1 + nz(r, .003f), 0.4f + nz(r, .3f), -0.2f + nz(r, .3f), nz(r, .3f)};
}
static ImuSample walking(float t, std::mt19937& r) {
    float s = sinf(2 * PI * 1.8f * t), h = sinf(2 * PI * 3.6f * t);
    return {0.35f * s + nz(r, .05f), 0.1f * h + nz(r, .05f), 1 + 0.15f * h + nz(r, .05f),
            60 * cosf(2 * PI * 1.8f * t) + nz(r, 5), nz(r, 5), nz(r, 5)};
}
static ImuSample brushing(float t, std::mt19937& r) {
    float s = sinf(2 * PI * 4.5f * t - (0.8f / 0.3f) * cosf(2 * PI * 0.3f * t));   // 3.7-5.3 Hz
    return {0.6f * s + nz(r, .1f), 0.2f * s + nz(r, .1f), 1 + nz(r, .1f), 80 * s + nz(r, 15), nz(r, 15), nz(r, 15)};
}
static ImuSample convulsion(float t, std::mt19937& r) {   // 3.5 Hz, ~2 g swing
    float s = sinf(2 * PI * 3.5f * t);
    return {2.0f * s + nz(r, .2f), 1.0f * s + nz(r, .2f), 1 + 0.7f * s + nz(r, .2f),
            350 * s + nz(r, 20), 120 * s + nz(r, 20), nz(r, 20)};
}
static ImuSample violent(float t, std::mt19937& r) {      // same rhythm, ~3.5 g swing -> clips at 4 g
    ImuSample s = convulsion(t, r);
    s.ax *= 1.8f; s.ay *= 1.8f; return s;
}
static ImuSample impact(float t, std::mt19937& r) {
    ImuSample s = rest(t, r);
    float d = t - 12.0f;                                   // inside the last window
    if (d > 0 && d < 0.1f) { s.ax += 3.5f * expf(-d * 40); s.gx += 300 * expf(-d * 40); }
    return s;
}

static ImuSample clampSensor(ImuSample s) {
    auto c = [](float v, float lim) { return std::max(-lim, std::min(lim, v)); };
    return {c(s.ax, ACC_RANGE_G), c(s.ay, ACC_RANGE_G), c(s.az, ACC_RANGE_G),
            c(s.gx, GYR_RANGE_DPS), c(s.gy, GYR_RANGE_DPS), c(s.gz, GYR_RANGE_DPS)};
}

static void run(const char* name, Gen g) {
    std::mt19937 rng(42);
    std::deque<ImuSample> ring;
    SignalProcessor sp;
    WindowResult r{}, last{};
    int results = 0;
    uint32_t seq = 0;
    for (int i = 0; i < (int)(FS * 16); i++) {           // 16 s: first 6 s still (calibration)
        float t = i / FS;
        ImuSample s = clampSensor(t < 6.0f ? rest(t, rng) : g(t, rng));
        ring.push_back(s); seq++;
        if (ring.size() > (size_t)WIN) ring.pop_front();
        if (i % 5 == 0 && ring.size() == (size_t)WIN) {   // loop() polls every ~100 ms
            ImuWindow w;
            for (int k = 0; k < WIN; k++) w.samples[k] = ring[k];
            w.firstSequence = seq - WIN; w.lastSequence = seq - 1; w.generation = 1;
            if (sp.update(w, r)) { last = r; results++; }
        }
    }
    printf("%-11s | %6.3f %6.2f %5.2f %5.2f | %6.1f %6.2f %5.2f %5.2f | q=%-2u | %s, %d results\n", name,
           last.acc.rms, last.acc.dom_freq, last.acc.periodicity, last.acc.band_ratio,
           last.gyr.rms, last.gyr.dom_freq, last.gyr.periodicity, last.gyr.band_ratio,
           last.quality, sp.calibrated() ? "calibrated" : "NOT calibrated", results);
}

int main() {
    printf("Pure-sine check (256 samples at 52 Hz):\n");
    for (float f : {1.0f, 2.0f, 3.5f, 5.0f, 7.0f}) {
        float x[WIN], y[WIN], df, br;
        for (int i = 0; i < WIN; i++) x[i] = sinf(2 * PI * f * i / FS);
        band_pass(x, y, WIN);
        spectrum_features(x, WIN, &df, &br);
        printf("  true %.1f Hz -> %.2f Hz, band %.2f, periodicity %.2f\n", f, df, br, periodicity(y + SETTLE, WIN - SETTLE));
    }
    printf("\n%-11s | %-27s | %-27s |\n", "activity", "acc: rms   freq  per  band", "gyr: rms   freq  per  band");
    run("rest", rest);
    run("walking", walking);
    run("brushing", brushing);
    run("convulsion", convulsion);
    run("violent", violent);
    run("impact", impact);
    return 0;
}
