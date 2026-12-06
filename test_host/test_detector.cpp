// Scenario test for the seizure detector: simulated IMU stream -> ring -> features -> detector.
// Build & run (from test_host/):
//   g++ -O2 -I../lib/DSP -I../lib/IMU test_detector.cpp ../lib/DSP/dsp.cpp ../lib/DSP/detector.cpp -o test_detector && ./test_detector
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <random>
#include <vector>
#include "dsp.h"
#include "detector.h"

using namespace dsp;
static const float PI = 3.14159265f;
enum Act { REST, WALK, RUN, BRUSH, CONVULSE, VIOLENT, CLAP };
struct Seg { Act act; float seconds; };

static float nz(std::mt19937& r, float s) { std::normal_distribution<float> d(0, s); return d(r); }

static ImuSample gen(Act a, float t, std::mt19937& r) {
    switch (a) {
    case REST:
        return {nz(r, .003f), nz(r, .003f), 1 + nz(r, .003f), 0.4f + nz(r, .3f), -0.2f + nz(r, .3f), nz(r, .3f)};
    case WALK: {
        float s = sinf(2 * PI * 1.8f * t), h = sinf(2 * PI * 3.6f * t);
        return {0.35f * s + nz(r, .05f), 0.1f * h + nz(r, .05f), 1 + 0.15f * h + nz(r, .05f),
                60 * cosf(2 * PI * 1.8f * t) + nz(r, 5), nz(r, 5), nz(r, 5)};
    }
    case RUN: {   // arm swing ~1.4 Hz, foot strikes ~2.8 Hz
        float s = sinf(2 * PI * 1.4f * t), h = sinf(2 * PI * 2.8f * t);
        return {0.9f * s + nz(r, .1f), 0.3f * h + nz(r, .1f), 1 + 0.5f * h + nz(r, .1f),
                220 * cosf(2 * PI * 1.4f * t) + nz(r, 15), 40 * h + nz(r, 15), nz(r, 15)};
    }
    case BRUSH: {
        float s = sinf(2 * PI * 4.5f * t - (0.8f / 0.3f) * cosf(2 * PI * 0.3f * t));
        return {0.6f * s + nz(r, .1f), 0.2f * s + nz(r, .1f), 1 + nz(r, .1f), 80 * s + nz(r, 15), nz(r, 15), nz(r, 15)};
    }
    case CONVULSE: {   // 3.5 Hz with slowly varying amplitude
        float amp = 1.0f + 0.25f * sinf(2 * PI * 0.2f * t);
        float s = amp * sinf(2 * PI * 3.5f * t);
        return {2.0f * s + nz(r, .2f), 1.0f * s + nz(r, .2f), 1 + 0.7f * s + nz(r, .2f),
                350 * s + nz(r, 20), 120 * s + nz(r, 20), nz(r, 20)};
    }
    case VIOLENT: {
        ImuSample s = gen(CONVULSE, t, r);
        s.ax *= 1.8f; s.ay *= 1.8f; return s;
    }
    case CLAP: {   // sharp impact every 0.5 s (2 Hz)
        ImuSample s = gen(REST, t, r);
        float ph = fmodf(t, 0.5f);
        if (ph < 0.08f) { s.ax += 3.0f * expf(-ph * 50); s.gx += 250 * expf(-ph * 50); }
        return s;
    }
    }
    return {};
}

static ImuSample clampSensor(ImuSample s) {
    auto c = [](float v, float lim) { return std::max(-lim, std::min(lim, v)); };
    return {c(s.ax, ACC_RANGE_G), c(s.ay, ACC_RANGE_G), c(s.az, ACC_RANGE_G),
            c(s.gx, GYR_RANGE_DPS), c(s.gy, GYR_RANGE_DPS), c(s.gz, GYR_RANGE_DPS)};
}

static void run(const char* name, std::vector<Seg> segs, bool verbose = false, bool brief_shake = false) {
    std::mt19937 rng(7);
    std::deque<ImuSample> ring;
    SignalProcessor sp;
    SeizureDetector det;
    uint32_t seq = 0;
    float t = 0, shake_start = -1, shake_end = -1;
    int onsets = 0;
    float first_onset = -1, end_time = -1;

    std::vector<Seg> all = {{REST, 6}};   // still at start for gyro calibration
    all.insert(all.end(), segs.begin(), segs.end());

    for (auto& sg : all) {
        bool shaking = (sg.act == CONVULSE || sg.act == VIOLENT);
        if (shaking && shake_start < 0) shake_start = t;
        int n = (int)(sg.seconds * FS);
        for (int i = 0; i < n; i++, t += 1.0f / FS) {
            ring.push_back(clampSensor(gen(sg.act, t, rng))); seq++;
            if (ring.size() > (size_t)WIN) ring.pop_front();
            if (seq % 5 == 0 && ring.size() == (size_t)WIN) {
                ImuWindow w;
                for (int k = 0; k < WIN; k++) w.samples[k] = ring[k];
                w.firstSequence = seq - WIN; w.lastSequence = seq - 1; w.generation = 1;
                WindowResult r;
                if (sp.update(w, r)) {
                    Detection d = det.update(r);
                    if (verbose)
                        printf("    t=%5.1fs %-9s cand=%d score=%d why=0x%02x a_rms=%.2f f=%.1f per=%.2f\n", t,
                               state_name(d.state), d.candidate, d.score, d.reasons, r.acc.rms, r.acc.dom_freq,
                               r.acc.periodicity);
                    if (d.onset) { onsets++; if (first_onset < 0) first_onset = t; }
                    if (d.ended && end_time < 0) end_time = t;
                }
            }
        }
        if (shaking) shake_end = t;
    }

    printf("%-34s alerts=%d", name, onsets);
    if (brief_shake) {
        printf(onsets ? "  FALSE ALARM (brief shake)" : "  ok (too short to alert)");
    } else if (shake_start >= 0) {
        if (first_onset >= 0) printf("  detected %.1f s after shaking began", first_onset - shake_start);
        else printf("  MISSED");
        if (end_time >= 0) printf(", cleared %.1f s after it stopped", end_time - shake_end);
    } else {
        printf(onsets ? "  FALSE ALARM" : "  ok (no alert)");
    }
    printf("\n");
}

int main() {
    printf("Should alert:\n");
    run("  convulsion 40 s", {{REST, 10}, {CONVULSE, 40}, {REST, 40}});
    run("  convulsion 20 s", {{REST, 10}, {CONVULSE, 20}, {REST, 40}});
    run("  violent (clipping at 4 g) 30 s", {{REST, 10}, {VIOLENT, 30}, {REST, 40}});
    printf("\nShould NOT alert:\n");
    run("  rest 2 min", {{REST, 120}});
    run("  walking 2 min", {{WALK, 120}});
    run("  running 2 min", {{RUN, 120}});
    run("  brushing teeth 2 min", {{BRUSH, 120}});
    run("  clapping 1 min", {{CLAP, 60}});
    run("  brief jolt 1 s", {{REST, 10}, {CONVULSE, 1}, {REST, 30}}, false, true);
    printf("\nTimeline, convulsion 20 s:\n");
    run("  convulsion 20 s", {{REST, 6}, {CONVULSE, 20}, {REST, 24}}, true);
    return 0;
}
