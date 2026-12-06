// Runs the real DSP + detector code over a simulated day-in-the-life sequence and writes
// one CSV row per processed window, for plotting (tools/plot_results.py).
// Build & run (from test_host/):
//   g++ -O2 -I../lib/DSP -I../lib/IMU export_timeline.cpp ../lib/DSP/dsp.cpp ../lib/DSP/detector.cpp -o export_timeline && ./export_timeline > timeline.csv
#define main detector_test_main
#include "test_detector.cpp"
#undef main

static const char* act_name(Act a) {
    switch (a) {
        case REST: return "rest"; case WALK: return "walking"; case RUN: return "running";
        case BRUSH: return "brushing"; case CONVULSE: return "convulsion"; case VIOLENT: return "violent";
        case CLAP: return "clapping";
    }
    return "?";
}

// Peak detector score and alert latency for one scenario (after 6 s still calibration)
static void peak(const char* name, std::vector<Seg> segs) {
    std::mt19937 rng(7);
    std::deque<ImuSample> ring;
    SignalProcessor sp;
    SeizureDetector det;
    uint32_t seq = 0;
    float t = 0, shake = -1, onset = -1;
    int best = 0, alerts = 0;
    std::vector<Seg> all = {{REST, 6}};
    all.insert(all.end(), segs.begin(), segs.end());
    for (auto& sg : all) {
        if ((sg.act == CONVULSE || sg.act == VIOLENT) && shake < 0) shake = t;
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
                    if (d.score > best) best = d.score;
                    if (d.onset) { alerts++; if (onset < 0) onset = t; }
                }
            }
        }
    }
    printf("%s,%d,%d,%.1f\n", name, best, alerts, (onset >= 0 && shake >= 0) ? onset - shake : -1.0f);
}

int main(int argc, char** argv) {
    if (argc > 1) {   // ./export_timeline scenarios
        printf("scenario,peak_score,alerts,latency_s\n");
        peak("Convulsion 40 s", {{REST, 10}, {CONVULSE, 40}, {REST, 40}});
        peak("Convulsion 20 s", {{REST, 10}, {CONVULSE, 20}, {REST, 40}});
        peak("Violent (clipping)", {{REST, 10}, {VIOLENT, 30}, {REST, 40}});
        peak("Brief jolt 1 s", {{REST, 10}, {CONVULSE, 1}, {REST, 30}});
        peak("Running", {{RUN, 120}});
        peak("Brushing teeth", {{BRUSH, 120}});
        peak("Walking", {{WALK, 120}});
        peak("Clapping", {{CLAP, 60}});
        peak("Rest", {{REST, 120}});
        return 0;
    }
    std::vector<Seg> segs = {{REST, 8}, {WALK, 30}, {REST, 8}, {BRUSH, 25}, {REST, 8},
                             {RUN, 30}, {REST, 8}, {CONVULSE, 40}, {REST, 45}};
    std::mt19937 rng(11);
    std::deque<ImuSample> ring;
    SignalProcessor sp;
    SeizureDetector det;
    uint32_t seq = 0;
    float t = 0;

    printf("t,activity,a_rms,a_freq,w_freq,a_per,w_rms,cand,score,state,onset\n");
    for (auto& sg : segs) {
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
                    printf("%.2f,%s,%.4f,%.2f,%.2f,%.3f,%.2f,%d,%d,%s,%d\n", t, act_name(sg.act),
                           r.acc.rms, r.acc.dom_freq, r.gyr.dom_freq, r.acc.periodicity, r.gyr.rms,
                           d.candidate, d.score, state_name(d.state), d.onset);
                }
            }
        }
    }
    // segment boundaries as comments for the plot
    float s = 0;
    for (auto& sg : segs) { printf("#seg,%s,%.2f,%.2f\n", act_name(sg.act), s, s + sg.seconds); s += sg.seconds; }
    return 0;
}
