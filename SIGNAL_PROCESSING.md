# Seizure detection task (Deliverable 5)

## Threads

```
IMU_FIFO_Task  (lib/IMU, AboveNormal)   FIFO watermark ISR -> read IMU -> sampleRingAppend()
Seizure_Task   (lib/Seizure, Normal)    every 200 ms: imuCopyLatestWindow()
                                        -> SignalProcessor (once per ~2 s of new data)
                                        -> SeizureDetector -> LED -> reportMailbox
main loop      (src/main.cpp, Normal)   seizureGetReport() -> serial
```

- Acquisition has higher priority, so detection can never delay sampling.
- Seizure_Task -> main communicates through `rtos::Mail<SeizureReport, 8>` (nonblocking on both ends;
  `seizureDroppedReports()` counts any overflow).
- Detector state is also readable any time via `seizureGetState()` (atomic) - the BLE task can use this.
- Each report carries `processUs`, the time to process one window (CSV column `proc_us`).
  It must stay far below the 2 s period.

API (`lib/Seizure/seizure_task.h`): `seizureStart()`, `seizureGetTaskState()`, `seizureGetState()`,
`seizureGetReport()`, `seizureGetGyroBias()`, `seizureDroppedReports()`.

# Signal processing

Added on top of the existing acquisition code. Nothing in `lib/IMU`, `lib/Sample` or `lib/Teleplot` was changed.

```
lib/DSP/dsp.h, dsp.cpp   signal processing (pure C++, testable on a laptop)
lib/DSP/detector.*       seizure classifier: per-window rules + persistence state machine
lib/Seizure/seizure_task.*  the Seizure_Task RTOS thread (uses DSP + detector)
src/main.cpp             starts both tasks, prints reports
test_host/test_dsp.cpp   laptop test of the features
test_host/test_detector.cpp  laptop scenario test of the detector (should / should not alert)
tools/features.py        record labelled features over serial and plot them for tuning
```

## How it connects

```
IMU FIFO (52 Hz) -> watermark ISR -> IMU thread -> sampleRingAppend()      [existing]
Seizure_Task: imuCopyLatestWindow(window) -> processor.update(window, result)    [new]
```

`update()` uses `lastSequence` to run only when ~2 s (104) of new samples have arrived, and
`generation` to flag a window that follows a FIFO recovery (quality bit 4).

## Per window (256 samples, 4.9 s)

1. Gyro bias removal (bias measured from the first still window after boot)
2. |a|, |w| and each axis: mean removed, 2-8 Hz Butterworth band-pass (fs = 52 Hz), first 0.5 s skipped
3. Quality check: clipping (2), ring restarted (4), no motion (8), sensor range fault (16); 0 = good
4. Features, for accel and gyro:
   - RMS, peak-to-peak: band-passed magnitude (orientation-independent energy)
   - dominant frequency, band ratio (256-pt FFT), periodicity (autocorrelation): dominant axis

Frequency features use the dominant axis because a magnitude doubles the frequency (|sin| repeats
twice per cycle): 1.8 Hz walking would read as 3.6 Hz and fall inside the seizure band.

## Output

`main.cpp` switches:
- `FEATURES_AS_CSV 1`: one CSV line every 2 s (`seq,a_rms,a_freq,a_per,a_band,a_p2p,w_rms,...,quality`)
- `FEATURES_AS_CSV 0`: Teleplot format (`>a_rms:0.012`) to plot features live
- `SHOW_RAW_TELEPLOT 1`: also stream raw samples (the old behaviour)

Keep the board still for ~5 s after reset so the gyro can calibrate.

## Range warning

`imu_fifo.cpp` sets accel to +-4 g and gyro to +-500 dps. Vigorous shaking can exceed 4 g; the
laptop test's "violent" case clips (quality = 2). Recommended: `accelRange = 8` (or 16) and
`gyroRange = 1000` (or 2000), then update `ACC_RANGE_G` / `GYR_RANGE_DPS` in `lib/DSP/dsp.h` to match.

## Laptop test

```
cd test_host
g++ -O2 -I../lib/DSP -I../lib/IMU test_dsp.cpp ../lib/DSP/dsp.cpp -o test_dsp && ./test_dsp
```

## Seizure detector (lib/DSP/detector.*)

Targets the clonic phase of a tonic-clonic seizure: strong, rhythmic 2-7 Hz shaking with rotation,
sustained for many seconds.

A window is a **candidate** when all hold (thresholds in `DetectorConfig`):

| Check | Default | Rejects |
|---|---|---|
| accel RMS (band-passed) | >= 0.25 g | rest, typing, brushing |
| gyro RMS (band-passed) | >= 50 dps | small tremor |
| dominant freq, accel AND gyro | 2-7.5 Hz | walking, running (arm rotates ~1.4 Hz) |
| periodicity (accel or gyro) | >= 0.6 | impacts, random movement |
| 2-8 Hz power share (accel or gyro) | >= 0.6 | broadband motion |
| quality | not flat / fault / restart | bad data (clipping is allowed) |

Leaky counter: candidate +1, otherwise -1. Score 3 (~5 s of steady shaking) -> **SEIZURE**.
A 1 s jolt does not alert; a steady 2 s shake can. Set `onset_score = 7` for ~13 s and fewer alerts on brief shaking.
In SEIZURE the energy thresholds drop to 70% (hysteresis). Score 0 -> event ends (~10 s after shaking stops) -> 60 s cooldown.

LED: blue = SUSPECT, red = SEIZURE. Serial: `# !!! SEIZURE DETECTED ...` at onset.
CSV adds `cand,score,state,proc_us,failed` (`failed` = which checks a window missed).

Laptop scenario test (simulated): convulsions detected ~5 s after onset; no alert for
2 min of rest, walking, running, brushing teeth, 1 min clapping, or a 1 s jolt.
Thresholds are starting points: re-tune from real recordings with `tools/features.py`.

```
cd test_host
g++ -O2 -I../lib/DSP -I../lib/IMU test_detector.cpp ../lib/DSP/dsp.cpp ../lib/DSP/detector.cpp -o test_detector && ./test_detector
```

## Graphs for the report (docs/)

- `docs/fig_timeline.png`: features and detector score over a simulated sequence
  (walking, brushing, running, convulsion). Only the convulsion alerts.
- `docs/fig_scenarios.png`: highest detector score per scenario vs. the alert threshold.

Regenerate (from test_host/):
```
g++ -O2 -I../lib/DSP -I../lib/IMU export_timeline.cpp ../lib/DSP/dsp.cpp ../lib/DSP/detector.cpp -o export_timeline
./export_timeline > ../docs/timeline.csv
./export_timeline scenarios > ../docs/scenarios.csv
cd ../docs && python ../tools/plot_results.py timeline.csv scenarios.csv
```
