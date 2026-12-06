#include "detector.h"

namespace dsp {

const char* state_name(DetState s) {
    switch (s) {
        case DetState::IDLE:     return "IDLE";
        case DetState::SUSPECT:  return "SUSPECT";
        case DetState::SEIZURE:  return "SEIZURE";
        case DetState::COOLDOWN: return "COOLDOWN";
    }
    return "?";
}

uint8_t SeizureDetector::check(const WindowResult& r, float k) const {
    uint8_t why = 0;
    // Clipping (Q_CLIP) is NOT a reason to reject: it means very strong motion.
    if (r.quality & (Q_FLAT | Q_RANGE | Q_RESTART)) why |= R_QUALITY;
    if (r.acc.rms < cfg_.min_acc_rms * k) why |= R_ENERGY;
    if (r.gyr.rms < cfg_.min_gyr_rms * k) why |= R_ROTATE;
    auto in_band = [&](float f) { return f >= cfg_.min_freq_hz && f <= cfg_.max_freq_hz; };
    if (!in_band(r.acc.dom_freq) || !in_band(r.gyr.dom_freq)) why |= R_FREQ;
    // Rhythm / band: accept if either sensor shows it (wrist can shake mostly linearly or mostly rotationally)
    if (r.acc.periodicity < cfg_.min_periodicity && r.gyr.periodicity < cfg_.min_periodicity) why |= R_RHYTHM;
    if (r.acc.band_ratio < cfg_.min_band_ratio && r.gyr.band_ratio < cfg_.min_band_ratio) why |= R_BAND;
    return why;
}

Detection SeizureDetector::update(const WindowResult& r) {
    Detection d{};
    bool in_event = (state_ == DetState::SEIZURE);
    d.reasons   = check(r, in_event ? cfg_.hysteresis : 1.0f);
    d.candidate = (d.reasons == 0);

    // leaky counter
    if (d.candidate) {
        if (score_ < cfg_.max_score) score_++;
    } else if (score_ > 0) {
        score_--;
    }

    switch (state_) {
        case DetState::IDLE:
        case DetState::SUSPECT:
            if (score_ >= cfg_.onset_score) {
                state_ = DetState::SEIZURE;
                event_windows_ = 0;
                d.onset = true;
            } else {
                state_ = score_ > 0 ? DetState::SUSPECT : DetState::IDLE;
            }
            break;

        case DetState::SEIZURE:
            event_windows_++;
            if (score_ == 0) {
                state_ = DetState::COOLDOWN;
                cooldown_ = cfg_.cooldown_windows;
                d.ended = true;
            }
            break;

        case DetState::COOLDOWN:
            // keep scoring, but don't alert again until cooldown expires
            if (cooldown_ > 0) cooldown_--;
            if (cooldown_ == 0) {
                state_ = score_ > 0 ? DetState::SUSPECT : DetState::IDLE;
                if (score_ >= cfg_.onset_score) { state_ = DetState::SEIZURE; event_windows_ = 0; d.onset = true; }
            }
            break;
    }

    d.state = state_;
    d.score = score_;
    d.event_windows = event_windows_;
    return d;
}

}  // namespace dsp
