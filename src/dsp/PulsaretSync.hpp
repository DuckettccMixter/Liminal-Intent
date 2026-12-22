#pragma once
// PulsaretSync.hpp — sync edge detector. No Rack types.
//
// Finds one restart point per cycle of the sync signal:
//  - The trigger is the rising crossing of 0 V for signals that go both sides of 0 V, and of
//    the signal's own middle for one-sided signals such as 0..10 V gates.
//  - Hysteresis: after a trigger, the signal has to drop to well below that level before the
//    next one counts, so noise and extra crossings do not restart the waveform. "Well below"
//    is relative to the signal's own recent range, so quiet and loud signals both work.
//  - Sub-sample position: linear interpolation of where the level was crossed.
#include <cmath>

namespace pulsaret::host {

class SyncDetector {
public:
    void prepare(float sampleRate) noexcept {
        decay_ = 1.0f - std::exp(-1.0f / (kFollowSeconds * sampleRate));
        reset();
    }
    void reset() noexcept { hi_ = lo_ = prev_ = 0.0f; armed_ = true; since_ = 1e9f; period_ = 1e9f; }

    // Returns -1, or the position (0..1) of a trigger between the previous sample and this one.
    float process(float v) noexcept {
        if (!std::isfinite(v)) v = 0.0f;
        hi_ = (v > hi_) ? v : hi_ + (v - hi_) * decay_;
        lo_ = (v < lo_) ? v : lo_ + (v - lo_) * decay_;
        const float range = hi_ - lo_;
        // 0 V counts as the level when it lies within the middle half of the range.
        const bool bipolar = lo_ < -0.25f * range && hi_ > 0.25f * range;
        const float up = bipolar ? 0.0f : 0.5f * (hi_ + lo_);
        const float down = up - kHysteresis * (up - lo_);
        float at = -1.0f;
        since_ += 1.0f;
        if (range >= kMinRangeVolts) {
            if (armed_ && v > up) {
                armed_ = false;
                const float d = v - prev_;
                at = (d > 0.0f) ? (up - prev_) / d : 1.0f;
                at = (at > 0.0f) ? ((at < 1.0f) ? at : 1.0f) : 0.0f;
                period_ = since_ - 1.0f + at;       // samples since the previous trigger
                since_ = 1.0f - at;
            } else if (v < down) {
                armed_ = true;
            }
        }
        prev_ = v;
        return at;
    }
    // Samples between the last two triggers; very large when the sync has stopped.
    float periodSamples() const noexcept { return (since_ > 2.0f * period_) ? 1e9f : period_; }

private:
    static constexpr float kHysteresis = 0.7f;      // how far down towards the lowest level
    static constexpr float kFollowSeconds = 0.3f;
    static constexpr float kMinRangeVolts = 0.2f;   // ignore anything smaller (hum, noise floor)
    float hi_{0}, lo_{0}, prev_{0}, decay_{0.0001f}, since_{1e9f}, period_{1e9f};
    bool armed_{true};
};

} // namespace pulsaret::host
