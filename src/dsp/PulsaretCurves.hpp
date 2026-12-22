#pragma once
// PulsaretCurves.hpp — knob position (0..1) <-> core parameter for the Rack wrapper, v2.2.0.
// No Rack types, so tests can run exactly this code.
//
// Duty: exponential, 0.1 * 10^x. The bandwidth of a pulsaret follows 1/duty, so equal
//       knob steps now give equal ratios of duty.
// Dist: 0.02 + 0.96 * x^1.5. A compromise: at mix 0 the timbre change was concentrated in the
//       first quarter of the old linear knob; at high mix the linear knob was already even.
//
// CV is added to the knob position (before the curve), so CV and knob feel the same.
#include <cmath>

namespace pulsaret::host {

enum class DistCurve { Linear, Power15 };
inline constexpr DistCurve kDistCurve = DistCurve::Power15;   // <- the shipped choice

inline float clamp01(float x) noexcept { return (x > 0.f) ? ((x < 1.f) ? x : 1.f) : 0.f; }   // NaN -> 0

inline float dutyFromKnob(float x) noexcept {
    constexpr float kLog2Of10 = 3.32192809f;
    return 0.1f * std::exp2(kLog2Of10 * clamp01(x));
}
inline float knobFromDuty(float duty) noexcept {
    return clamp01(std::log10(((duty > 0.1f) ? duty : 0.1f) * 10.f));
}

inline float distFromKnob(float x, DistCurve curve = kDistCurve) noexcept {
    x = clamp01(x);
    return 0.02f + 0.96f * ((curve == DistCurve::Power15) ? x * std::sqrt(x) : x);
}
inline float knobFromDist(float d, DistCurve curve = kDistCurve) noexcept {
    const float t = clamp01((d - 0.02f) / 0.96f);
    if (curve == DistCurve::Linear) return t;
    const float c = std::cbrt(t);
    return c * c;
}

} // namespace pulsaret::host
