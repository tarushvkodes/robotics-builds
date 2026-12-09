#pragma once
#ifndef ROCKY_DESK_FIRMWARE_ROCKY_EYES_H_
#define ROCKY_DESK_FIRMWARE_ROCKY_EYES_H_

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ != 0)
#error "rocky_eyes.h requires IEEE-754 NaN semantics; do not compile with -ffast-math"
#endif

// Self-contained C++17 expressive eye animator and critically-damped,
// slew-clamped pan/tilt head controller for the Rocky desk companion.
// Zero Arduino-only dependencies (requires C++17 for `inline constexpr`):
// verified on host compilers (`clang++`/`g++ -std=c++17 -Wall -Wextra -Werror -Wpedantic`).
// Target board: ESP32-S3-DevKitC-1 N16R8 (OPI PSRAM, arduino-esp32 3.x / ESP-IDF 5.x
// with C++17 enabled; not yet compiled or flashed on physical ESP32 hardware).

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rocky {

inline constexpr float kPanMinDeg = -60.0f;
inline constexpr float kPanMaxDeg = 60.0f;
inline constexpr float kTiltMinDeg = -25.0f;
inline constexpr float kTiltMaxDeg = 35.0f;
inline constexpr float kMaxServoLimitDeg = 360.0f;

inline constexpr float kDefaultPanNaturalFreqRadS = 10.0f;
inline constexpr float kDefaultTiltNaturalFreqRadS = 9.0f;
inline constexpr float kDefaultPanMaxSlewDegPerSec = 180.0f;
inline constexpr float kDefaultTiltMaxSlewDegPerSec = 140.0f;
inline constexpr float kMaxUpdateDtSec = 0.05f;

inline constexpr float kSleepPanDeg = 0.0f;
inline constexpr float kSleepTiltDeg = -20.0f;

inline constexpr std::uint16_t kServoPwmMinUs = 500U;
inline constexpr std::uint16_t kServoPwmCenterUs = 1500U;
inline constexpr std::uint16_t kServoPwmMaxUs = 2500U;

enum class EyeState : std::uint8_t {
    IDLE = 0,
    LISTENING = 1,
    THINKING = 2,
    SPEAKING = 3,
    SLEEPING = 4,
    CURIOUS = 5,
};

constexpr EyeState sanitize_eye_state(EyeState state) noexcept {
    switch (state) {
        case EyeState::IDLE:
        case EyeState::LISTENING:
        case EyeState::THINKING:
        case EyeState::SPEAKING:
        case EyeState::SLEEPING:
        case EyeState::CURIOUS:
            return state;
    }
    return EyeState::IDLE;
}

inline const char* eye_state_name(EyeState state) noexcept {
    switch (sanitize_eye_state(state)) {
        case EyeState::IDLE:
            return "IDLE";
        case EyeState::LISTENING:
            return "LISTENING";
        case EyeState::THINKING:
            return "THINKING";
        case EyeState::SPEAKING:
            return "SPEAKING";
        case EyeState::SLEEPING:
            return "SLEEPING";
        case EyeState::CURIOUS:
            return "CURIOUS";
    }
    return "IDLE";
}

inline float clamp_float(
    float value,
    float min_val,
    float max_val,
    float neutral_val = 0.0f
) noexcept {
    if (!std::isfinite(min_val) || !std::isfinite(max_val)) {
        return std::isfinite(neutral_val) ? neutral_val : 0.0f;
    }
    const float lo = std::min(min_val, max_val);
    const float hi = std::max(min_val, max_val);
    if (std::isnan(value)) {
        const float safe_neutral = std::isfinite(neutral_val) ? neutral_val : 0.0f;
        return std::max(lo, std::min(safe_neutral, hi));
    }
    if (std::isinf(value)) {
        return (value > 0.0f) ? hi : lo;
    }
    return std::max(lo, std::min(value, hi));
}

// Convert a signed joint angle (degrees from center) to an analog hobby-servo
// PWM pulse width in microseconds, safely clamped to [500, 2500] us.
// Standard 180-deg MG90S mapping: 1500 us = 0 deg, ~11.111 us/deg (+/-90 deg -> 500..2500 us).
// Safety semantics:
//   - Non-finite center/scale or non-positive scale -> safe neutral center (1500 us).
//   - Finite center_us outside [500, 2500] us is clamped to [500, 2500] us;
//     NaN angle returns that clamped safe_center (1500 us by default).
//   - +Inf angle (uninverted) -> 2500 us; -Inf angle (uninverted) -> 500 us.
inline std::uint16_t angle_to_pwm_us(
    float angle_deg,
    float center_us = static_cast<float>(kServoPwmCenterUs),
    float us_per_deg = 1000.0f / 90.0f,
    bool invert = false
) noexcept {
    if (!std::isfinite(center_us) || !std::isfinite(us_per_deg) || us_per_deg <= 0.0f) {
        return kServoPwmCenterUs;
    }
    const float min_us = static_cast<float>(kServoPwmMinUs);
    const float max_us = static_cast<float>(kServoPwmMaxUs);
    const float safe_center = clamp_float(
        center_us,
        min_us,
        max_us,
        static_cast<float>(kServoPwmCenterUs)
    );
    if (std::isnan(angle_deg)) {
        return static_cast<std::uint16_t>(std::lround(safe_center));
    }
    const float signed_deg = invert ? -angle_deg : angle_deg;
    if (std::isinf(signed_deg)) {
        return (signed_deg > 0.0f) ? kServoPwmMaxUs : kServoPwmMinUs;
    }
    const float pulse = clamp_float(
        safe_center + (signed_deg * us_per_deg),
        min_us,
        max_us,
        safe_center
    );
    return static_cast<std::uint16_t>(std::lround(pulse));
}

// Single-axis critically-damped (zeta = 1.0) position controller with hard
// velocity/slew clamping and angle-range enforcement.
// Uses the exact analytical critically-damped step so any positive dt is
// unconditionally stable without overshoot on step commands from rest
// (mid-slew retargeting with nonzero initial velocity smoothly brakes to target
// within mechanical travel limits).
class SmoothServoAxis {
public:
    SmoothServoAxis(
        float min_deg,
        float max_deg,
        float natural_freq_rad_s,
        float max_slew_deg_per_sec,
        float initial_deg = 0.0f,
        float fallback_natural_freq_rad_s = kDefaultPanNaturalFreqRadS,
        float fallback_max_slew_deg_per_sec = kDefaultPanMaxSlewDegPerSec
    ) noexcept
        : min_deg_(sanitize_min_deg(min_deg, max_deg)),
          max_deg_(sanitize_max_deg(min_deg, max_deg)),
          omega_(sanitize_positive(
              natural_freq_rad_s,
              0.1f,
              1000.0f,
              sanitize_positive(fallback_natural_freq_rad_s, 0.1f, 1000.0f, kDefaultPanNaturalFreqRadS)
          )),
          max_slew_(sanitize_positive(
              max_slew_deg_per_sec,
              1.0f,
              10000.0f,
              sanitize_positive(fallback_max_slew_deg_per_sec, 1.0f, 10000.0f, kDefaultPanMaxSlewDegPerSec)
          )),
          pos_(clamp_float(initial_deg, min_deg_, max_deg_, 0.0f)),
          vel_(0.0f),
          target_(pos_) {}

    void set_target(float target_deg) noexcept {
        target_ = clamp_float(target_deg, min_deg_, max_deg_, target_);
    }

    void reset(float position_deg) noexcept {
        pos_ = clamp_float(position_deg, min_deg_, max_deg_, 0.0f);
        target_ = pos_;
        vel_ = 0.0f;
    }

    float update(float dt_sec) noexcept {
        if (!std::isfinite(dt_sec) || dt_sec <= 0.0f) {
            return pos_;
        }

        const double prev_pos_d = static_cast<double>(pos_);
        const double target_d = static_cast<double>(target_);
        const double min_d = static_cast<double>(min_deg_);
        const double max_d = static_cast<double>(max_deg_);
        const double w = static_cast<double>(omega_);
        const double max_slew_d = static_cast<double>(max_slew_);
        // Clamp per-step dt so a stalled host/Wi-Fi/serial loop can never command a
        // sudden 90-120 deg single-frame jump that overloads MG90S gears or the 5V rail.
        const double dt = std::min(static_cast<double>(dt_sec), static_cast<double>(kMaxUpdateDtSec));
        const double w_dt = w * dt;

        double ideal_pos_d = target_d;
        double next_vel_d = 0.0;
        if (w_dt < 30.0) {
            // Exact critically-damped solution:
            // e(t) = (e0 + (v0 + w*e0)*t) * exp(-w*t)
            // v(t) = (v0 - (v0 + w*e0)*w*t) * exp(-w*t)
            const double error = prev_pos_d - target_d;
            const double v0 = static_cast<double>(vel_);
            const double exp_term = std::exp(-w_dt);
            const double c2 = v0 + (w * error);
            const double ideal_error = (error + (c2 * dt)) * exp_term;
            ideal_pos_d = target_d + ideal_error;
            next_vel_d = (v0 - (c2 * w_dt)) * exp_term;
        }

        // Enforce hard slew-rate limit per step in double precision (avoiding float32
        // overflow/UB on wide bounds) to protect micro-servo gears and the 5V desk rail.
        const double span_d = max_d - min_d;
        const double raw_max_step_d = max_slew_d * dt;
        const double max_step_d = (raw_max_step_d > span_d) ? span_d : raw_max_step_d;
        const double raw_delta_d = ideal_pos_d - prev_pos_d;
        double clamped_delta_d = std::isfinite(raw_delta_d) ? raw_delta_d : 0.0;
        bool slew_clamped = false;
        if (clamped_delta_d > max_step_d) {
            clamped_delta_d = max_step_d;
            slew_clamped = true;
        } else if (clamped_delta_d < -max_step_d) {
            clamped_delta_d = -max_step_d;
            slew_clamped = true;
        }

        double next_pos_d = std::max(min_d, std::min(prev_pos_d + clamped_delta_d, max_d));
        if (slew_clamped) {
            // Cap exit velocity to the critically-damped zero-overshoot braking
            // envelope |v| <= omega * |target - pos| when approaching target, so
            // step commands from rest never overshoot for any positive dt.
            if (clamped_delta_d > 0.0) {
                const double rem = target_d - next_pos_d;
                if (prev_pos_d <= target_d && rem >= 0.0) {
                    next_vel_d = std::min(max_slew_d, w * rem);
                } else {
                    next_vel_d = max_slew_d;
                }
            } else if (clamped_delta_d < 0.0) {
                const double rem = next_pos_d - target_d;
                if (prev_pos_d >= target_d && rem >= 0.0) {
                    next_vel_d = -std::min(max_slew_d, w * rem);
                } else {
                    next_vel_d = -max_slew_d;
                }
            }
        }

        // Enforce hard mechanical travel limits.
        if (next_pos_d <= min_d) {
            next_pos_d = min_d;
            if (next_vel_d < 0.0) {
                next_vel_d = 0.0;
            }
        } else if (next_pos_d >= max_d) {
            next_pos_d = max_d;
            if (next_vel_d > 0.0) {
                next_vel_d = 0.0;
            }
        }

        // Clean settle snap to avoid endless sub-millidegree creep.
        if (std::fabs(next_pos_d - target_d) < 1e-4 && std::fabs(next_vel_d) < 1e-3) {
            next_pos_d = target_d;
            next_vel_d = 0.0;
        }

        const double bounded_vel_d = std::max(-max_slew_d, std::min(next_vel_d, max_slew_d));
        pos_ = clamp_float(static_cast<float>(next_pos_d), min_deg_, max_deg_, pos_);
        vel_ = clamp_float(static_cast<float>(bounded_vel_d), -max_slew_, max_slew_, 0.0f);
        return pos_;
    }

    float position_deg() const noexcept { return pos_; }
    float velocity_deg_per_sec() const noexcept { return vel_; }
    float target_deg() const noexcept { return target_; }
    float min_deg() const noexcept { return min_deg_; }
    float max_deg() const noexcept { return max_deg_; }
    float natural_freq_rad_s() const noexcept { return omega_; }
    float max_slew_deg_per_sec() const noexcept { return max_slew_; }

private:
    static float clamp_limit_deg(float value) noexcept {
        return std::max(-kMaxServoLimitDeg, std::min(value, kMaxServoLimitDeg));
    }

    static float sanitize_min_deg(float min_deg, float max_deg) noexcept {
        if (std::isfinite(min_deg) && std::isfinite(max_deg)) {
            return std::min(clamp_limit_deg(min_deg), clamp_limit_deg(max_deg));
        }
        if (std::isfinite(min_deg)) {
            return std::min(clamp_limit_deg(min_deg), 0.0f);
        }
        if (std::isfinite(max_deg)) {
            return std::min(0.0f, clamp_limit_deg(max_deg));
        }
        return 0.0f;
    }

    static float sanitize_max_deg(float min_deg, float max_deg) noexcept {
        if (std::isfinite(min_deg) && std::isfinite(max_deg)) {
            return std::max(clamp_limit_deg(min_deg), clamp_limit_deg(max_deg));
        }
        if (std::isfinite(max_deg)) {
            return std::max(0.0f, clamp_limit_deg(max_deg));
        }
        if (std::isfinite(min_deg)) {
            return std::max(clamp_limit_deg(min_deg), 0.0f);
        }
        return 0.0f;
    }

    static float sanitize_positive(float value, float lo, float hi, float fallback) noexcept {
        if (!std::isfinite(value)) {
            return fallback;
        }
        return std::max(lo, std::min(value, hi));
    }

    float min_deg_;
    float max_deg_;
    float omega_;
    float max_slew_;
    float pos_;
    float vel_;
    float target_;
};

// Critically-damped, slew-clamped 2-DOF pan/tilt head motion controller.
class HeadMotionController {
public:
    HeadMotionController(
        float pan_natural_freq_rad_s = kDefaultPanNaturalFreqRadS,
        float tilt_natural_freq_rad_s = kDefaultTiltNaturalFreqRadS,
        float pan_max_slew_deg_per_sec = kDefaultPanMaxSlewDegPerSec,
        float tilt_max_slew_deg_per_sec = kDefaultTiltMaxSlewDegPerSec
    ) noexcept
        : pan_(kPanMinDeg,
               kPanMaxDeg,
               pan_natural_freq_rad_s,
               pan_max_slew_deg_per_sec,
               0.0f,
               kDefaultPanNaturalFreqRadS,
               kDefaultPanMaxSlewDegPerSec),
          tilt_(kTiltMinDeg,
                kTiltMaxDeg,
                tilt_natural_freq_rad_s,
                tilt_max_slew_deg_per_sec,
                0.0f,
                kDefaultTiltNaturalFreqRadS,
                kDefaultTiltMaxSlewDegPerSec) {}

    void set_target(float pan_deg, float tilt_deg) noexcept {
        pan_.set_target(pan_deg);
        tilt_.set_target(tilt_deg);
    }

    void reset(float pan_deg = 0.0f, float tilt_deg = 0.0f) noexcept {
        pan_.reset(pan_deg);
        tilt_.reset(tilt_deg);
    }

    void update(float dt_sec) noexcept {
        pan_.update(dt_sec);
        tilt_.update(dt_sec);
    }

    float pan_deg() const noexcept { return pan_.position_deg(); }
    float tilt_deg() const noexcept { return tilt_.position_deg(); }
    float pan_target_deg() const noexcept { return pan_.target_deg(); }
    float tilt_target_deg() const noexcept { return tilt_.target_deg(); }
    float pan_vel_deg_per_sec() const noexcept { return pan_.velocity_deg_per_sec(); }
    float tilt_vel_deg_per_sec() const noexcept { return tilt_.velocity_deg_per_sec(); }
    float pan_natural_freq_rad_s() const noexcept { return pan_.natural_freq_rad_s(); }
    float tilt_natural_freq_rad_s() const noexcept { return tilt_.natural_freq_rad_s(); }
    float pan_max_slew_deg_per_sec() const noexcept { return pan_.max_slew_deg_per_sec(); }
    float tilt_max_slew_deg_per_sec() const noexcept { return tilt_.max_slew_deg_per_sec(); }

private:
    SmoothServoAxis pan_;
    SmoothServoAxis tilt_;
};

struct EyeRenderState {
    EyeState state = EyeState::IDLE;
    float eyelid_openness = 1.0f;   // 0.0 = fully closed, 1.0 = fully open
    float upper_lid_ratio = 0.0f;   // 0.0 = raised, 1.0 = covering full eye
    float lower_lid_ratio = 0.0f;   // 0.0 = flat, up to ~0.35 for happy/speaking cheek lift
    float pupil_x = 0.0f;           // normalized [-1.0 (left), +1.0 (right)]
    float pupil_y = 0.0f;           // normalized [-1.0 (down), +1.0 (up)]
    float pupil_scale = 1.0f;       // multiplier ~[0.75, 1.25]
    float brow_tilt_deg = 0.0f;     // expressive brow tilt in degrees
    bool blinking = false;
};

// Expressive eye state machine with natural blink timing, smooth pupil
// look-target tracking, and eyelid interpolation across all 6 Rocky states.
class EyeAnimator {
public:
    explicit EyeAnimator(std::uint32_t rng_seed = 0x524F434BU) noexcept
        : rng_state_(rng_seed == 0U ? 0x524F434BU : rng_seed) {
        next_blink_interval_sec_ = sample_blink_interval();
    }

    void set_state(EyeState new_state) noexcept {
        const EyeState safe_state = sanitize_eye_state(new_state);
        if (state_ != safe_state) {
            state_ = safe_state;
            state_elapsed_sec_ = 0.0;
            if (state_ == EyeState::SLEEPING) {
                blinking_ = false;
                blink_elapsed_sec_ = 0.0f;
                blink_closure_ = 0.0f;
            }
        }
    }

    EyeState state() const noexcept { return state_; }

    void set_pupil_target(float x_norm, float y_norm) noexcept {
        pupil_target_x_ = clamp_float(x_norm, -1.0f, 1.0f);
        pupil_target_y_ = clamp_float(y_norm, -1.0f, 1.0f);
    }

    // Convenience mapping from head pan/tilt targets into normalized eye gaze.
    void set_look_target_from_angles(float pan_deg, float tilt_deg) noexcept {
        const float norm_x = clamp_float(pan_deg / kPanMaxDeg, -1.0f, 1.0f);
        const float tilt_span = (tilt_deg >= 0.0f) ? kTiltMaxDeg : -kTiltMinDeg;
        const float norm_y = clamp_float(tilt_deg / tilt_span, -1.0f, 1.0f);
        set_pupil_target(norm_x, norm_y);
    }

    void trigger_blink() noexcept {
        if (state_ != EyeState::SLEEPING && !blinking_) {
            blinking_ = true;
            blink_elapsed_sec_ = 0.0f;
            blink_timer_sec_ = 0.0f;
        }
    }

    EyeRenderState update(float dt_sec) noexcept {
        if (!std::isfinite(dt_sec) || dt_sec <= 0.0f) {
            return snapshot();
        }

        state_elapsed_sec_ += static_cast<double>(dt_sec);

        // 1. State-driven target facial parameters.
        float target_base_openness = 1.0f;
        float target_lower_lid = 0.0f;
        float target_pupil_scale = 1.0f;
        float target_brow_tilt = 0.0f;
        float gaze_x = pupil_target_x_;
        float gaze_y = pupil_target_y_;

        switch (state_) {
            case EyeState::IDLE:
                target_base_openness = 1.0f;
                target_lower_lid = 0.04f;
                target_pupil_scale = 1.0f;
                target_brow_tilt = 0.0f;
                break;

            case EyeState::LISTENING:
                target_base_openness = 1.0f;
                target_lower_lid = 0.08f;
                target_pupil_scale = 1.12f;
                target_brow_tilt = 4.0f;
                break;

            case EyeState::THINKING:
                target_base_openness = 0.78f;
                target_lower_lid = 0.10f;
                target_pupil_scale = 0.94f;
                target_brow_tilt = -6.0f;
                // Gentle contemplative upward-sideways eye drift.
                gaze_x = clamp_float(
                    pupil_target_x_ + (0.28f * static_cast<float>(std::sin(state_elapsed_sec_ * 1.4))),
                    -1.0f,
                    1.0f
                );
                gaze_y = clamp_float(
                    pupil_target_y_ + 0.30f + (0.08f * static_cast<float>(std::cos(state_elapsed_sec_ * 2.1))),
                    -1.0f,
                    1.0f
                );
                break;

            case EyeState::SPEAKING:
                target_base_openness = 0.96f;
                // Subtle animated cheek-lift cadence synced to speech energy.
                target_lower_lid =
                    0.14f + (0.08f * (0.5f + (0.5f * static_cast<float>(std::sin(state_elapsed_sec_ * 9.0)))));
                target_pupil_scale = 1.06f;
                target_brow_tilt = 3.0f * static_cast<float>(std::sin(state_elapsed_sec_ * 4.0));
                break;

            case EyeState::SLEEPING:
                target_base_openness = 0.0f;
                target_lower_lid = 0.0f;
                target_pupil_scale = 0.85f;
                target_brow_tilt = 0.0f;
                gaze_x = 0.0f;
                gaze_y = -0.2f;
                break;

            case EyeState::CURIOUS:
                target_base_openness = 1.0f;
                target_lower_lid = 0.06f;
                target_pupil_scale = 1.18f;
                target_brow_tilt = 12.0f;
                break;

            default:
                target_base_openness = 1.0f;
                target_lower_lid = 0.04f;
                target_pupil_scale = 1.0f;
                target_brow_tilt = 0.0f;
                break;
        }

        // 2. Smooth exponential interpolation for eyelids, pupils, and brows.
        // Pupils dart quickly (~18 rad/s) so eye saccades lead head servo motion.
        const float lid_alpha = 1.0f - std::exp(-10.0f * dt_sec);
        const float pupil_alpha = 1.0f - std::exp(-18.0f * dt_sec);
        const float brow_alpha = 1.0f - std::exp(-12.0f * dt_sec);

        base_openness_ += (target_base_openness - base_openness_) * lid_alpha;
        if (std::fabs(base_openness_ - target_base_openness) < 1e-4f) {
            base_openness_ = target_base_openness;
        }
        lower_lid_ratio_ += (target_lower_lid - lower_lid_ratio_) * lid_alpha;
        pupil_scale_ += (target_pupil_scale - pupil_scale_) * lid_alpha;
        brow_tilt_deg_ += (target_brow_tilt - brow_tilt_deg_) * brow_alpha;

        pupil_x_ += (gaze_x - pupil_x_) * pupil_alpha;
        pupil_y_ += (gaze_y - pupil_y_) * pupil_alpha;

        // 3. Natural blink timing (suppressed while SLEEPING).
        update_blink(dt_sec);

        return snapshot();
    }

    EyeRenderState snapshot() const noexcept {
        EyeRenderState out;
        out.state = state_;
        const float effective_open =
            clamp_float(base_openness_ * (1.0f - blink_closure_), 0.0f, 1.0f);
        out.eyelid_openness = effective_open;
        out.upper_lid_ratio = clamp_float(1.0f - effective_open, 0.0f, 1.0f);
        out.lower_lid_ratio = clamp_float(lower_lid_ratio_ * effective_open, 0.0f, 0.35f);
        out.pupil_x = clamp_float(pupil_x_, -1.0f, 1.0f);
        out.pupil_y = clamp_float(pupil_y_, -1.0f, 1.0f);
        out.pupil_scale = clamp_float(pupil_scale_, 0.70f, 1.30f);
        out.brow_tilt_deg = clamp_float(brow_tilt_deg_, -20.0f, 20.0f);
        out.blinking = blinking_;
        return out;
    }

private:
    static constexpr float kBlinkCloseSec = 0.07f;
    static constexpr float kBlinkHoldSec = 0.03f;
    static constexpr float kBlinkOpenSec = 0.10f;
    static constexpr float kBlinkTotalSec = kBlinkCloseSec + kBlinkHoldSec + kBlinkOpenSec;

    float sample_blink_interval() noexcept {
        // Lightweight xorshift32 PRNG (deterministic, zero heap/std::random overhead).
        std::uint32_t x = rng_state_;
        x ^= x << 13U;
        x ^= x >> 17U;
        x ^= x << 5U;
        rng_state_ = x;
        const float unit = static_cast<float>(x & 0xFFFFU) / 65535.0f;
        return 2.5f + (unit * 3.0f);  // [2.5, 5.5] seconds between natural blinks
    }

    void update_blink(float dt_sec) noexcept {
        if (state_ == EyeState::SLEEPING) {
            blinking_ = false;
            blink_closure_ = 0.0f;
            blink_elapsed_sec_ = 0.0f;
            blink_timer_sec_ = 0.0f;
            return;
        }

        if (!blinking_) {
            blink_closure_ = 0.0f;
            blink_timer_sec_ += dt_sec;
            const float cadence_scale = (state_ == EyeState::THINKING) ? 1.35f : 1.0f;
            if (blink_timer_sec_ >= (next_blink_interval_sec_ * cadence_scale)) {
                blinking_ = true;
                blink_elapsed_sec_ = 0.0f;
                blink_timer_sec_ = 0.0f;
                next_blink_interval_sec_ = sample_blink_interval();
            }
            return;
        }

        blink_elapsed_sec_ += dt_sec;
        if (blink_elapsed_sec_ < kBlinkCloseSec) {
            blink_closure_ = blink_elapsed_sec_ / kBlinkCloseSec;
        } else if (blink_elapsed_sec_ < (kBlinkCloseSec + kBlinkHoldSec)) {
            blink_closure_ = 1.0f;
        } else if (blink_elapsed_sec_ < kBlinkTotalSec) {
            const float open_t = (blink_elapsed_sec_ - (kBlinkCloseSec + kBlinkHoldSec)) /
                                 kBlinkOpenSec;
            blink_closure_ = 1.0f - open_t;
        } else {
            blinking_ = false;
            blink_closure_ = 0.0f;
            blink_elapsed_sec_ = 0.0f;
        }
    }

    std::uint32_t rng_state_;
    EyeState state_ = EyeState::IDLE;
    double state_elapsed_sec_ = 0.0;

    float base_openness_ = 1.0f;
    float lower_lid_ratio_ = 0.0f;
    float pupil_x_ = 0.0f;
    float pupil_y_ = 0.0f;
    float pupil_target_x_ = 0.0f;
    float pupil_target_y_ = 0.0f;
    float pupil_scale_ = 1.0f;
    float brow_tilt_deg_ = 0.0f;

    bool blinking_ = false;
    float blink_closure_ = 0.0f;
    float blink_elapsed_sec_ = 0.0f;
    float blink_timer_sec_ = 0.0f;
    float next_blink_interval_sec_ = 3.2f;
};

struct RockyFrame {
    float pan_deg = 0.0f;
    float tilt_deg = 0.0f;
    float pan_vel_deg_per_sec = 0.0f;
    float tilt_vel_deg_per_sec = 0.0f;
    std::uint16_t pan_pwm_us = kServoPwmCenterUs;
    std::uint16_t tilt_pwm_us = kServoPwmCenterUs;
    EyeRenderState eyes{};
};

// Integrated Rocky head controller tying smooth pan/tilt kinematics with
// expressive eye animation (eye saccade leads head turn).
class RockyHeadController {
public:
    explicit RockyHeadController(std::uint32_t rng_seed = 0x524F434BU) noexcept
        : motion_(), eyes_(rng_seed) {}

    void set_pose_target(float pan_deg, float tilt_deg) noexcept {
        motion_.set_target(pan_deg, tilt_deg);
        eyes_.set_look_target_from_angles(motion_.pan_target_deg(), motion_.tilt_target_deg());
    }

    void set_state(EyeState state) noexcept {
        eyes_.set_state(state);
    }

    void look_left(float angle_deg = -45.0f) noexcept {
        if (eyes_.state() == EyeState::SLEEPING) {
            return;
        }
        const float target = std::isfinite(angle_deg) ? -std::fabs(angle_deg) : 0.0f;
        set_state(EyeState::CURIOUS);
        set_pose_target(target, 0.0f);
    }

    void look_right(float angle_deg = 45.0f) noexcept {
        if (eyes_.state() == EyeState::SLEEPING) {
            return;
        }
        const float target = std::isfinite(angle_deg) ? std::fabs(angle_deg) : 0.0f;
        set_state(EyeState::CURIOUS);
        set_pose_target(target, 0.0f);
    }

    void look_up(float angle_deg = 25.0f) noexcept {
        if (eyes_.state() == EyeState::SLEEPING) {
            return;
        }
        const float target = std::isfinite(angle_deg) ? std::fabs(angle_deg) : 0.0f;
        set_state(EyeState::CURIOUS);
        set_pose_target(0.0f, target);
    }

    void look_down(float angle_deg = -20.0f) noexcept {
        if (eyes_.state() == EyeState::SLEEPING) {
            return;
        }
        const float target = std::isfinite(angle_deg) ? -std::fabs(angle_deg) : 0.0f;
        set_state(EyeState::CURIOUS);
        set_pose_target(0.0f, target);
    }

    void center() noexcept {
        if (eyes_.state() == EyeState::SLEEPING) {
            return;
        }
        set_state(EyeState::IDLE);
        set_pose_target(0.0f, 0.0f);
    }

    void go_to_sleep() noexcept {
        set_state(EyeState::SLEEPING);
        motion_.set_target(kSleepPanDeg, kSleepTiltDeg);
        eyes_.set_pupil_target(0.0f, -0.2f);
    }

    void wake_up() noexcept {
        set_state(EyeState::IDLE);
        set_pose_target(0.0f, 0.0f);
        eyes_.trigger_blink();
    }

    RockyFrame update(float dt_sec) noexcept {
        motion_.update(dt_sec);
        const EyeRenderState eye_frame = eyes_.update(dt_sec);
        RockyFrame frame;
        frame.pan_deg = motion_.pan_deg();
        frame.tilt_deg = motion_.tilt_deg();
        frame.pan_vel_deg_per_sec = motion_.pan_vel_deg_per_sec();
        frame.tilt_vel_deg_per_sec = motion_.tilt_vel_deg_per_sec();
        frame.pan_pwm_us = angle_to_pwm_us(frame.pan_deg);
        frame.tilt_pwm_us = angle_to_pwm_us(frame.tilt_deg);
        frame.eyes = eye_frame;
        return frame;
    }

    const HeadMotionController& motion() const noexcept { return motion_; }
    const EyeAnimator& eyes() const noexcept { return eyes_; }

private:
    HeadMotionController motion_;
    EyeAnimator eyes_;
};

}  // namespace rocky

#endif  // ROCKY_DESK_FIRMWARE_ROCKY_EYES_H_
