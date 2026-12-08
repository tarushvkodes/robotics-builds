#pragma once
#ifndef ROCKY_DESK_FIRMWARE_ROCKY_EYES_H_
#define ROCKY_DESK_FIRMWARE_ROCKY_EYES_H_

// Self-contained C++17 expressive eye animator and critically-damped,
// slew-clamped pan/tilt head controller for the Rocky desk companion.
// Zero Arduino-only dependencies: compiles cleanly on ESP32 toolchains and
// host C++17 compilers (`clang++ -std=c++17 -Wall -Wextra -Werror`).

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace rocky {

inline constexpr float kPanMinDeg = -60.0f;
inline constexpr float kPanMaxDeg = 60.0f;
inline constexpr float kTiltMinDeg = -25.0f;
inline constexpr float kTiltMaxDeg = 35.0f;

inline constexpr float kDefaultPanNaturalFreqRadS = 10.0f;
inline constexpr float kDefaultTiltNaturalFreqRadS = 9.0f;
inline constexpr float kDefaultPanMaxSlewDegPerSec = 180.0f;
inline constexpr float kDefaultTiltMaxSlewDegPerSec = 140.0f;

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

inline const char* eye_state_name(EyeState state) noexcept {
    switch (state) {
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

inline float clamp_float(float value, float min_val, float max_val) noexcept {
    if (!std::isfinite(value)) {
        return std::max(min_val, std::min(0.0f, max_val));
    }
    return std::max(min_val, std::min(value, max_val));
}

// Convert a signed joint angle (degrees from center) to an analog hobby-servo
// PWM pulse width in microseconds, safely clamped to [500, 2500] us.
// Standard 180-deg MG90S mapping: 1500 us = 0 deg, ~11.111 us/deg (+/-90 deg -> 500..2500 us).
inline std::uint16_t angle_to_pwm_us(
    float angle_deg,
    float center_us = static_cast<float>(kServoPwmCenterUs),
    float us_per_deg = 1000.0f / 90.0f,
    bool invert = false
) noexcept {
    const float signed_deg = invert ? -angle_deg : angle_deg;
    const float pulse = clamp_float(
        center_us + (signed_deg * us_per_deg),
        static_cast<float>(kServoPwmMinUs),
        static_cast<float>(kServoPwmMaxUs)
    );
    return static_cast<std::uint16_t>(std::lround(pulse));
}

// Single-axis critically-damped (zeta = 1.0) position controller with hard
// velocity/slew clamping and angle-range enforcement.
// Uses the exact analytical critically-damped step so any positive dt is
// unconditionally stable without overshoot from rest.
class SmoothServoAxis {
public:
    SmoothServoAxis(
        float min_deg,
        float max_deg,
        float natural_freq_rad_s,
        float max_slew_deg_per_sec,
        float initial_deg = 0.0f
    ) noexcept
        : min_deg_(min_deg),
          max_deg_(std::max(min_deg, max_deg)),
          omega_(std::max(0.1f, natural_freq_rad_s)),
          max_slew_(std::max(1.0f, max_slew_deg_per_sec)),
          pos_(clamp_float(initial_deg, min_deg_, max_deg_)),
          vel_(0.0f),
          target_(pos_) {}

    void set_target(float target_deg) noexcept {
        target_ = clamp_float(target_deg, min_deg_, max_deg_);
    }

    void reset(float position_deg) noexcept {
        pos_ = clamp_float(position_deg, min_deg_, max_deg_);
        target_ = pos_;
        vel_ = 0.0f;
    }

    float update(float dt_sec) noexcept {
        if (!std::isfinite(dt_sec) || dt_sec <= 0.0f) {
            return pos_;
        }

        const float prev_pos = pos_;
        const float error = prev_pos - target_;

        // Exact critically-damped solution:
        // e(t) = (e0 + (v0 + w*e0)*t) * exp(-w*t)
        // v(t) = (v0 - (v0 + w*e0)*w*t) * exp(-w*t)
        const float exp_term = std::exp(-omega_ * dt_sec);
        const float c2 = vel_ + (omega_ * error);
        const float ideal_error = (error + (c2 * dt_sec)) * exp_term;
        const float ideal_pos = target_ + ideal_error;
        float next_vel = (vel_ - (c2 * omega_ * dt_sec)) * exp_term;

        // Enforce hard slew-rate limit per step to protect micro-servo gears
        // and limit current spikes on the 5V desk rail.
        const float max_step = max_slew_ * dt_sec;
        const float raw_delta = ideal_pos - prev_pos;
        float clamped_delta = raw_delta;
        if (raw_delta > max_step) {
            clamped_delta = max_step;
            next_vel = max_slew_;
        } else if (raw_delta < -max_step) {
            clamped_delta = -max_step;
            next_vel = -max_slew_;
        }

        float next_pos = prev_pos + clamped_delta;

        // Enforce hard mechanical travel limits.
        if (next_pos <= min_deg_) {
            next_pos = min_deg_;
            if (next_vel < 0.0f) {
                next_vel = 0.0f;
            }
        } else if (next_pos >= max_deg_) {
            next_pos = max_deg_;
            if (next_vel > 0.0f) {
                next_vel = 0.0f;
            }
        }

        // Clean settle snap to avoid endless sub-millidegree creep.
        if (std::fabs(next_pos - target_) < 1e-4f && std::fabs(next_vel) < 1e-3f) {
            next_pos = target_;
            next_vel = 0.0f;
        }

        pos_ = next_pos;
        vel_ = clamp_float(next_vel, -max_slew_, max_slew_);
        return pos_;
    }

    float position_deg() const noexcept { return pos_; }
    float velocity_deg_per_sec() const noexcept { return vel_; }
    float target_deg() const noexcept { return target_; }
    float min_deg() const noexcept { return min_deg_; }
    float max_deg() const noexcept { return max_deg_; }
    float max_slew_deg_per_sec() const noexcept { return max_slew_; }

private:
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
        : pan_(kPanMinDeg, kPanMaxDeg, pan_natural_freq_rad_s, pan_max_slew_deg_per_sec, 0.0f),
          tilt_(kTiltMinDeg, kTiltMaxDeg, tilt_natural_freq_rad_s, tilt_max_slew_deg_per_sec,
                0.0f) {}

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
        if (state_ != new_state) {
            state_ = new_state;
            state_elapsed_sec_ = 0.0f;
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

        state_elapsed_sec_ += dt_sec;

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
                    pupil_target_x_ + (0.28f * std::sin(state_elapsed_sec_ * 1.4f)),
                    -1.0f,
                    1.0f
                );
                gaze_y = clamp_float(
                    pupil_target_y_ + 0.30f + (0.08f * std::cos(state_elapsed_sec_ * 2.1f)),
                    -1.0f,
                    1.0f
                );
                break;

            case EyeState::SPEAKING:
                target_base_openness = 0.96f;
                // Subtle animated cheek-lift cadence synced to speech energy.
                target_lower_lid = 0.14f + (0.08f * (0.5f + (0.5f * std::sin(state_elapsed_sec_ * 9.0f))));
                target_pupil_scale = 1.06f;
                target_brow_tilt = 3.0f * std::sin(state_elapsed_sec_ * 4.0f);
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
    float state_elapsed_sec_ = 0.0f;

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
        const float target = -std::fabs(angle_deg);
        set_state(EyeState::CURIOUS);
        set_pose_target(target, 0.0f);
    }

    void look_right(float angle_deg = 45.0f) noexcept {
        const float target = std::fabs(angle_deg);
        set_state(EyeState::CURIOUS);
        set_pose_target(target, 0.0f);
    }

    void look_up(float angle_deg = 25.0f) noexcept {
        const float target = std::fabs(angle_deg);
        set_state(EyeState::CURIOUS);
        set_pose_target(0.0f, target);
    }

    void look_down(float angle_deg = -20.0f) noexcept {
        const float target = -std::fabs(angle_deg);
        set_state(EyeState::CURIOUS);
        set_pose_target(0.0f, target);
    }

    void center() noexcept {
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
