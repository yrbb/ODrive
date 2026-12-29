#pragma once

#include <cmath>
#include <cstdint>

// Capture and startup math are independent of the STM32 peripheral layer.
namespace pwm_phase {

inline float wrap(float value, float period) {
    value = std::fmod(value, period);
    return value < 0.0f ? value + period : value;
}

inline float difference(float value, float period) {
    return wrap(value + period * 0.5f, period) - period * 0.5f;
}

struct Frame {
    uint32_t period = 0;
    uint32_t high = 0;
    uint32_t timestamp = 0; // Beginning of the encoded PWM frame, not its end.
    uint16_t count = 0;    // AB counter paired with the beginning of the frame.
    uint32_t sequence = 0;
};

class Capture {
public:
    void edge(bool high, uint32_t timestamp, uint16_t count) {
        if (high) {
            if (have_rise_ && have_fall_) {
                frame_.period = timestamp - rise_;
                frame_.high = high_;
                frame_.timestamp = rise_;
                frame_.count = rise_count_;
                frame_.sequence = frame_.sequence + 1;
            }
            rise_ = timestamp;
            rise_count_ = count;
            have_rise_ = true;
            have_fall_ = false;
        } else if (have_rise_ && !have_fall_) {
            high_ = timestamp - rise_;
            have_fall_ = true;
        }
    }

    void invalidate() {
        have_rise_ = have_fall_ = false;
        frame_.period = frame_.high = 0;
        frame_.sequence = frame_.sequence + 1;
    }

    void reset() {
        frame_.sequence = 0;
        have_rise_ = have_fall_ = false;
    }

    // The caller masks interrupts while copying the published frame.
    Frame snapshot() const {
        return {frame_.period, frame_.high, frame_.timestamp,
                frame_.count, frame_.sequence};
    }

private:
    volatile Frame frame_{};
    uint32_t rise_ = 0;
    uint32_t high_ = 0;
    uint16_t rise_count_ = 0;
    bool have_rise_ = false;
    bool have_fall_ = false;
};

struct Mapping {
    int32_t counts = 1024;
    float duty_min = 0.02f;
    float duty_max = 0.98f;
    int32_t direction = -1;
    float offset = 0.0f; // Count relative to the saved AB calibration reference.

    bool valid(int32_t cpr, int32_t pole_pairs) const {
        const bool valid_period = (counts == cpr) ||
                                  (cpr % pole_pairs == 0 && counts == cpr / pole_pairs);
        return counts > 0 && cpr > 0 && pole_pairs > 0 && valid_period &&
               (direction == -1 || direction == 1) &&
               std::isfinite(duty_min) && std::isfinite(duty_max) &&
               duty_min >= 0.0f && duty_max <= 1.0f &&
               duty_max - duty_min > 0.5f && std::isfinite(offset) &&
               offset >= 0.0f && offset < static_cast<float>(counts);
    }

    bool decode(float duty, float* count) const {
        // Measured endpoint jitter/nonlinearity can straddle the fitted wrap.
        // Extrapolate and wrap there; clamping would bias the startup phase.
        if (!std::isfinite(duty) || duty < duty_min - 0.01f ||
            duty > duty_max + 0.01f) {
            return false;
        }
        float fraction = (duty - duty_min) / (duty_max - duty_min);
        *count = wrap(offset + static_cast<float>(direction * counts) * fraction,
                      static_cast<float>(counts));
        return true;
    }
};

inline bool valid_frame(const Frame& frame, uint32_t clock_hz) {
    return frame.sequence && frame.period >= clock_hz / 2000 &&
           frame.period <= clock_hz / 500 && frame.high > 0 &&
           frame.high < frame.period;
}

inline bool fresh(uint32_t now, uint32_t timestamp, uint32_t timeout) {
    // Unsigned subtraction also handles timer rollover.
    return now - timestamp <= timeout;
}

class Startup {
public:
    void reset() { samples_ = 0; }

    bool feed(float phase_count, int32_t capture_count, int32_t period, float max_error = 12.0f) {
        float anchor = difference(phase_count - static_cast<float>(capture_count % period),
                                  static_cast<float>(period));
        if (!samples_) {
            anchor_ = anchor;
            samples_ = 1;
        } else {
            float error = difference(anchor - anchor_, static_cast<float>(period));
            if (std::abs(error) > max_error) {
                reset();
                return false;
            }
            ++samples_;
            anchor_ += error / static_cast<float>(samples_);
        }
        return samples_ >= 16;
    }

    int32_t circular_count(int32_t linear_count, int32_t cpr) const {
        // Preserve the AB linear position; only establish its electrical reference.
        int32_t value = static_cast<int32_t>(std::lround(anchor_));
        value = static_cast<int32_t>((static_cast<int64_t>(linear_count) + value) % cpr);
        return value < 0 ? value + cpr : value;
    }

private:
    uint32_t samples_ = 0;
    float anchor_ = 0.0f;
};

} // namespace pwm_phase
