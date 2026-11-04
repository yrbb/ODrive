#ifndef ODRIVE_HALL_AB_HPP
#define ODRIVE_HALL_AB_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

// Hardware-independent electrical-angle reference for the M0 bench prototype.
namespace hall_ab {
constexpr float pi = 3.14159265358979323846f;
constexpr float tau = 2.0f * pi;

inline float wrap(float x) {
    return x - tau * std::floor((x + pi) / tau);
}

inline int delta16(uint16_t current, uint16_t previous) {
    uint16_t difference = static_cast<uint16_t>(current - previous);
    return difference <= 0x7fff ? difference : static_cast<int>(difference) - 0x10000;
}

inline int decode(uint8_t state) {
    constexpr int table[8] = {-1, 0, 2, 1, 4, 5, 3, -1};
    return state < 8 ? table[state] : -1;
}

inline int hall_step(int from, int to) {
    int d = (to - from + 6) % 6;
    return d == 0 ? 0 : d == 1 ? 1 : d == 5 ? -1 : 2;
}

struct Calibration {
    // Boundary i separates decoded Hall states i-1 and i. Angles are in the
    // motor's positive electrical frame, not the AB count direction.
    std::array<float, 6> forward{};
    std::array<float, 6> reverse{};
    int32_t hall_direction = 0;
    int32_t cpr = 0;
    int32_t pole_pairs = 0;
    int32_t ab_direction = 0;
    uint8_t polarity = 0;
    float max_deviation = 0.0f;
    bool calibrated = false;

    float boundary(int i) const {
        return wrap(forward[i] + 0.5f * wrap(reverse[i] - forward[i]));
    }
    float width(int state) const {
        return hall_direction * wrap(boundary((state + 1) % 6) - boundary(state));
    }
    float center(int state) const {
        return wrap(boundary(state) + 0.5f * hall_direction * width(state));
    }
    bool valid() const {
        if (!calibrated || cpr <= 0 || pole_pairs <= 0 ||
            (ab_direction != 1 && ab_direction != -1) ||
            (hall_direction != 1 && hall_direction != -1) || polarity > 7 ||
            !(std::isfinite(max_deviation) && max_deviation >= 0.0f)) return false;
        float total = 0.0f;
        for (int i = 0; i < 6; ++i) {
            if (!std::isfinite(forward[i]) || !std::isfinite(reverse[i]) ||
                std::abs(wrap(forward[i] - reverse[i])) > pi / 6.0f) return false;
            float w = width(i);
            if (!(w >= pi / 6.0f && w <= pi / 2.0f)) return false;
            total += w;
        }
        return std::abs(total - tau) < 0.01f;
    }
    // The table itself is immutable between calibration publications. Cheap
    // per-cycle metadata checks are separate from the full geometric check.
    bool metadata_matches(int counts, int poles, int direction, uint8_t pol) const {
        return calibrated && cpr == counts && pole_pairs == poles &&
            ab_direction == direction && polarity == pol;
    }
    bool matches(int counts, int poles, int direction, uint8_t pol) const {
        return metadata_matches(counts, poles, direction, pol) && valid();
    }
};

struct EdgeMean {
    uint32_t count = 0;
    float mean = 0.0f;
    float max_deviation = 0.0f;
    float reference = 0.0f;
    float mean_offset = 0.0f;
    float min_offset = 0.0f;
    float max_offset = 0.0f;
    void add(float angle) {
        if (!count) {
            reference = mean = wrap(angle);
        } else {
            // A fixed circular anchor retains the extrema of ALL samples.
            // Deviations from a moving mean alone can hide gradual drift.
            float offset = wrap(angle - reference);
            min_offset = std::min(min_offset, offset);
            max_offset = std::max(max_offset, offset);
            mean_offset += (offset - mean_offset) / static_cast<float>(count + 1);
            mean = wrap(reference + mean_offset);
            max_deviation = std::max(max_offset - mean_offset, mean_offset - min_offset);
        }
        ++count;
    }
};

struct Collector {
    std::array<EdgeMean, 6> edges{};
    int last_hall = -1;
    int hall_direction = 0;
    int pending_edge = -1;
    int pending_direction = 0;
    float pending_angle = 0.0f;
    float pending_anchor = 0.0f;
    bool failed = false;
    float previous_phase = 0.0f;
    float expected_counts = 0.0f;
    int64_t actual_counts = 0;

    // Called only in the constant-velocity portion of the calibration scan.
    void sample(int hall, float phase, int delta, int electrical_direction,
                float expected_delta) {
        expected_counts += expected_delta;
        actual_counts += delta;
        if (hall < 0 || hall >= 6 || !std::isfinite(phase)) {
            failed = true;
            return;
        }
        if (last_hall >= 0) {
            int step = hall_step(last_hall, hall);
            if (step == 2) {
                failed = true;
            } else if (step) {
                int direction = step * electrical_direction;
                int edge = step > 0 ? hall : last_hall;
                // The transition occurred between two synchronous samples.
                float angle = wrap(previous_phase + 0.5f * wrap(phase - previous_phase));
                if (pending_edge < 0) {
                    pending_edge = edge;
                    pending_direction = direction;
                    pending_angle = pending_anchor = angle;
                } else if (edge == pending_edge) {
                    // Threshold chatter or small cogging hunting stays on the
                    // same boundary until the rotor advances to the next edge.
                    if (std::abs(wrap(angle - pending_anchor)) > pi / 6.0f) {
                        failed = true;
                    } else {
                        pending_direction = direction;
                        pending_angle = angle;
                    }
                } else {
                    if (direction != pending_direction ||
                        (hall_direction && pending_direction != hall_direction)) {
                        failed = true;
                    } else {
                        hall_direction = pending_direction;
                        edges[pending_edge].add(pending_angle);
                        pending_edge = edge;
                        pending_direction = direction;
                        pending_angle = pending_anchor = angle;
                    }
                }
            }
        }
        last_hall = hall;
        previous_phase = phase;
    }

    bool finish(std::array<float, 6>& result, int min_samples, float max_error,
                float cpr_tolerance, int expected_ab_direction, float& spread) const {
        if (failed || !hall_direction || !(expected_counts > 0.0f) ||
            actual_counts * expected_ab_direction <= 0 ||
            std::abs(static_cast<float>(std::abs(actual_counts)) - expected_counts) >
                cpr_tolerance * expected_counts) return false;
        for (int i = 0; i < 6; ++i) {
            EdgeMean edge = edges[i];
            if (i == pending_edge && pending_direction == hall_direction)
                edge.add(pending_angle);
            if (edge.count < static_cast<uint32_t>(min_samples) ||
                edge.max_deviation > max_error) return false;
            result[i] = edge.mean;
            spread = std::max(spread, edge.max_deviation);
        }
        return true;
    }
};

class Tracker {
public:
    bool ready = false;
    bool locked = false;
    bool failed = false;
    uint32_t edges = 0;
    float phase = 0.0f;
    float correction_velocity = 0.0f;
    float residual = 0.0f;

    // Prepare immutable geometry in thread context, before publishing a new table.
    bool prepare(const Calibration& cal) {
        *this = {};
        if (!cal.valid()) return false;
        for (int i = 0; i < 6; ++i) {
            centers_[i] = cal.center(i);
            half_widths_[i] = 0.5f * cal.width(i);
        }
        prepared_ = true;
        return true;
    }

    // Reacquiring the current Hall sector must not rebuild geometry in the ISR.
    void reset() {
        ready = locked = failed = false;
        edges = 0;
        phase = correction_velocity = residual = 0.0f;
        last_hall_ = -1;
        stable_samples_ = 0;
        remaining_ = 0.0f;
        window_valid_ = false;
        window_steps_ = 0;
        window_target_ = window_displacement_ = 0.0f;
    }

    // AB displacement is in the motor's electrical frame. Position is never
    // reset when correcting the electrical reference.
    bool update(const Calibration& cal, int hall, float displacement, float dt,
                float max_error, float correction_rate, float seed_phase = NAN) {
        correction_velocity = 0.0f;
        if (failed) return false;
        if (hall < 0 || hall >= 6 || !std::isfinite(displacement) ||
            !(std::isfinite(dt) && dt > 0.0f) || !(max_error > 0.0f && max_error < pi / 2.0f) ||
            !(correction_rate > 0.0f && std::isfinite(correction_rate))) {
            failed = true;
            ready = locked = false;
            return false;
        }
        if (!ready) {
            // Require a stable startup state; the chosen seed is for the
            // current sample, so no motion is lost during this waiting period.
            if (hall != last_hall_) stable_samples_ = 0;
            last_hall_ = hall;
            if (++stable_samples_ < 3) return true;
            if (!prepared_) return fail();
            phase = std::isfinite(seed_phase) ? wrap(seed_phase) : centers_[hall];
            ready = true;
            return true;
        }

        // A first startup sample may include counts acquired before sampling
        // began. Once referenced, >90 electrical degrees per frame is outside
        // the single-Hall-edge sampling model and must not alias through wrap.
        if (std::abs(displacement) >= pi / 2.0f) return fail();
        phase = wrap(phase + displacement);
        window_displacement_ += displacement;
        int step = hall_step(last_hall_, hall);
        if (step == 2) return fail();
        if (step) {
            int direction = step * cal.hall_direction;
            int edge = step > 0 ? hall : last_hall_;
            float target = direction > 0 ? cal.forward[edge] : cal.reverse[edge];
            if (window_valid_) {
                window_steps_ += direction;
                if (std::abs(window_steps_) >= 6) {
                    // Compare raw AB travel across a full electrical cycle,
                    // independently of the phase correction below. Otherwise
                    // slow, persistent pulse loss can be masked by Hall slew.
                    float expected = (window_steps_ > 0 ? tau : -tau) + wrap(target - window_target_);
                    float measured = window_displacement_ - 0.5f * displacement;
                    if (std::abs(measured - expected) > max_error) return fail();
                    window_valid_ = false;
                }
            }
            if (!window_valid_) {
                window_valid_ = true;
                window_target_ = target;
                window_displacement_ = 0.5f * displacement;
                window_steps_ = 0;
            }
            residual = wrap(target - wrap(phase - 0.5f * displacement));
            if (std::abs(residual) > max_error || direction * displacement < -0.05f)
                return fail();
            remaining_ = residual;
            ++edges;
            last_hall_ = hall;
        }
        // Detect a stuck Hall state when AB continues to move. This is a
        // plausibility bound, not a guarantee to detect every encoder failure.
        if (std::abs(wrap(phase - centers_[hall])) > half_widths_[hall] + max_error)
            return fail();

        float correction = std::clamp(remaining_, -correction_rate * dt, correction_rate * dt);
        phase = wrap(phase + correction);
        remaining_ -= correction;
        correction_velocity = correction / dt;
        locked = edges >= 2 && std::abs(remaining_) < 0.02f;
        return true;
    }

private:
    bool prepared_ = false;
    std::array<float, 6> centers_{};
    std::array<float, 6> half_widths_{};
    int last_hall_ = -1;
    uint32_t stable_samples_ = 0;
    float remaining_ = 0.0f;
    bool window_valid_ = false;
    int window_steps_ = 0;
    float window_target_ = 0.0f;
    float window_displacement_ = 0.0f;
    bool fail() { failed = true; ready = locked = false; return false; }
};
} // namespace hall_ab
#endif
