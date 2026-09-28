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

// Passive Z diagnostics. Hardware counter snapshots do not reset or alter
// either the AB position or the Hall electrical-angle reference.
struct IndexMonitor {
    volatile uint32_t edges = 0;
    volatile uint32_t count = 0;
    volatile int32_t delta = 0;
    volatile uint32_t timestamp_ms = 0;
    volatile uint8_t hall = 0;

    void sample(uint16_t counter, uint8_t hall_state, uint32_t timestamp) {
        delta = edges ? delta16(counter, static_cast<uint16_t>(count)) : 0;
        count = counter;
        hall = hall_state;
        timestamp_ms = timestamp;
        edges = edges + 1; // publish last; host checks sequence before/after reads
    }
};

struct HallTrace {
    static constexpr uint32_t capacity = 1024;
    std::array<uint32_t, capacity> samples{};
    volatile uint32_t size = 0;
    int last_hall = -1;
    void sample(uint16_t counter, uint8_t hall) {
        if (last_hall >= 0 && last_hall != hall && size < capacity) {
            samples[size] = (static_cast<uint32_t>(counter) << 8) | hall;
            size = size + 1;
        }
        last_hall = hall;
    }
};

inline int decode(uint8_t state) {
    constexpr int table[8] = {-1, 0, 2, 1, 4, 5, 3, -1};
    return state < 8 ? table[state] : -1;
}

inline int hall_step(int from, int to) {
    int d = (to - from + 6) % 6;
    return d == 0 ? 0 : d == 1 ? 1 : d == 5 ? -1 : 2;
}

// A direction-independent ellipse correction, referenced to the first passive Z.
// Coefficients are fitted off-device; never perform trigonometry in the ISR.
struct Compensation {
    bool enabled = false;
    float a = 1, b = 0, c = 0, d = 1;
    bool valid() const {
        float det = a*d-b*c;
        float norm = a*a+b*b+c*c+d*d;
        return std::isfinite(norm) && det > 0.1f && norm/det < 5.0f;
    }
    bool operator==(const Compensation& x) const {
        return enabled == x.enabled && a == x.a && b == x.b && c == x.c && d == x.d;
    }
};
struct CorrectionLut {
    static constexpr int size = 256;
    std::array<float, size+1> values{};
    void build(const Compensation& m) {
        float rotation = std::atan2(m.c-m.b, m.a+m.d);
        for (int i=0; i<size; ++i) {
            float angle = tau*i/size;
            float x=std::cos(angle), y=std::sin(angle);
            values[i] = wrap(std::atan2(m.c*x+m.d*y, m.a*x+m.b*y)-angle-rotation);
        }
        values[size]=values[0];
    }
    float correction(float counts, int cpr, float* slope=nullptr) const {
        float u=counts/cpr;
        u=(u-std::floor(u))*size;
        int i=std::min(static_cast<int>(u),size-1);
        float diff=values[i+1]-values[i];
        if (slope) *slope=1.0f+diff*size/tau;
        return values[i]+diff*(u-i);
    }
};
struct PassiveReference {
    bool valid=false, failed=false;
    int relative=0, since_z=0;
    uint32_t sequence=0;
    bool update(uint16_t count, int delta, uint32_t edges, uint16_t z, int cpr) {
        if (failed || cpr<=0) return false;
        if (valid) {
            relative=(relative+delta)%cpr;
            if (relative<0) relative+=cpr;
            since_z+=delta;
        }
        if (edges!=sequence) {
            int from_z=delta16(count,z);
            if (valid) {
                int error=(relative-from_z)%cpr;
                if(error>cpr/2) error-=cpr;
                if(error<-cpr/2) error+=cpr;
                if(std::abs(error)>8) { failed=true; return false; }
            } else {
                relative=(from_z%cpr+cpr)%cpr;
                valid=true;
            }
            since_z=from_z;
            sequence=edges;
        }
        if (valid && std::abs(since_z)>3*cpr/2) { failed=true; return false; }
        return true;
    }
};

struct Calibration {
    Compensation compensation;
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

// Continuous user position and velocity feedback in corrected count units.
struct Feedback {
    float position_counts=0, velocity_counts=0, position_delta=0;
    bool update(int32_t count, int delta, float raw_position, float raw_velocity,
                float raw_position_delta, float correction, int cpr, bool referenced,
                float dt, float kp, float ki) {
        float correction_counts=correction*cpr/tau;
        if (!started_) {
            if (!referenced) return false; // unchanged legacy/raw startup path
            started_=referenced_=true;
            anchor_=correction_counts;
            // Preserve the already-published coordinate and velocity at first Z.
            error_=raw_position-static_cast<float>(count);
            position_counts=raw_position;
            velocity_counts=raw_velocity;
            position_delta=raw_position_delta;
            return true;
        }
        // Clearing an encoder fault can lose the Z reference. Keep the last
        // position bias while unreferenced, then anchor the new Z continuously.
        if (referenced && !referenced_) anchor_=correction_counts-bias_;
        float bias=referenced ? correction_counts-anchor_ : bias_;
        float displacement=delta+(bias-bias_);
        float previous_error=error_;
        // PLL operates on a small tracking error, not an ever-growing float
        // count accumulator. Velocity retains precision after many turns.
        error_+=dt*velocity_counts-displacement;
        float innovation=-error_;
        error_+=dt*kp*innovation;
        velocity_counts+=dt*ki*innovation;
        if (std::abs(velocity_counts)<.5f*dt*ki) velocity_counts=0;
        position_counts=static_cast<float>(count)+bias+error_;
        position_delta=displacement+error_-previous_error;
        bias_=bias;
        referenced_=referenced;
        return true;
    }
private:
    bool started_=false, referenced_=false;
    float anchor_=0, bias_=0, error_=0;
};

// Prepared outside the control IRQ when loading/publishing a calibration.
struct Geometry {
    bool valid=false;
    std::array<float,6> centers{}, half_widths{};
    void build(const Calibration& cal) {
        valid=cal.valid();
        if (!valid) return;
        for(int i=0;i<6;++i) { centers[i]=cal.center(i); half_widths[i]=.5f*cal.width(i); }
    }
};

// Coarse Hall PLL before the first Z. AB still supplies user position feedback,
// but its nonlinear angle cannot be used for commutation until referenced.
struct HallStartup {
    bool ready=false;
    int last=-1, stable=0;
    float phase=0, velocity=0, travel=0;
    bool update(const Calibration& cal, int hall, float raw_displacement, float dt, const Geometry* geometry=nullptr) {
        if (hall<0 || hall>=6) return false;
        if (!ready) {
            if(hall!=last) stable=0;
            last=hall;
            if(++stable>=3) { phase=geometry ? geometry->centers[hall] : cal.center(hall); ready=true; }
            return true;
        }
        int step=hall_step(last,hall);
        if(step==2) return false;
        travel+=raw_displacement;
        if(step) travel=0;
        if(std::abs(travel)>pi) return false;
        last=hall;
        phase=wrap(phase+dt*velocity);
        float error=wrap((geometry ? geometry->centers[hall] : cal.center(hall))-phase);
        float half=geometry ? geometry->half_widths[hall] : cal.width(hall)*0.5f;
        error=error>half ? error-half : error<-half ? error+half : 0.0f;
        phase=wrap(phase+dt*200.0f*error);
        velocity+=dt*10000.0f*error;
        return true;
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
                if (hall_direction && direction != hall_direction) failed = true;
                hall_direction = direction;
                int edge = step > 0 ? hall : last_hall;
                // The transition occurred between two synchronous samples.
                edges[edge].add(wrap(previous_phase + 0.5f * wrap(phase - previous_phase)));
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
            if (edges[i].count < static_cast<uint32_t>(min_samples) ||
                edges[i].max_deviation > max_error) return false;
            result[i] = edges[i].mean;
            spread = std::max(spread, edges[i].max_deviation);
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

    // AB displacement is in the motor's electrical frame. Position is never
    // reset when correcting the electrical reference.
    bool update(const Calibration& cal, int hall, float displacement, float dt,
                float max_error, float correction_rate, float seed_phase = NAN,
                const Geometry* geometry = nullptr) {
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
            if (geometry) {
                if (!geometry->valid) return fail();
                centers_ = geometry->centers;
                half_widths_ = geometry->half_widths;
            } else {
                if (!cal.valid()) return fail();
                for (int i = 0; i < 6; ++i) {
                    centers_[i] = cal.center(i);
                    half_widths_[i] = 0.5f * cal.width(i);
                }
            }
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
