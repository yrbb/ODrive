#include <doctest.h>
#include "hall_ab.hpp"
#include <limits>

namespace {
hall_ab::Calibration calibration(int hall_direction = 1, int ab_direction = 1, int cpr = 4096) {
    hall_ab::Calibration c;
    c.hall_direction = hall_direction;
    c.ab_direction = ab_direction;
    c.cpr = cpr;
    c.pole_pairs = 20;
    c.calibrated = true;
    for (int i = 0; i < 6; ++i)
        c.forward[i] = c.reverse[i] = hall_ab::wrap(hall_direction * i * hall_ab::tau / 6.0f);
    return c;
}
int hall_at(double phase, int hall_direction) {
    // Independent double-precision plant: long high-speed trajectories must
    // not manufacture an illegal Hall state through float modulo roundoff.
    const double tau = 2.0 * std::acos(-1.0);
    double circle = std::fmod(hall_direction * phase, tau);
    if (circle < 0) circle += tau;
    return std::min(5, static_cast<int>(std::floor(circle * 6.0 / tau)));
}
}

TEST_CASE("hall_ab: TIM2 low-word wrap is bidirectional") {
    CHECK(hall_ab::delta16(0, 65535) == 1);
    CHECK(hall_ab::delta16(65535, 0) == -1);
    CHECK(hall_ab::delta16(3, 65530) == 9);
    CHECK(hall_ab::delta16(65530, 3) == -9);
    CHECK(hall_ab::delta16(32768, 32767) == 1);
    CHECK(hall_ab::delta16(32767, 32768) == -1);
}

TEST_CASE("hall_ab: calibration binds CPR, poles, direction and polarity") {
    auto c = calibration();
    REQUIRE(c.valid());
    CHECK(c.matches(4096, 20, 1, 0));
    CHECK_FALSE(c.matches(16384, 20, 1, 0));
    CHECK_FALSE(c.matches(4096, 10, 1, 0));
    CHECK_FALSE(c.matches(4096, 20, -1, 0));
    CHECK_FALSE(c.matches(4096, 20, 1, 1));
    c.forward[2] = NAN;
    CHECK_FALSE(c.valid());
    c = calibration();
    c.reverse[1] += 0.8f;
    CHECK_FALSE(c.valid());
    c = calibration();
    c.forward[1] = c.reverse[1] = c.forward[0];
    CHECK_FALSE(c.valid());
}

TEST_CASE("hall_ab: stable stationary startup never requests a scan") {
    for (int direction : {-1, 1}) {
        auto c = calibration(direction);
        REQUIRE(c.valid());
        for (int state = 0; state < 6; ++state) {
            hall_ab::Tracker t;
            for (int sample = 0; sample < 20; ++sample)
                REQUIRE(t.update(c, state, 0.0f, 0.000125f, 0.9f, 1.0f));
            CHECK(t.ready);
            CHECK_FALSE(t.locked);
            CHECK(t.edges == 0);
            CHECK(hall_ab::wrap(t.phase - c.center(state)) == doctest::Approx(0.0f).epsilon(0.00001));
            CHECK(t.correction_velocity == 0.0f);
        }
    }
}

TEST_CASE("hall_ab: quantized AB converges in both Hall and AB directions and reverses") {
    for (float speed : {12.0f, 250.0f * hall_ab::tau * 20 / 60})
    for (int cpr : {4096, 16384}) for (int hd : {-1, 1}) for (int ad : {-1, 1}) {
        auto c = calibration(hd, ad, cpr);
        hall_ab::Tracker t;
        constexpr float dt = 0.000125f;
        const float k = hall_ab::tau * 20 / cpr;
        double actual = 0.08;
        int previous = static_cast<int>(std::floor(ad * actual / k));
        for (int i = 0; i < 3; ++i)
            REQUIRE(t.update(c, hall_at(actual, hd), 0, dt, 0.9f, 1.0f));
        for (int sample = 0; sample < 32000; ++sample) {
            // Two seconds forward, two seconds reverse, with true angle
            // independent of the estimator and quantized quadrature counts.
            actual += (sample < 16000 ? speed : -speed) * dt;
            int count = static_cast<int>(std::floor(ad * actual / k));
            float old_phase = t.phase;
            float displacement = (count - previous) * ad * k;
            INFO("speed=" << speed << " cpr=" << cpr << " hd=" << hd << " ad=" << ad
                 << " sample=" << sample << " actual=" << actual << " delta=" << displacement
                 << " phase=" << t.phase << " residual=" << t.residual);
            REQUIRE(t.update(c, hall_at(actual, hd), displacement, dt, 0.9f, 1.0f));
            CHECK(std::abs(hall_ab::wrap(t.phase - old_phase - displacement)) <= 1.01f * dt);
            if (sample > 12000)
                CHECK(std::abs(hall_ab::wrap(t.phase - actual)) < k + 0.02f);
            previous = count;
        }
        CHECK(t.ready);
        CHECK(t.locked);
        CHECK(t.edges > 30);
    }
}

TEST_CASE("hall_ab: calibrated session seed survives stable startup and offset tables wrap") {
    for (int hd : {-1, 1}) {
        auto c = calibration(hd);
        for (int i = 0; i < 6; ++i) {
            c.forward[i] = hall_ab::wrap(c.forward[i] + 2.9f + 0.04f);
            c.reverse[i] = hall_ab::wrap(c.reverse[i] + 2.9f - 0.04f);
        }
        REQUIRE(c.valid());
        for (int state = 0; state < 6; ++state) {
            hall_ab::Tracker t;
            float seed = hall_ab::wrap(c.center(state) + 0.35f);
            for (int i = 0; i < 4; ++i)
                REQUIRE(t.update(c, state, 0, 0.000125f, 0.9f, 1, seed));
            CHECK(std::abs(hall_ab::wrap(t.phase - seed)) < 0.00001f);
            CHECK(t.ready);
        }
    }
}

TEST_CASE("hall_ab: illegal transitions, stuck Hall and excessive residual fail closed") {
    auto c = calibration();
    hall_ab::Tracker t;
    for (int i = 0; i < 3; ++i) REQUIRE(t.update(c, 0, 0, 0.000125f, 0.9f, 1));
    CHECK_FALSE(t.update(c, 2, 0, 0.000125f, 0.9f, 1));
    CHECK_FALSE(t.ready);
    CHECK_FALSE(t.update(c, 0, 0, 0.000125f, 0.9f, 1));
    t = {};
    for (int i = 0; i < 3; ++i) REQUIRE(t.update(c, 0, 0, 0.000125f, 0.9f, 1));
    CHECK_FALSE(t.update(c, 0, 1.6f, 0.000125f, 0.9f, 1));
    t = {};
    CHECK_FALSE(t.update(c, -1, 0, 0.000125f, 0.9f, 1));
    t = {};
    CHECK_FALSE(t.update(c, 0, 0, 0.000125f, NAN, 1));
}

TEST_CASE("hall_ab: collector covers all poles in both directions without losing phase wrap") {
    for (int hd : {-1, 1}) for (int ad : {-1, 1}) {
        auto c = calibration(hd, ad);
        for (int motion : {-1, 1}) {
            hall_ab::Collector collector;
            float phase = 0.07f;
            float increment = motion * 0.009f;
            float k = hall_ab::tau * 20 / c.cpr;
            int previous = static_cast<int>(std::floor(ad * phase / k));
            // More than two complete mechanical revolutions at 20 pole pairs.
            for (int i = 0; i < 30000; ++i) {
                phase += increment;
                int count = static_cast<int>(std::floor(ad * phase / k));
                collector.sample(hall_at(phase, hd), hall_ab::wrap(phase), count - previous,
                    motion, std::abs(increment) / k);
                previous = count;
            }
            std::array<float, 6> edges;
            float spread = 0;
            REQUIRE(collector.finish(edges, 20, 0.2f, 0.02f, motion * ad, spread));
            CHECK(collector.hall_direction == hd);
            for (int i = 0; i < 6; ++i)
                CHECK(std::abs(hall_ab::wrap(edges[i] - c.forward[i])) < 0.01f);
            CHECK_FALSE(collector.finish(edges, 100, 0.2f, 0.02f, motion * ad, spread));
            CHECK_FALSE(collector.finish(edges, 20, 0.2f, 0.02f, -motion * ad, spread));
            auto lost_counts = collector;
            lost_counts.actual_counts /= 2;
            CHECK_FALSE(lost_counts.finish(edges, 20, 0.2f, 0.02f, motion * ad, spread));
            auto poor_repeatability = collector;
            poor_repeatability.edges[2].add(edges[2] + 0.4f);
            CHECK_FALSE(poor_repeatability.finish(edges, 20, 0.2f, 0.02f, motion * ad, spread));
        }
    }
}

TEST_CASE("hall_ab: nonuniform sectors and physical directional hysteresis survive reversals") {
    const double tau = 2.0 * std::acos(-1.0);
    const std::array<double, 6> boundaries = {0.0, 0.87, 2.15, 3.19, 4.11, 5.35};
    for (int hd : {-1, 1}) for (int ad : {-1, 1}) {
        auto c = calibration(hd, ad);
        for (int i = 0; i < 6; ++i) {
            c.forward[i] = hall_ab::wrap(hd * boundaries[i] + 0.06);
            c.reverse[i] = hall_ab::wrap(hd * boundaries[i] - 0.06);
        }
        REQUIRE(c.valid());
        double actual = 0.22;
        int hall = hd > 0 ? 0 : 5;
        hall_ab::Tracker t;
        const float dt = 0.000125f;
        const float k = hall_ab::tau * 20 / c.cpr;
        int previous = std::floor(ad * actual / k);
        for (int i = 0; i < 3; ++i) REQUIRE(t.update(c, hall, 0, dt, 0.9f, 1));
        for (int sample = 0; sample < 32000; ++sample) {
            int motion = sample < 16000 ? 1 : -1;
            actual += motion * 12.0 * dt;
            // A Hall sensor has memory: reversal does not instantly change
            // its state just because the opposite threshold is now selected.
            int step = motion * hd;
            int edge = step > 0 ? (hall + 1) % 6 : hall;
            double threshold = hd * boundaries[edge] + motion * 0.06;
            if (motion * std::remainder(actual - threshold, tau) >= 0)
                hall = (hall + step + 6) % 6;
            int count = std::floor(ad * actual / k);
            REQUIRE(t.update(c, hall, (count - previous) * ad * k, dt, 0.9f, 1));
            if (sample > 12000)
                CHECK(std::abs(std::remainder(t.phase - actual, tau)) < k + 0.04);
            previous = count;
        }
        CHECK(t.ready);
        CHECK(t.locked);
    }
}

TEST_CASE("hall_ab: corrupted geometry and nonfinite sample periods cannot become ready") {
    auto c = calibration();
    c.max_deviation = -0.01f;
    CHECK_FALSE(c.valid());
    hall_ab::Tracker t;
    for (int i = 0; i < 2; ++i) CHECK(t.update(c, 0, 0, 0.000125f, 0.9f, 1));
    CHECK_FALSE(t.update(c, 0, 0, 0.000125f, 0.9f, 1));
    CHECK(t.failed);
    CHECK_FALSE(t.ready);
    c = calibration();
    t = {};
    CHECK_FALSE(t.update(c, 0, 0, INFINITY, 0.9f, 1));
    CHECK(t.failed);
}

TEST_CASE("hall_ab: slow persistent AB loss cannot hide behind Hall phase correction") {
    for (int hd : {-1, 1}) for (int ad : {-1, 1}) for (int motion : {-1, 1}) {
        auto c = calibration(hd, ad);
        hall_ab::Tracker t;
        const float dt = 0.000125f;
        const float k = hall_ab::tau * 20 / c.cpr;
        double actual = 0.05;
        int previous = std::floor(ad * 0.5 * actual / k);
        for (int i = 0; i < 3; ++i) REQUIRE(t.update(c, hall_at(actual, hd), 0, dt, 0.9f, 1));
        bool detected = false;
        for (int sample = 0; sample < 240000 && !detected; ++sample) {
            actual += motion * 0.4 * dt;
            // Hardware/line fault: only half the true AB edges are counted.
            int count = std::floor(ad * 0.5 * actual / k);
            detected = !t.update(c, hall_at(actual, hd), (count - previous) * ad * k, dt, 0.9f, 1);
            previous = count;
        }
        CHECK(detected);
        CHECK_FALSE(t.ready);
        CHECK(t.edges <= 7);
    }
}

TEST_CASE("hall_ab: calibration spread covers every sample relative to final mean") {
    hall_ab::EdgeMean edge;
    float reference = 3.1f;
    edge.add(reference);
    float furthest = 0;
    for (int i = 0; i < 50; ++i) {
        // Each new reading is <0.2 rad from the running mean, yet the mean
        // itself drifts far from the first readings (e.g. a slipping mount).
        float angle = hall_ab::wrap(edge.mean + 0.19f);
        edge.add(angle);
        furthest = std::max(furthest, std::abs(hall_ab::wrap(angle - reference)));
    }
    float final_offset = std::abs(hall_ab::wrap(edge.mean - reference));
    REQUIRE(final_offset > 0.5f);
    CHECK(edge.max_deviation >= final_offset - 0.00001f);
    CHECK(edge.max_deviation >= furthest - final_offset - 0.00001f);
}

TEST_CASE("hall_ab: a count jump cannot wrap around to an apparently plausible phase") {
    auto c = calibration();
    for (float jump : {-hall_ab::tau, hall_ab::tau}) {
        hall_ab::Tracker t;
        for (int i = 0; i < 3; ++i) REQUIRE(t.update(c, 0, 0, 0.000125f, 0.9f, 1));
        CHECK_FALSE(t.update(c, 0, jump, 0.000125f, 0.9f, 1));
        CHECK_FALSE(t.ready);
    }
}
