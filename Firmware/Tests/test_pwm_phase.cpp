#include <doctest.h>
#include "../MotorControl/pwm_phase.hpp"
#include <limits>

using namespace pwm_phase;

TEST_CASE("PWM capture associates angle with the opening edge and handles rollover") {
    Capture c;
    c.edge(false, 0xfffff000U, 10); // A falling edge without a rising edge is not a frame.
    CHECK(c.snapshot().sequence == 0);
    c.edge(true, 0xffffff00U, 65530);
    c.edge(false, 0x00000100U, 4);
    c.edge(true, 0x000002e8U, 15);
    auto f = c.snapshot();
    CHECK(f.period == 1000);
    CHECK(f.high == 512);
    CHECK(f.timestamp == 0xffffff00U);
    CHECK(f.count == 65530);
    CHECK(f.sequence == 1);
    CHECK(valid_frame(f, 1000000));
    CHECK(fresh(0x00000500U, f.timestamp, 2000));
    CHECK_FALSE(fresh(0x00005000U, f.timestamp, 2000));
}

TEST_CASE("PWM invalid pulses cannot become an angle") {
    CHECK_FALSE(valid_frame({1000, 1000, 0, 0, 1}, 1000000));
    CHECK_FALSE(valid_frame({1000, 0, 0, 0, 1}, 1000000));
    CHECK_FALSE(valid_frame({499, 250, 0, 0, 1}, 1000000));
    CHECK_FALSE(valid_frame({2001, 1000, 0, 0, 1}, 1000000));
    CHECK_FALSE(valid_frame({1000, 500, 0, 0, 0}, 1000000));
    Capture c;
    c.edge(true, 100, 0);
    c.edge(true, 1100, 0); // Missing falling edge.
    CHECK(c.snapshot().sequence == 0);
    c.edge(false, 1500, 2);
    c.edge(true, 2100, 3);
    CHECK(c.snapshot().sequence == 1);
    CHECK(c.snapshot().high == 400);
}

TEST_CASE("PWM mapping validates geometry and wraps the electrical angle") {
    Mapping m{1024, 0.02f, 0.98f, -1, 800};
    CHECK(m.valid(20480, 20));
    CHECK_FALSE(m.valid(16384, 20));
    CHECK_FALSE(m.valid(20480, 0));
    float count = 0;
    REQUIRE(m.decode(0.02f, &count));
    CHECK(count == doctest::Approx(800));
    REQUIRE(m.decode(0.98f, &count));
    CHECK(count == doctest::Approx(800));
    REQUIRE(m.decode(0.5f, &count));
    CHECK(count == doctest::Approx(288));
    CHECK_FALSE(m.decode(0.005f, &count));
    REQUIRE(m.decode(0.015f, &count));
    CHECK(count > 800); // Extrapolation at the cyclic endpoint must not clamp.
    CHECK_FALSE(m.decode(std::numeric_limits<float>::quiet_NaN(), &count));
    m.duty_min = m.duty_max;
    CHECK_FALSE(m.valid(20480, 20));
}

TEST_CASE("PWM startup waits for sixteen consistent frames and preserves linear position") {
    Startup s;
    for (int i = 0; i < 15; ++i) {
        CHECK_FALSE(s.feed(wrap(900.0f + i * 5.0f, 1024), i * 5, 1024));
    }
    CHECK(s.feed(wrap(975, 1024), 75, 1024));
    CHECK(s.circular_count(80, 20480) == 20436);
    CHECK(s.circular_count(80, 20480) % 1024 == 980);
}

TEST_CASE("PWM startup handles cyclic zero, inconsistent frames, and large AB counts") {
    Startup s;
    for (int i = 0; i < 16; ++i) {
        bool ready = s.feed(i % 2 ? 0.2f : 1023.8f, 0, 1024);
        CHECK(ready == (i == 15));
    }
    CHECK(s.circular_count(0, 20480) == 0);
    s.reset();
    CHECK_FALSE(s.feed(10, 0, 1024));
    CHECK_FALSE(s.feed(100, 0, 1024));
    for (int i = 0; i < 16; ++i) {
        CHECK(s.feed(100, 0, 1024) == (i == 15));
    }
    s.reset();
    constexpr int32_t big = 16777217;
    for (int i = 0; i < 16; ++i) s.feed(51, big, 1024);
    CHECK(s.circular_count(big, 20480) % 1024 == 51);
}

TEST_CASE("PWM reset discards a frame spanning an AB counter reset") {
    Capture a, b;
    a.edge(true, 100, 500); a.edge(false, 600, 501);
    b.edge(true, 100, 200); b.edge(false, 600, 201);
    a.reset();
    a.edge(true, 1100, 0); b.edge(true, 1100, 202);
    CHECK(a.snapshot().sequence == 0);
    CHECK(b.snapshot().sequence == 1);
    a.edge(false, 1600, 1); a.edge(true, 2100, 2);
    CHECK(a.snapshot().count == 0);
    CHECK(a.snapshot().sequence == 1);
}
