"""Exercise filtered Z pulse handling with the production TIM3 ISR."""
import unittest

from test_encoder_modes import ROOT, method
from test_encoder_review_regressions import compile_run


class IndexCaptureTests(unittest.TestCase):
    def test_requires_unambiguous_high_pulse_and_preserves_rising_count(self):
        handler = method((ROOT / "Firmware/MotorControl/encoder.cpp").read_text(),
                         "void Encoder::on_index_capture()")
        compile_run(r'''
#include <cassert>
#include <cstdint>
#include "hall_ab.hpp"

constexpr uint32_t TIM_SR_CC3IF = 8, TIM_SR_CC4IF = 16;
constexpr uint32_t TIM_SR_CC3OF = 2048, TIM_SR_CC4OF = 4096, TIM_DIER_CC4IE = 16;
constexpr uint32_t SystemCoreClock = 168000000;
struct { uint32_t CYCCNT = 0; } cycle_counter;
auto* DWT = &cycle_counter;
struct { uint32_t SR = 0, DIER = TIM_DIER_CC4IE, CCR3 = 0, CCR4 = 0; } registers;
auto* TIM3 = &registers;

struct Encoder {
    struct { bool use_index = true; } config_;
    uint16_t index_rise_count_ = 0, index_count_ = 0;
    int32_t index_rise_ab_ = 0, index_capture_ab_ = 0, shadow_count_ = 65530;
    uint32_t index_rise_cycles_ = 0, index_pulse_width_cycles_ = 0, index_rejected_pulses_ = 0;
    bool index_have_rise_ = false, index_pending_ = false;
    bool config_matches_mode() { return true; }
    void stop_idx_capture() { TIM3->DIER = 0; index_have_rise_ = false; }
    void on_index_capture();
};
''' + handler + r'''
int main() {
    Encoder encoder;
    auto edge = [&](uint32_t flags, uint32_t cycles, uint16_t count) {
        TIM3->SR = flags;
        TIM3->CCR4 = count;
        DWT->CYCCNT = cycles;
        encoder.on_index_capture();
    };
    edge(TIM_SR_CC3IF, 0, 0); // Already high when armed.
    edge(TIM_SR_CC4IF, 100, 65531);
    edge(TIM_SR_CC3IF, 340, 0); // About 1.4 us.
    assert(!encoder.index_pending_ && encoder.index_rejected_pulses_ == 1);
    edge(TIM_SR_CC3IF | TIM_SR_CC4IF, 700, 65532);
    edge(TIM_SR_CC4IF | TIM_SR_CC4OF, 1020, 65533);
    assert(!encoder.index_pending_ && encoder.index_rejected_pulses_ == 3);
    edge(TIM_SR_CC4IF, 0xfffffff0, 3);
    assert(!encoder.index_pending_);
    encoder.shadow_count_ = 65595;
    edge(TIM_SR_CC3IF, 5000, 0);
    assert(encoder.index_pending_ && encoder.index_count_ == 3);
    assert(encoder.index_capture_ab_ == 65539 && encoder.index_pulse_width_cycles_ == 5016);
    assert(TIM3->DIER == 0);
    edge(TIM_SR_CC4IF, 10000, 7);
    assert(encoder.index_count_ == 3);
}
''')
