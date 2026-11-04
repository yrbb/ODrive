"""Run the real v1.1 GPIO initializer against a recording HAL, without hardware."""
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class GpioTests(unittest.TestCase):
    def test_hall_inputs_never_driven_and_power_outputs_stay_off(self):
        header = """
#pragma once
#include <stdint.h>
typedef struct { unsigned mode[16], pull[16], level[16]; } GPIO_TypeDef;
typedef struct { unsigned Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
extern GPIO_TypeDef ports[5];
#define GPIOA (&ports[0])
#define GPIOB (&ports[1])
#define GPIOC (&ports[2])
#define GPIOD (&ports[3])
#define GPIOH (&ports[4])
#define GPIO_MODE_INPUT 0
#define GPIO_MODE_OUTPUT_PP 1
#define GPIO_NOPULL 0
#define GPIO_PULLUP 1
#define GPIO_SPEED_FREQ_LOW 0
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
void HAL_GPIO_Init(GPIO_TypeDef*, GPIO_InitTypeDef*);
void HAL_GPIO_WritePin(GPIO_TypeDef*, unsigned, unsigned);
"""
        for pin in range(16):
            header += f"#define GPIO_PIN_{pin} (1U << {pin})\n"
        for port in "ABCDH":
            header += f"#define __HAL_RCC_GPIO{port}_CLK_ENABLE() ((void)0)\n"
        source = """
#include <assert.h>
#include "gpio.h"
GPIO_TypeDef ports[5];
/* Independent schematic masks: PA2/3, PB12, PC4/13/14. */
static const unsigned hall[] = {0x000c, 0x1000, 0x6010, 0, 0};
void HAL_GPIO_WritePin(GPIO_TypeDef* port, unsigned pins, unsigned state) {
    assert(!(pins & hall[port - ports]));
    for (unsigned i = 0; i < 16; ++i)
        if (pins & (1U << i)) port->level[i] = state;
}
void HAL_GPIO_Init(GPIO_TypeDef* port, GPIO_InitTypeDef* init) {
    if (init->Pin & hall[port - ports]) {
        assert(init->Mode == GPIO_MODE_INPUT);
        assert(init->Pull == GPIO_PULLUP);
    }
    for (unsigned i = 0; i < 16; ++i) {
        if (!(init->Pin & (1U << i))) continue;
        port->mode[i] = init->Mode;
        port->pull[i] = init->Pull;
    }
}
int main(void) {
    MX_GPIO_Init();
    for (unsigned p = 0; p < 5; ++p)
        for (unsigned i = 0; i < 16; ++i)
            if (hall[p] & (1U << i)) {
                assert(ports[p].mode[i] == GPIO_MODE_INPUT);
                assert(ports[p].pull[i] == GPIO_PULLUP);
            }
    /* Both EG3113 stages: HIN low, LIN high. Brake remains off before TIM2 setup. */
    for (unsigned i = 8; i <= 10; ++i)
        assert(GPIOA->mode[i] == GPIO_MODE_OUTPUT_PP && !GPIOA->level[i]);
    for (unsigned i = 13; i <= 15; ++i)
        assert(GPIOB->mode[i] == GPIO_MODE_OUTPUT_PP && GPIOB->level[i]);
    assert(GPIOA->mode[15] == GPIO_MODE_INPUT && GPIOA->level[15]);
    assert(GPIOB->mode[3] == GPIO_MODE_INPUT && GPIOB->level[3]);
    for (unsigned i = 6; i <= 8; ++i)
        assert(GPIOC->mode[i] == GPIO_MODE_OUTPUT_PP && !GPIOC->level[i]);
    assert(GPIOA->mode[7] == GPIO_MODE_OUTPUT_PP && GPIOA->level[7]);
    for (unsigned i = 0; i <= 1; ++i)
        assert(GPIOB->mode[i] == GPIO_MODE_OUTPUT_PP && GPIOB->level[i]);
    for (unsigned i = 10; i <= 11; ++i)
        assert(GPIOB->mode[i] == GPIO_MODE_OUTPUT_PP && !GPIOB->level[i]);
    assert(GPIOC->mode[9] == GPIO_MODE_INPUT && GPIOC->mode[15] == GPIO_MODE_INPUT);
}
"""
        with tempfile.TemporaryDirectory(prefix="odrive-v11-gpio-") as tmp:
            tmp = Path(tmp)
            (tmp / "stm32f4xx_hal.h").write_text(header)
            (tmp / "test.c").write_text(source)
            binary = tmp / "test"
            subprocess.run([
                "cc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                "-DHW_VERSION_MAJOR=3", "-DHW_VERSION_MINOR=6", "-DBOARD_V11=1",
                "-I", str(tmp), "-I", str(ROOT / "Firmware/Board/v3/Inc"),
                str(ROOT / "Firmware/Board/v3/Src/gpio.c"), str(tmp / "test.c"),
                "-o", str(binary),
            ], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    unittest.main()
