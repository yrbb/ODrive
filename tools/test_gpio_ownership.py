"""Compile the production EXTI ownership operations with recording registers."""
from pathlib import Path
import subprocess
import tempfile
import unittest
from test_encoder_modes import method

ROOT = Path(__file__).resolve().parents[1]


class GpioOwnershipTests(unittest.TestCase):
    def test_a_disabled_consumer_cannot_remove_another_subscription(self):
        source = (ROOT / 'Firmware/Drivers/STM32/stm32_gpio.cpp').read_text()
        operations = '\n'.join(method(source, s) for s in (
            'bool Stm32Gpio::subscribe', 'void Stm32Gpio::unsubscribe', 'void maybe_handle'))
        shim = r'''
#include <cstdint>
#include <cassert>
constexpr int N_EXTI=16,RESET=0;
struct GPIO_TypeDef { unsigned index; } a{0},c{2};
struct { uint32_t RTSR=0,FTSR=0,EMR=0,IMR=0,PR=0; } exti;
auto* EXTI=&exti;
struct { uint32_t EXTICR[4]={}; } syscfg;
auto* SYSCFG=&syscfg;
#define GPIO_GET_INDEX(p) ((p)->index)
#define __HAL_RCC_SYSCFG_CLK_ENABLE() ((void)0)
#define __HAL_GPIO_EXTI_CLEAR_IT(p) (EXTI->PR &= ~(p))
#define __HAL_GPIO_EXTI_GET_IT(p) (EXTI->PR & (p))
struct CriticalSectionContext { CriticalSectionContext() {} ~CriticalSectionContext() {} };
uint32_t cpu_enter_critical(){return 0;}
void cpu_exit_critical(uint32_t){}
struct subscription_t { GPIO_TypeDef* port=nullptr;void(*callback)(void*)=nullptr;void* ctx=nullptr; } subscriptions[16];
struct Stm32Gpio {
    GPIO_TypeDef* port_; uint16_t pin_mask_;
    operator bool() const{return port_ && pin_mask_;}
    unsigned get_pin_number(){unsigned i=0,m=pin_mask_;while(m>1){++i;m>>=1;}return i;}
    bool subscribe(bool,bool,void(*)(void*),void*);
    void unsubscribe(void(*)(void*),void*);
};
void callback(void* ctx){++*static_cast<int*>(ctx);}
'''
        checks = r'''
int main(){
    Stm32Gpio p{&a,1u<<15},z{&c,1u<<15},none{nullptr,0};
    int first=0,second=0;
    assert(!none.subscribe(true,true,callback,&first));
    assert(p.subscribe(true,true,callback,&first));
    assert(p.subscribe(true,true,callback,&first)); // rearming the same owner is idempotent
    assert(!z.subscribe(true,false,callback,&second));
    p.unsubscribe(callback,&second);z.unsubscribe(callback,&first);none.unsubscribe(callback,&first);
    assert(EXTI->IMR & (1u<<15));
    EXTI->PR |= 1u<<15;maybe_handle(15);assert(first==1 && second==0);
    p.unsubscribe(callback,&first);assert(!(EXTI->IMR & (1u<<15)));
    assert(z.subscribe(true,false,callback,&second));
    p.unsubscribe(callback,&first);assert(EXTI->IMR & (1u<<15));
    EXTI->PR |= 1u<<15;maybe_handle(15);assert(second==1);
    z.unsubscribe(callback,&second);assert(!EXTI->IMR);
}
'''
        with tempfile.TemporaryDirectory(prefix='odrive-exti-') as tmp:
            p = Path(tmp) / 'test.cpp'; p.write_text(shim + operations + checks)
            subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', str(p), '-o', str(p.with_suffix(''))], check=True)
            subprocess.run([str(p.with_suffix(''))], check=True)


if __name__ == '__main__':
    unittest.main()
