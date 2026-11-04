"""Run the real SPI arbiter with two clients and injected HAL failures."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SpiArbiterTests(unittest.TestCase):
    def test_two_clients_failures_and_reuse(self):
        with tempfile.TemporaryDirectory(prefix='odrive-spi-arbiter-') as tmp:
            tmp = Path(tmp)
            for name in ('stm32_spi_arbiter.cpp', 'stm32_spi_arbiter.hpp'):
                shutil.copy2(ROOT / 'Firmware/Drivers/STM32' / name, tmp / name)
            (tmp / 'stm32_gpio.hpp').write_text('''#pragma once
#include <cstdint>
#include <cstddef>
extern bool levels[2];
struct Stm32Gpio { int index; void write(bool state) { levels[index]=state; } };
''')
            (tmp / 'spi.h').write_text('''#pragma once
struct SPI_InitTypeDef { int Mode=0,Direction=0,DataSize=0,CLKPolarity=0,CLKPhase=0,NSS=0,
BaudRatePrescaler=0,FirstBit=0,TIMode=0,CRCCalculation=0,CRCPolynomial=0; };
struct DMA { int State=0; };
struct SPI_HandleTypeDef { SPI_InitTypeDef Init; DMA *hdmatx,*hdmarx; int State=1; };
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR, HAL_BUSY };
constexpr int HAL_DMA_STATE_READY=0;
constexpr int HAL_SPI_STATE_RESET=0;
#define __HAL_SPI_ENABLE(x) ((void)0)
HAL_StatusTypeDef HAL_SPI_DeInit(SPI_HandleTypeDef*);
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef*);
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef*,uint8_t*,uint8_t*,size_t);
HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef*,uint8_t*,size_t);
HAL_StatusTypeDef HAL_SPI_Receive_DMA(SPI_HandleTypeDef*,uint8_t*,size_t);
''')
            (tmp / 'utils.hpp').write_text('''#pragma once
extern int critical_depth;
struct Critical { bool active=true; Critical(){++critical_depth;} ~Critical(){--critical_depth;} };
#define CRITICAL_SECTION() for(Critical c; c.active; c.active=false)
''')
            (tmp / 'stm32_system.h').write_text('#include <cassert>\nextern int critical_depth; extern unsigned delays; inline void delay_us(unsigned us) { assert(critical_depth==0); delays += us; }')
            (tmp / 'cmsis_os.h').write_text('inline void osDelay(int) {}\n')
            (tmp / 'test.cpp').write_text(r'''
#include "stm32_spi_arbiter.hpp"
#include <cassert>
#include <vector>
#include <functional>
std::function<void()> on_start, on_callback;
bool levels[2]={true,true}; int critical_depth=0;
int fail_starts=0, starts=0; unsigned delays=0;
bool init_fail=false;
HAL_StatusTypeDef HAL_SPI_DeInit(SPI_HandleTypeDef* h) { assert(critical_depth==0); h->State=0; return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef* h) { assert(critical_depth==0); if(init_fail) return HAL_ERROR; h->State=1; return HAL_OK; }
HAL_StatusTypeDef start() { assert(critical_depth==0); ++starts; auto hook=on_start;on_start=nullptr;if(hook)hook(); if(fail_starts){--fail_starts;return HAL_ERROR;} return HAL_OK; }
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef*,uint8_t*,uint8_t*,size_t){return start();}
HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef*,uint8_t*,size_t){return start();}
HAL_StatusTypeDef HAL_SPI_Receive_DMA(SPI_HandleTypeDef*,uint8_t*,size_t){return start();}
std::vector<int> results;
struct Context { Stm32SpiArbiter::SpiTask* task; int id; };
void completed(void* ptr,bool success) {
    assert(critical_depth==0);
    auto& ctx=*static_cast<Context*>(ptr);
    assert(levels[ctx.id]);
    results.push_back((ctx.id+1)*(success?1:-1));
    Stm32SpiArbiter::release_task(ctx.task);
    auto hook=on_callback;on_callback=nullptr;if(hook)hook();
}
int main() {
    DMA tx,rx; SPI_HandleTypeDef h{{},&tx,&rx}; Stm32SpiArbiter arb(&h);
    uint8_t data[2]={};
    Stm32SpiArbiter::SpiTask a{},b{};
    Context ca{&a,0},cb{&b,1};
    a.ncs_gpio={0}; b.ncs_gpio={1}; b.cs_delay_us=1;
    for(auto* task:{&a,&b}){task->tx_buf=data;task->rx_buf=data;task->length=1;task->on_complete=completed;}
    a.on_complete_ctx=&ca;b.on_complete_ctx=&cb;b.config.CLKPolarity=1;
    auto enqueue=[&](auto& task){assert(Stm32SpiArbiter::acquire_task(&task));arb.transfer_async(&task);};
    enqueue(a);enqueue(b);assert(!levels[0] && levels[1]);
    arb.on_complete();assert(levels[0] && !levels[1]);
    enqueue(a); // completed object can be reused without corrupting queued B
    arb.on_complete();assert(!levels[0] && levels[1]);
    arb.on_complete();assert((results==std::vector<int>{1,2,1}));
    results.clear();fail_starts=1;
    enqueue(a);assert((results==std::vector<int>{-1}) && !a.is_in_use && levels[0]);
    enqueue(b);arb.on_complete();assert(results.back()==2);
    results.clear();enqueue(a);enqueue(b);fail_starts=1;
    arb.on_complete();assert((results==std::vector<int>{1,-2}) && !b.is_in_use && levels[1]);
    enqueue(a);arb.on_complete(false);assert(results.back()==-1);
    enqueue(b);arb.on_complete();assert(results.back()==2);
    init_fail=true;enqueue(a);assert(results.back()==-1 && !a.is_in_use);
    init_fail=false; enqueue(a); arb.on_complete(); assert(results.back()==1);
    assert(levels[0] && levels[1] && critical_depth==0 && delays>=2);
    results.clear(); int before=starts;
    assert(arb.acquire_task(&a)); arb.transfer_async(&a,true);
    assert(arb.acquire_task(&b)); arb.transfer_async(&b,true);
    assert(starts==before && levels[0] && levels[1]);
    arb.service(); assert(starts==before+1); arb.service(); assert(starts==before+1);
    arb.on_complete();arb.on_complete();assert((results==std::vector<int>{1,2}));
    // A completion interrupt can arrive before HAL's start call returns.
    results.clear();on_start=[&] {arb.on_complete();};enqueue(a);
    assert((results==std::vector<int>{1}) && !a.is_in_use);
    // Callback immediately releases/requeues its own task; no recursion or duplicate launch.
    results.clear();on_callback=[&] {enqueue(a);enqueue(b);};
    enqueue(a);arb.on_complete();arb.on_complete();arb.on_complete();
    assert((results==std::vector<int>{1,1,2}));
    // Queue mutation from a preempting interrupt during a start.
    results.clear();on_start=[&] {enqueue(b);arb.on_complete();};enqueue(a);arb.on_complete();
    assert((results==std::vector<int>{1,2}));
    before=starts;arb.on_complete();assert(starts==before && levels[0] && levels[1]);
}
''')
            binary = tmp / 'test'
            subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Wno-unused-parameter',
                            '-I', str(tmp), str(tmp / 'stm32_spi_arbiter.cpp'), str(tmp / 'test.cpp'),
                            '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
