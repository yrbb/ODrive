
#include "stm32_spi_arbiter.hpp"
#include "stm32_system.h"
#include "utils.hpp"
#include <cmsis_os.h>

bool equals(const SPI_InitTypeDef& lhs, const SPI_InitTypeDef& rhs) {
  return (lhs.Mode == rhs.Mode)
      && (lhs.Direction == rhs.Direction)
      && (lhs.DataSize == rhs.DataSize)
      && (lhs.CLKPolarity == rhs.CLKPolarity)
      && (lhs.CLKPhase == rhs.CLKPhase)
      && (lhs.NSS == rhs.NSS)
      && (lhs.BaudRatePrescaler == rhs.BaudRatePrescaler)
      && (lhs.FirstBit == rhs.FirstBit)
      && (lhs.TIMode == rhs.TIMode)
      && (lhs.CRCCalculation == rhs.CRCCalculation)
      && (lhs.CRCPolynomial == rhs.CRCPolynomial);
}

bool Stm32SpiArbiter::acquire_task(SpiTask* task) {
    return !__atomic_exchange_n(&task->is_in_use, true, __ATOMIC_SEQ_CST);
}

void Stm32SpiArbiter::release_task(SpiTask* task) {
    task->is_in_use = false;
}

bool Stm32SpiArbiter::start() {
    if (!task_list_) {
        return false;
    }

    SpiTask& task = *task_list_;
    if (hspi_->State == HAL_SPI_STATE_RESET || !equals(task.config, hspi_->Init)) {
        if (HAL_SPI_DeInit(hspi_) != HAL_OK) return false;
        hspi_->Init = task.config;
        if (HAL_SPI_Init(hspi_) != HAL_OK) return false;
        __HAL_SPI_ENABLE(hspi_);
    }
    task.ncs_gpio.write(false);
    if (task.cs_delay_us) delay_us(task.cs_delay_us);
    
    HAL_StatusTypeDef status = HAL_ERROR;

    if (hspi_->hdmatx->State != HAL_DMA_STATE_READY || hspi_->hdmarx->State != HAL_DMA_STATE_READY) {
        // This can happen if the DMA or interrupt priorities are not configured properly.
        status = HAL_BUSY;
    } else if (task.tx_buf && task.rx_buf) {
        status = HAL_SPI_TransmitReceive_DMA(hspi_, (uint8_t*)task.tx_buf, task.rx_buf, task.length);
    } else if (task.tx_buf) {
        status = HAL_SPI_Transmit_DMA(hspi_, (uint8_t*)task.tx_buf, task.length);
    } else if (task.rx_buf) {
        status = HAL_SPI_Receive_DMA(hspi_, task.rx_buf, task.length);
    }

    if (status != HAL_OK) {
        task.ncs_gpio.write(true);
    }

    return status == HAL_OK;
}

void Stm32SpiArbiter::transfer_async(SpiTask* task, bool defer) {
    task->next = nullptr;
    CRITICAL_SECTION() {
        SpiTask** ptr = &task_list_;
        while (*ptr) ptr = &(*ptr)->next;
        *ptr = task;
    }
    if (!defer) service();
}

void Stm32SpiArbiter::service() {
    CRITICAL_SECTION() {
        if (servicing_) return;
        servicing_ = true;
    }
    for (;;) {
        SpiTask* completed = nullptr;
        bool success = false;
        CRITICAL_SECTION() {
            if (completed_) {
                completed = task_list_;
                task_list_ = completed->next;
                success = success_;
                completed_ = active_ = false;
            } else if (active_ || !task_list_) {
                servicing_ = false;
                return;
            } else {
                // Publish before HAL can enable DMA and invoke an interrupt.
                active_ = true;
            }
        }
        if (completed) {
            if (completed->cs_delay_us) delay_us(completed->cs_delay_us);
            completed->ncs_gpio.write(true);
            if (completed->on_complete)
                completed->on_complete(completed->on_complete_ctx, success);
        } else if (!start()) {
            on_complete(false);
        }
    }
}

// TODO: this currently only works when called in a CMSIS thread.
bool Stm32SpiArbiter::transfer(SPI_InitTypeDef config, Stm32Gpio ncs_gpio, const uint8_t* tx_buf, uint8_t* rx_buf, size_t length, uint32_t timeout_ms) {
    volatile uint8_t result = 0xff;

    SpiTask task = {
        .config = config,
        .ncs_gpio = ncs_gpio,
        .tx_buf = tx_buf,
        .rx_buf = rx_buf,
        .length = length,
        .on_complete = [](void* ctx, bool success) { *(volatile uint8_t*)ctx = success ? 1 : 0; },
        .on_complete_ctx = (void*)&result,
        .is_in_use = false,
        .next = nullptr
    };

    transfer_async(&task);

    while (result == 0xff) {
        osDelay(1); // TODO: honor timeout
    }

    return result;
}

void Stm32SpiArbiter::on_complete(bool success) {
    CRITICAL_SECTION() {
        if (!active_ || completed_) return;
        success_ = success;
        completed_ = true;
    }
    service();
}
