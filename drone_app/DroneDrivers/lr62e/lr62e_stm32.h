#ifndef _LR62E_STM32_H_
#define _LR62E_STM32_H_

/* SPI access for the SX1262 inside the LR62E. Include from lr62e_drv.cpp only.
 * The SPI port has to be mode 0 (clock idles low, first edge), 8 bit, MSB first, 16 MHz or less.
 * The sx126x_hal_* functions are the ones Semtech's driver (sx126x.c) calls. */

#include <string.h>

#include "main.h"
#include "sx126x_hal.h"

#define LR62E_SPI_TIMEOUT_MS 10
#define LR62E_BUSY_TIMEOUT_MS 20

static SPI_HandleTypeDef *_lr62e_spi_port;

// Also turns on the CPU cycle counter for lr62e_deselect()
static void lr62e_assignSPI(SPI_HandleTypeDef *hspi_device) {
    _lr62e_spi_port = hspi_device;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55; // unlock
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void lr62e_select(void) {
    HAL_GPIO_WritePin(LORA_CS_GPIO_Port, LORA_CS_Pin, GPIO_PIN_RESET);
}

// The chip takes up to 600 ns to raise BUSY after a command, so wait 1 us before anyone checks it
static void lr62e_deselect(void) {
    HAL_GPIO_WritePin(LORA_CS_GPIO_Port, LORA_CS_Pin, GPIO_PIN_SET);

    const uint32_t start = DWT->CYCCNT;
    const uint32_t cycles = SystemCoreClock / 1000000;
    while (DWT->CYCCNT - start < cycles) {}
}

// Enables the module's antenna switch, and stays on. This pin does not pick transmit or receive: the
// SX1262 does that itself through DIO2, inside the module. Newer datasheets call the pin RF-SW-EN.
static void lr62e_antenna_on(void) {
    HAL_GPIO_WritePin(LORA_SW_GPIO_Port, LORA_SW_Pin, GPIO_PIN_SET);
}

// DIO1 stays high from an event until its interrupt flag is cleared, so it can be polled
static bool lr62e_event_pending(void) {
    return HAL_GPIO_ReadPin(LORA_DIO_GPIO_Port, LORA_DIO_Pin) == GPIO_PIN_SET;
}

static HAL_StatusTypeDef lr62e_wait_ready(void) {
    const uint32_t start = HAL_GetTick();
    while (HAL_GPIO_ReadPin(LORA_BUSY_GPIO_Port, LORA_BUSY_Pin) == GPIO_PIN_SET) {
        if (HAL_GetTick() - start > LR62E_BUSY_TIMEOUT_MS) return HAL_TIMEOUT;
    }
    return HAL_OK;
}

sx126x_hal_status_t sx126x_hal_write(const void *context, const uint8_t *command, const uint16_t command_length,
                                     const uint8_t *data, const uint16_t data_length) {
    (void)context;
    if (lr62e_wait_ready() != HAL_OK) return SX126X_HAL_STATUS_ERROR;

    lr62e_select();
    HAL_StatusTypeDef status = HAL_SPI_Transmit(_lr62e_spi_port, (uint8_t *)command, command_length,
                                                LR62E_SPI_TIMEOUT_MS);
    if (status == HAL_OK && data_length > 0) {
        status = HAL_SPI_Transmit(_lr62e_spi_port, (uint8_t *)data, data_length, LR62E_SPI_TIMEOUT_MS);
    }
    lr62e_deselect();

    return (status == HAL_OK) ? SX126X_HAL_STATUS_OK : SX126X_HAL_STATUS_ERROR;
}

sx126x_hal_status_t sx126x_hal_read(const void *context, const uint8_t *command, const uint16_t command_length,
                                    uint8_t *data, const uint16_t data_length) {
    (void)context;
    if (lr62e_wait_ready() != HAL_OK) return SX126X_HAL_STATUS_ERROR;

    lr62e_select();
    HAL_StatusTypeDef status = HAL_SPI_Transmit(_lr62e_spi_port, (uint8_t *)command, command_length,
                                                LR62E_SPI_TIMEOUT_MS);
    if (status == HAL_OK && data_length > 0) {
        // the chip expects zeros while it is being read, so data is cleared and used for both directions
        memset(data, SX126X_NOP, data_length);
        status = HAL_SPI_TransmitReceive(_lr62e_spi_port, data, data, data_length, LR62E_SPI_TIMEOUT_MS);
    }
    lr62e_deselect();

    return (status == HAL_OK) ? SX126X_HAL_STATUS_OK : SX126X_HAL_STATUS_ERROR;
}

sx126x_hal_status_t sx126x_hal_reset(const void *context) {
    (void)context;
    HAL_GPIO_WritePin(LORA_RST_GPIO_Port, LORA_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(1); // at least 100 us
    HAL_GPIO_WritePin(LORA_RST_GPIO_Port, LORA_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(5); // it calibrates itself, about 3.5 ms

    return (lr62e_wait_ready() == HAL_OK) ? SX126X_HAL_STATUS_OK : SX126X_HAL_STATUS_ERROR;
}

// Selecting the chip wakes it up
sx126x_hal_status_t sx126x_hal_wakeup(const void *context) {
    (void)context;
    lr62e_select();
    HAL_Delay(1);
    lr62e_deselect();

    return (lr62e_wait_ready() == HAL_OK) ? SX126X_HAL_STATUS_OK : SX126X_HAL_STATUS_ERROR;
}

#endif
