#ifndef _PMW3901_STM32_H_
#define _PMW3901_STM32_H_

/* SPI access for the PMW3901. Include from pmw3901_drv.cpp only.
 * The SPI port has to be mode 3 (clock idles high, second edge), 8 bit, MSB first, 2 MHz or less. */

#include "main.h"

#define PMW3901_SPI_TIMEOUT_MS 10

/* The sensor needs 35 us between address and data, and 45 us between accesses */
#define PMW3901_WAIT_US 50

static SPI_HandleTypeDef *_pmw3901_spi_port;

static void pmw3901_assignSPI(SPI_HandleTypeDef *hspi_device) {
    _pmw3901_spi_port = hspi_device;
}

static void pmw3901_wait(void) {
    const uint32_t start = DWT->CYCCNT;
    const uint32_t cycles = PMW3901_WAIT_US * (SystemCoreClock / 1000000);
    while (DWT->CYCCNT - start < cycles) {}
}

static void pmw3901_select(void) {
    HAL_GPIO_WritePin(PMW_CS_GPIO_Port, PMW_CS_Pin, GPIO_PIN_RESET);
}

static void pmw3901_deselect(void) {
    HAL_GPIO_WritePin(PMW_CS_GPIO_Port, PMW_CS_Pin, GPIO_PIN_SET);
    pmw3901_wait();
}

// The port itself is set up by MX_SPI1_Init(). This turns on the CPU cycle counter for pmw3901_wait().
static uint8_t pmw3901_spi_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55; // unlock
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    pmw3901_deselect();
    return 0;
}

static uint8_t pmw3901_spi_deinit(void) {
    return 0;
}

static uint8_t pmw3901_read(uint8_t reg, uint8_t *buf, uint16_t len) {
    pmw3901_select();
    HAL_StatusTypeDef status = HAL_SPI_Transmit(_pmw3901_spi_port, &reg, 1, PMW3901_SPI_TIMEOUT_MS);
    pmw3901_wait();
    if (status == HAL_OK) {
        // what is sent during a read does not matter, so buf is used for both directions
        status = HAL_SPI_TransmitReceive(_pmw3901_spi_port, buf, buf, len, PMW3901_SPI_TIMEOUT_MS);
    }
    pmw3901_deselect();

    return (status == HAL_OK) ? 0 : 1;
}

// The driver has already set the write bit in reg
static uint8_t pmw3901_write(uint8_t reg, uint8_t *buf, uint16_t len) {
    pmw3901_select();
    HAL_StatusTypeDef status = HAL_SPI_Transmit(_pmw3901_spi_port, &reg, 1, PMW3901_SPI_TIMEOUT_MS);
    if (status == HAL_OK) {
        status = HAL_SPI_Transmit(_pmw3901_spi_port, buf, len, PMW3901_SPI_TIMEOUT_MS);
    }
    pmw3901_wait(); // the sensor needs 35 us before it is deselected
    pmw3901_deselect();

    return (status == HAL_OK) ? 0 : 1;
}

// The sensor's reset pin is not wired on the flight controller. The driver also resets it over SPI.
static uint8_t pmw3901_reset_init(void) {
    return 0;
}

static uint8_t pmw3901_reset_deinit(void) {
    return 0;
}

static uint8_t pmw3901_reset_write(uint8_t value) {
    (void)value;
    return 0;
}

static void pmw3901_delay_ms(uint32_t ms) {
    HAL_Delay(ms);
}

// Errors are reported through the return codes instead
static void pmw3901_debug_print(const char *const fmt, ...) {
    (void)fmt;
}

#endif
