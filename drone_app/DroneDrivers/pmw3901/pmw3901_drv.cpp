#include "driver_pmw3901mb.h"
#include "pmw3901_stm32.h"
#include "drone_io.hpp"

// Defined in Core/Src/main.c
extern SPI_HandleTypeDef hspi1;

static pmw3901mb_handle_t pmw_io;

int8_t DroneIO::flow_init() {
    pmw3901_assignSPI(&hspi1);

    DRIVER_PMW3901MB_LINK_INIT(&pmw_io, pmw3901mb_handle_t);
    DRIVER_PMW3901MB_LINK_SPI_INIT(&pmw_io, pmw3901_spi_init);
    DRIVER_PMW3901MB_LINK_SPI_DEINIT(&pmw_io, pmw3901_spi_deinit);
    DRIVER_PMW3901MB_LINK_SPI_READ(&pmw_io, pmw3901_read);
    DRIVER_PMW3901MB_LINK_SPI_WRITE(&pmw_io, pmw3901_write);
    DRIVER_PMW3901MB_LINK_RESET_GPIO_INIT(&pmw_io, pmw3901_reset_init);
    DRIVER_PMW3901MB_LINK_RESET_GPIO_DEINIT(&pmw_io, pmw3901_reset_deinit);
    DRIVER_PMW3901MB_LINK_RESET_GPIO_WRITE(&pmw_io, pmw3901_reset_write);
    DRIVER_PMW3901MB_LINK_DELAY_MS(&pmw_io, pmw3901_delay_ms);
    DRIVER_PMW3901MB_LINK_DEBUG_PRINT(&pmw_io, pmw3901_debug_print);

    uint8_t status = pmw3901mb_init(&pmw_io);
    if (status != 0) return status;
    status = pmw3901mb_power_up(&pmw_io);
    if (status != 0) return status;
    return pmw3901mb_set_optimum_performance(&pmw_io);
}

int8_t DroneIO::flow_read(FlowReadings& readings) {
    pmw3901mb_motion_t motion = {};
    int8_t status = pmw3901mb_burst_read(&pmw_io, &motion);

    readings.available = (status == 0);
    if (status != 0) return status;

    // The driver only fills in its other fields when there was motion, so these come from the raw
    // bytes. Low quality at the longest exposure means it cannot see the ground (limits from the
    // datasheet). The driver checks this too, but not while the sensor reports no motion.
    const uint8_t squal = motion.raw[6];
    const uint8_t shutter_upper = motion.raw[10];

    readings.quality = squal;
    readings.valid = !(squal < 0x19 && shutter_upper == 0x1F);
    readings.delta_x = (motion.is_valid == 1) ? motion.delta_x : 0;
    readings.delta_y = (motion.is_valid == 1) ? motion.delta_y : 0;

    return 0;
}
