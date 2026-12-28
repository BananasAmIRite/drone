#include "drone_io.hpp"

#include "stm32h7xx_hal.h"

// Defined in Core/Src/main.c. Both timers count in 1 us ticks with a 2500 us period (400 Hz).
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;

static constexpr int32_t PROP_MIN_US = 1000;
static constexpr int32_t PROP_MAX_US = 2000;

void DroneIO::set_propeller(Propeller prop, int32_t pulse_us) {
    TIM_HandleTypeDef* timer;
    uint32_t channel;

    // MTR1-4 on the flight controller
    switch (prop) {
        case PROP_1: timer = &htim2; channel = TIM_CHANNEL_1; break; // PA15
        case PROP_2: timer = &htim4; channel = TIM_CHANNEL_3; break; // PB8
        case PROP_3: timer = &htim4; channel = TIM_CHANNEL_2; break; // PD13
        case PROP_4: timer = &htim4; channel = TIM_CHANNEL_1; break; // PD12
        default: return;
    }

    if (pulse_us < PROP_MIN_US) pulse_us = PROP_MIN_US;
    if (pulse_us > PROP_MAX_US) pulse_us = PROP_MAX_US;

    __HAL_TIM_SET_COMPARE(timer, channel, static_cast<uint32_t>(pulse_us));

    // The pin stays low until the first command for this propeller
    if (HAL_TIM_GetChannelState(timer, channel) == HAL_TIM_CHANNEL_STATE_READY) {
        HAL_TIM_PWM_Start(timer, channel);
    }
}
