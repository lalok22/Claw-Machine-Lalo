#pragma once

#include <driver/gpio.h>

namespace Pins
{
    // UART
    constexpr gpio_num_t UART_TX = GPIO_NUM_17;
    constexpr gpio_num_t UART_RX = GPIO_NUM_16;

    // Joystick
    constexpr gpio_num_t JOY_UP    = GPIO_NUM_4;
    constexpr gpio_num_t JOY_DOWN  = GPIO_NUM_5;
    constexpr gpio_num_t JOY_LEFT  = GPIO_NUM_32;
    constexpr gpio_num_t JOY_RIGHT = GPIO_NUM_33;

    // Claw button
    constexpr gpio_num_t START_BUTTON = GPIO_NUM_2;

    // X Axis
    constexpr gpio_num_t X_STEP = GPIO_NUM_18;
    constexpr gpio_num_t X_DIR  = GPIO_NUM_19;

    // Y Axis
    constexpr gpio_num_t Y_STEP = GPIO_NUM_13;
    constexpr gpio_num_t Y_DIR  = GPIO_NUM_23;

    // Z Axis
    constexpr gpio_num_t Z_STEP = GPIO_NUM_26;
    constexpr gpio_num_t Z_DIR  = GPIO_NUM_27;

    // Solenoid
    constexpr gpio_num_t SOLENOID = GPIO_NUM_25;

    // Limits
    constexpr gpio_num_t X_HOME = GPIO_NUM_14;
    constexpr gpio_num_t X_MAX  = GPIO_NUM_15;

    constexpr gpio_num_t Y_HOME = GPIO_NUM_34;
    constexpr gpio_num_t Y_MAX  = GPIO_NUM_36;
}