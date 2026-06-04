#include "communication/UartManager.hpp"

#include "config/Pins.hpp"

#include <string.h>

#include <driver/uart.h>

namespace
{
    constexpr uart_port_t UART_PORT =
        UART_NUM_2;

    constexpr int BAUD_RATE =
        115200;

    constexpr int RX_BUFFER_SIZE =
        1024;

    constexpr int TX_BUFFER_SIZE =
        1024;
}

bool UartManager::initialize()
{
    uart_config_t config = {};

    config.baud_rate = BAUD_RATE;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    if (
        uart_driver_install(
            UART_PORT,
            RX_BUFFER_SIZE,
            TX_BUFFER_SIZE,
            0,
            nullptr,
            0) != ESP_OK)
    {
        return false;
    }

    if (
        uart_param_config(
            UART_PORT,
            &config) != ESP_OK)
    {
        return false;
    }

    if (
        uart_set_pin(
            UART_PORT,
            Pins::UART_TX,
            Pins::UART_RX,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE) != ESP_OK)
    {
        return false;
    }

    return true;
}

bool UartManager::send(
    const char* message)
{
    if (message == nullptr)
    {
        return false;
    }

    printf(
        "[UART TX] %s\n",
        message);

    int written =
        uart_write_bytes(
            UART_PORT,
            message,
            strlen(message));

    uart_wait_tx_done(
        UART_PORT,
        pdMS_TO_TICKS(100));

    return written > 0;
}

bool UartManager::receive(
    char* buffer,
    size_t length)
{
    if (buffer == nullptr)
    {
        return false;
    }

    int received =
        uart_read_bytes(
            UART_PORT,
            reinterpret_cast<uint8_t*>(buffer),
            length - 1,
            pdMS_TO_TICKS(10));

    if (received <= 0)
    {
        return false;
    }

    buffer[received] = '\0';

    return true;
}