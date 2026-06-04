#include "communication/CommandProcessor.hpp"

#include "communication/UartManager.hpp"
#include "motion/MotionController.hpp"

#include <stdio.h>
#include <string.h>

namespace
{
    UartManager uart;
}

bool CommandProcessor::initialize()
{
    return uart.initialize();
}

void CommandProcessor::update(MotionController& controller)
{

    if (controller.wasHomeCompleted()){
        uart.send("$MOTION,HOME_COMPLETE#");
    }

    if (controller.wasDropCompleted()){
        uart.send("$MOTION,DROP_COMPLETE#");
    }

    if (controller.wasStartPressed()){
        uart.send(
            "$MOTION,START_BUTTON#");
    }

    char buffer[128];

    if (!uart.receive(
        buffer,
        sizeof(buffer)))
    {
        return;
    }

    printf(
        "[UART RX] %s\n",
        buffer);

    if (
        strcmp(
            buffer,
            "$SYSTEM,PING#") == 0)
    {
        uart.send(
            "$SYSTEM,PONG#");

        return;
    }

    if (
        strcmp(
            buffer,
            "$MOTION,ENABLE_CONTROL#") == 0)
    {
        controller.enableControl();

        return;
    }

    if (
        strcmp(
            buffer,
            "$MOTION,DISABLE_CONTROL#") == 0)
    {
        controller.disableControl();

        return;
    }

    if (
    strcmp(
        buffer,
        "$MOTION,RETURN_HOME#") == 0)
{
    controller.startHoming();

    return;
}

if (
    strcmp(
        buffer,
        "$MOTION,START_DROP#") == 0)
{
    controller.startDrop();

    return;
}
}