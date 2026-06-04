#include "motion/MotionController.hpp"

#include "config/Pins.hpp"

#include <driver/gpio.h>

namespace
{
    constexpr uint32_t STEP_DELAY_US = 600;
}

MotionController::MotionController()
    :
    m_xMotor(
        Pins::X_STEP,
        Pins::X_DIR,
        STEP_DELAY_US),

    m_yMotor(
        Pins::Y_STEP,
        Pins::Y_DIR,
        STEP_DELAY_US)
{
}

bool MotionController::initialize()
{
    m_xMotor.begin();

    m_yMotor.begin();

    m_homing.initialize();

    m_claw.initialize();

    gpio_set_direction(
        Pins::START_BUTTON,
        GPIO_MODE_INPUT);

    gpio_pullup_en(
        Pins::START_BUTTON);

    gpio_set_direction(
        Pins::JOY_UP,
        GPIO_MODE_INPUT);

    gpio_set_direction(
        Pins::JOY_DOWN,
        GPIO_MODE_INPUT);

    gpio_set_direction(
        Pins::JOY_LEFT,
        GPIO_MODE_INPUT);

    gpio_set_direction(
        Pins::JOY_RIGHT,
        GPIO_MODE_INPUT);

    return true;
}

void MotionController::enableControl()
{
    m_controlEnabled = true;
}

void MotionController::disableControl()
{
    m_controlEnabled = false;

    m_xMotor.setMoving(false);

    m_yMotor.setMoving(false);
}

bool MotionController::isControlEnabled() const
{
    return m_controlEnabled;
}

void MotionController::update()
{
    m_homing.update();

    m_claw.update();

    bool buttonState = !gpio_get_level(Pins::START_BUTTON);
    if (buttonState &&
        !m_lastButtonState)
    {
        m_startPressed = true;

        printf("[BUTTON] Start Pressed\n");
    }  

    m_lastButtonState = buttonState;

    if (!m_controlEnabled)
    {
        return;
    }

    bool left =
        gpio_get_level(
            Pins::JOY_LEFT);

    bool right =
        gpio_get_level(
            Pins::JOY_RIGHT);

    bool up =
        gpio_get_level(
            Pins::JOY_UP);

    bool down =
        gpio_get_level(
            Pins::JOY_DOWN);

    if (left)
    {
        m_xMotor.setDirection(false);

        m_xMotor.setMoving(true);
    }
    else if (right)
    {
        m_xMotor.setDirection(true);

        m_xMotor.setMoving(true);
    }
    else
    {
        m_xMotor.setMoving(false);
    }

    if (up)
    {
        m_yMotor.setDirection(true);

        m_yMotor.setMoving(true);
    }
    else if (down)
    {
        m_yMotor.setDirection(false);

        m_yMotor.setMoving(true);
    }
    else
    {
        m_yMotor.setMoving(false);
    }

    m_xMotor.update();

    m_yMotor.update();
}

void MotionController::startHoming()
{
    m_homeReported = false;
    m_homing.start();
}

bool MotionController::isHomeFinished() const
{
    return
        m_homing.isFinished();
}

void MotionController::startDrop()
{
    m_dropReported = false;
    m_claw.start();
}

bool MotionController::isDropFinished() const
{
    return
        m_claw.isFinished();
}


bool MotionController::wasHomeCompleted()
{
    if (
        m_homing.isFinished() &&
        !m_homeReported)
    {
        m_homeReported = true;

        return true;
    }

    return false;
}

bool MotionController::wasStartPressed()
{
    if (!m_startPressed)
    {
        return false;
    }

    m_startPressed = false;

    return true;
}

bool MotionController::wasDropCompleted()
{
    if (
        m_claw.isFinished() &&
        !m_dropReported)
    {
        m_dropReported = true;

        return true;
    }

    return false;
}


