#include "motion/HomingController.hpp"

#include "config/Pins.hpp"

#include <driver/gpio.h>

namespace
{
    constexpr uint32_t STEP_DELAY_US =
        600;

    static StepperMotor xMotor(
        Pins::X_STEP,
        Pins::X_DIR,
        STEP_DELAY_US);

    static StepperMotor yMotor(
        Pins::Y_STEP,
        Pins::Y_DIR,
        STEP_DELAY_US);
}

bool HomingController::initialize()
{
    xMotor.begin();

    yMotor.begin();

    gpio_set_direction(
        Pins::X_HOME,
        GPIO_MODE_INPUT);

    gpio_set_direction(
        Pins::Y_HOME,
        GPIO_MODE_INPUT);

    m_xMotor = &xMotor;

    m_yMotor = &yMotor;

    return true;
}

void HomingController::start()
{
    m_state =
        State::HomingX;

    m_xMotor->setDirection(
        false);

    m_xMotor->setMoving(
        true);

    printf(
        "[HOME] Starting\n");
}

void HomingController::update()
{
    switch (m_state)
    {
        case State::Idle:
            break;

        case State::HomingX:

            if (gpio_get_level(Pins::X_HOME))
            {
                m_xMotor->setMoving(
                    false);

                m_yMotor->setDirection(
                    false);

                m_yMotor->setMoving(
                    true);

                m_state =
                    State::HomingY;

                printf(
                    "[HOME] X complete\n");
            }

            break;

        case State::HomingY:

            if (gpio_get_level(Pins::Y_HOME))
            {
                m_yMotor->setMoving(
                    false);

                m_state =
                    State::Finished;

                printf(
                    "[HOME] Y complete\n");

                printf(
                    "[HOME] Finished\n");
            }

            break;

        case State::Finished:
            break;
    }

    m_xMotor->update();

    m_yMotor->update();
}

bool HomingController::isRunning() const
{
    return
        m_state != State::Idle &&
        m_state != State::Finished;
}

bool HomingController::isFinished() const
{
    return
        m_state ==
        State::Finished;
}