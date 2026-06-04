#include "motion/ClawController.hpp"

#include <stdint.h>

#include "config/Pins.hpp"

#include <driver/gpio.h>
#include <esp_timer.h>

namespace
{
    constexpr uint32_t STEP_DELAY_US =
        600;

    constexpr uint32_t Z_DROP_STEPS =
        3500;

    constexpr uint32_t Z_RAISE_STEPS =
        3500;

    constexpr uint32_t CLAW_CLOSE_TIME_MS =
        500;
}

static StepperMotor zMotor(
    Pins::Z_STEP,
    Pins::Z_DIR,
    STEP_DELAY_US);

bool ClawController::initialize()
{
    zMotor.begin();

    gpio_reset_pin(
        Pins::SOLENOID);

    gpio_set_direction(
        Pins::SOLENOID,
        GPIO_MODE_OUTPUT);

    gpio_set_level(
        Pins::SOLENOID,
        0);

    m_zMotor =
        &zMotor;

    return true;
}

void ClawController::start()
{
    m_stepCounter = 0;

    m_state =
        State::Lowering;

    m_zMotor->setDirection(
        true);

    printf(
        "[CLAW] Start Drop\n");
}

void ClawController::update()
{
    switch (m_state)
    {
        case State::Idle:
            break;

        case State::Lowering:

            m_zMotor->step();

            ++m_stepCounter;

            if (m_stepCounter >= Z_DROP_STEPS)
            {
                gpio_set_level(
                    Pins::SOLENOID,
                    1);

                m_grabStartTime =
                    esp_timer_get_time();

                m_state =
                    State::Grabbing;

                printf(
                    "[CLAW] Closed\n");
            }

            break;

        case State::Grabbing:

            if (
                (esp_timer_get_time() -
                 m_grabStartTime)
                 >
                 500000)
            {
                m_stepCounter = 0;

                m_zMotor->setDirection(
                    false);

                m_state =
                    State::Raising;

                printf(
                    "[CLAW] Raising\n");
            }

            break;

        case State::Raising:

            m_zMotor->step();

            ++m_stepCounter;

            if (
                m_stepCounter >=
                Z_RAISE_STEPS)
            {
                m_state =
                    State::Finished;

                printf(
                    "[CLAW] Finished\n");
            }

            break;

        case State::Finished:
            break;
    }
}

bool ClawController::isRunning() const
{
    return
        m_state != State::Idle &&
        m_state != State::Finished;
}

bool ClawController::isFinished() const
{
    return
        m_state ==
        State::Finished;
}