#pragma once

#include "drivers/StepperMotor.hpp"

#include <stdint.h>

class ClawController
{
public:

    bool initialize();

    void start();

    void update();

    bool isRunning() const;

    bool isFinished() const;

private:

    enum class State
    {
        Idle,
        Lowering,
        Grabbing,
        Raising,
        Finished
    };

    State m_state =
        State::Idle;

    StepperMotor* m_zMotor =
        nullptr;

    uint32_t m_stepCounter = 0;

    uint64_t m_grabStartTime = 0;
};