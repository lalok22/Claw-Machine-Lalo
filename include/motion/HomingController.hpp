#pragma once

#include "drivers/StepperMotor.hpp"

class HomingController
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

        HomingX,

        HomingY,

        Finished
    };

private:

    State m_state =
        State::Idle;

    StepperMotor* m_xMotor =
        nullptr;

    StepperMotor* m_yMotor =
        nullptr;
};