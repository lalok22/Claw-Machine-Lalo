#pragma once

#include "drivers/StepperMotor.hpp"
#include "motion/HomingController.hpp"
#include "motion/ClawController.hpp"

class MotionController
{
public:

    MotionController();

    bool initialize();

    void update();

    void enableControl();

    void disableControl();

    bool isControlEnabled() const;

    bool wasStartPressed();

    void startHoming();

    bool isHomeFinished() const;

    void startDrop();

    bool isDropFinished() const;

    bool wasHomeCompleted();

    bool wasDropCompleted();

private:

    StepperMotor m_xMotor;

    StepperMotor m_yMotor;

    HomingController m_homing;

    ClawController m_claw;

    bool m_controlEnabled = false;

    bool m_homeReported = false;

    bool m_dropReported = false;

    bool m_lastButtonState = false;

    bool m_startPressed = false;
};