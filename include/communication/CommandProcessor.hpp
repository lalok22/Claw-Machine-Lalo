#pragma once

class MotionController;

class CommandProcessor
{
public:

    bool initialize();

    void update(
        MotionController& controller);
};