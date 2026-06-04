#pragma once

#include <iostream>
#include <string>

class UartManager
{
public:

    bool initialize();

    bool send(
        const char* message);

    bool receive(
        char* buffer,
        size_t length);
};