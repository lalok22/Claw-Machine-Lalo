#include "motion/MotionController.hpp"
#include "communication/CommandProcessor.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

extern "C"
void app_main()
{
    MotionController motionController;

    CommandProcessor commandProcessor;

    motionController.initialize();

    commandProcessor.initialize();

    while (true)
    {
        commandProcessor.update(motionController);

        motionController.update();

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}