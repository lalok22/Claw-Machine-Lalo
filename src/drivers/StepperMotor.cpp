#include "drivers/StepperMotor.hpp"
#include <rom/ets_sys.h>   // ets_delay_us

StepperMotor::StepperMotor(gpio_num_t stepPin, gpio_num_t dirPin, uint32_t delayUs)
    : _stepPin(stepPin), _dirPin(dirPin),
      _stepDelayUs(delayUs), _lastTime(0),
      _moving(false), _direction(true)
{}

void StepperMotor::begin() {
    gpio_reset_pin(_stepPin);
    gpio_reset_pin(_dirPin);
    gpio_set_direction(_stepPin, GPIO_MODE_OUTPUT);
    gpio_set_direction(_dirPin,  GPIO_MODE_OUTPUT);
    gpio_set_level(_stepPin, 0);
    gpio_set_level(_dirPin,  0);

    _lastTime = esp_timer_get_time();
}

void StepperMotor::update() {
    if (!_moving) return;

    uint64_t now = esp_timer_get_time();

    if (now - _lastTime >= _stepDelayUs) {
        // Pulso STEP: HIGH → breve espera → LOW
        gpio_set_level(_stepPin, 1);
        ets_delay_us(5);           // mínimo 1 µs para A4988 / TB6600
        gpio_set_level(_stepPin, 0);

        _lastTime = now;
    }
}

void StepperMotor::setDirection(bool forward) {
    _direction = forward;
    gpio_set_level(_dirPin, forward ? 1 : 0);
    ets_delay_us(5);               // tiempo de setup DIR antes del siguiente STEP
}

void StepperMotor::step() {
    gpio_set_level(_stepPin, 1);
    ets_delay_us(5);               // pulso mínimo para STEP
    gpio_set_level(_stepPin, 0);
    _lastTime = esp_timer_get_time();
}

void StepperMotor::setMoving(bool moving) {
    _moving = moving;
}

void StepperMotor::setDelay(uint32_t delayUs) {
    _stepDelayUs = delayUs;
}

bool StepperMotor::isMoving() const {
    return _moving;
}
