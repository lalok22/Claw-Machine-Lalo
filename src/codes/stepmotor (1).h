#pragma once

#include <stdint.h>
#include <driver/gpio.h>
#include <esp_timer.h>

/**
 * StepperMotor
 * ─────────────────────────────────────────────────────────────
 * Clase no-bloqueante para drivers STEP/DIR (A4988, TB6600, DRV8825…)
 * Solo necesita 2 pines: STEP y DIR.
 *
 * Uso:
 *   StepperMotor motor(GPIO_NUM_18, GPIO_NUM_19, 800);
 *   motor.begin();
 *
 *   // En el loop:
 *   motor.setDirection(true);   // true = adelante, false = atrás
 *   motor.setMoving(true);      // arranca
 *   motor.update();             // llamar siempre en el loop
 */
class StepperMotor {
public:
    StepperMotor(gpio_num_t stepPin, gpio_num_t dirPin, uint32_t delayUs);

    void begin();                      // Configura GPIOs como salidas
    void update();                     // No-bloqueante: genera un pulso si toca
    void step();                       // Da un único pulso STEP inmediato
    void setDirection(bool forward);   // true = adelante / false = atrás
    void setMoving(bool moving);       // Arranca o detiene el motor
    void setDelay(uint32_t delayUs);   // Cambia velocidad en caliente
    bool isMoving() const;

private:
    gpio_num_t  _stepPin;
    gpio_num_t  _dirPin;
    uint32_t    _stepDelayUs;
    uint64_t    _lastTime;
    bool        _moving;
    bool        _direction;
};
