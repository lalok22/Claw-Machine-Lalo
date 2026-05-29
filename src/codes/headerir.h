#pragma once

#include "driver/gpio.h"

// ============================================================
//  Configuración de pines GPIO para cada sensor IR
//  Monedas mexicanas: $1, $2, $5, $10
// ============================================================

// GPIOs seguros en ESP32 (evita GPIO 0, 1, 3, 6-11, 34-39 para output)
#define SENSOR_1_PESO    GPIO_NUM_13
#define SENSOR_2_PESOS   GPIO_NUM_12
#define SENSOR_5_PESOS   GPIO_NUM_14
#define SENSOR_10_PESOS  GPIO_NUM_27

#define NUM_SENSORES     4

// Tiempo mínimo entre detecciones por sensor (debounce en ms)
#define DEBOUNCE_MS      300

// Intervalo del resumen en el monitor (ms)
#define INTERVALO_RESUMEN_MS  5000
// En sensor_ir.hpp agrega:
#define UMBRAL_DETECCION    2000   // Ajusta este valor (0-4095)
                                   // Si baja de aquí = moneda detectada

// Estructura para pasar datos del ISR a la tarea via cola
typedef struct {
    uint8_t indice_sensor;  // 0-3
} evento_moneda_t;