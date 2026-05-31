/**
 * ============================================================
 *  Máquina de Garra — v3
 * ============================================================
 *  Plataforma : ESP32 / ESP-IDF / PlatformIO (Espressif 32)
 *
 *  CAMBIOS v3:
 *    FIX: Lógica de límites NC corregida (era == 0, debe ser == 1)
 *         Con switch NC + pullup: sin tocar = LOW, al límite = HIGH
 *    FIX: Motor Z — aclarado flujo de botón (1er press inicia juego,
 *         2do press baja garra). Agregado mensaje en LCD para guiar.
 *    OK:  MOSFET 11.6V en base es CORRECTO — solenoide energizado
 *         mantiene garra abierta. Voltajes esperados:
 *           ~0 (0% duty) → garra ABIERTA en reposo / movimiento
 *           ~20V    (65% duty)  → resorte full → agarre WIN fuerte
 *           ~8V    (35% duty) → resorte parcial → agarre LOSE débil
 *
 *  Switches NC + pullup:
 *    No tocado (lejos del límite) : switch cerrado → pin LOW  → libre
 *    Tocado    (en el límite)     : switch abierto → pin HIGH → límite
 *
 *  Pines:
 *    Joystick  : UP=4, DOWN=5, LEFT=32, RIGHT=33, BTN_CLAW=35
 *    Motor X   : STEP=18, DIR=19
 *    Motor Y   : STEP=13, DIR=23
 *    Motor Z   : STEP=26, DIR=27
 *    Solenoide : GPIO=25 (MOSFET D4184)
 *    LCD I2C   : SDA=21, SCL=22  (20×4)
 *    DFPlayer  : TX=17, RX=16 (UART2)
 *    X_LIM_HOME: GPIO=14 (pullup interno)
 *    X_LIM_MAX : GPIO=15 (pullup interno)
 *    Y_LIM_HOME: GPIO=34 (pullup externo 10kΩ a 3.3V — INPUT ONLY)
 *    Y_LIM_MAX : GPIO=36 (pullup externo 10kΩ a 3.3V — INPUT ONLY)
 *    EXT_START : GPIO=39 (señal HIGH otra ESP32   — INPUT ONLY)
 *
 *  Solenoide NC — lógica (garra normalmente ABIERTA):
 *    duty > 0  →  contrarresta resorte  →  garra CERRADA, minimo para cerrar 10v aprox
 *    duty = 0  →  resorte libre         →  garra ABIERTA / totalmente abierta, floja
 *
 *  Organización SD DFPlayer:
 *    0001.mp3          → Victoria
 *    0002.mp3          → Derrota
 *    0003–0007.mp3     → Canciones del juego (5 pistas)
 * ============================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <esp_task_wdt.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_timer.h>
#include <esp_log.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "stepmotor (1).h"
#include "I2C_LCD.h"
#include "dfplayer.hpp"

static const char* TAG = "GARRA";

// ─────────────────────────────────────────────────────────────
//  PINES
// ─────────────────────────────────────────────────────────────
#define PIN_JOY_UP      GPIO_NUM_4
#define PIN_JOY_DOWN    GPIO_NUM_5
#define PIN_JOY_LEFT    GPIO_NUM_32
#define PIN_JOY_RIGHT   GPIO_NUM_33
#define PIN_BTN_CLAW    GPIO_NUM_35

#define PIN_X_STEP      GPIO_NUM_18
#define PIN_X_DIR       GPIO_NUM_19
#define PIN_Y_STEP      GPIO_NUM_13
#define PIN_Y_DIR       GPIO_NUM_23
#define PIN_Z_STEP      GPIO_NUM_26
#define PIN_Z_DIR       GPIO_NUM_27

#define PIN_MOSFET      GPIO_NUM_25

#define PIN_X_LIM_HOME  GPIO_NUM_14   // pullup interno
#define PIN_X_LIM_MAX   GPIO_NUM_15   // pullup interno
#define PIN_Y_LIM_HOME  GPIO_NUM_34   // INPUT ONLY — pullup externo 10kΩ a 3.3V
#define PIN_Y_LIM_MAX   GPIO_NUM_36   // INPUT ONLY — pullup externo 10kΩ a 3.3V
#define PIN_EXT_START   GPIO_NUM_39   // INPUT ONLY — señal otra ESP32

// ─────────────────────────────────────────────────────────────
//  LÍMITES NC (Normalmente Cerrado) + pullup
//
//  Con switch NC conectado entre pin y GND:
//    Lejos del límite : switch cerrado → pin a GND → LOW  (0) → libre
//    En el límite     : switch abre   → pullup     → HIGH (1) → LÍMITE
//
//  FIX v3: cambiado de == 0  a  == 1
// ─────────────────────────────────────────────────────────────
#define LIM_ACTIVO(pin)  (gpio_get_level(pin) == 1)

// Dirección hacia home en cada eje
// Si los motores regresan al revés, invertir false↔true aquí
#define HOME_DIR_X  false   // false = izquierda → home X
#define HOME_DIR_Y  false   // false = atrás     → home Y

// ─────────────────────────────────────────────────────────────
//  CONFIGURACIÓN — Motores
// ─────────────────────────────────────────────────────────────
#define STEP_DELAY_US    600
#define STEP_DELAY_Z_US  600
#define BTN_DEBOUNCE_US  50000ULL

#define Z_DIR_DOWN       true
#define Z_DIR_UP         false

#define CLAW_DOWN_US          (4000ULL * 1000ULL)
#define CLAW_GRAB_US          (2000ULL * 1000ULL)
#define CLAW_CLOSE_PAUSE_MS   300
#define CLAW_TOP_PAUSE_MS     300
#define CLAW_UP_US            (4000ULL * 1000ULL)
#define RESULT_SHOW_US        (4000ULL * 1000ULL)
#define GAME_DURATION_US   (20ULL * 1000ULL * 1000ULL)

// ─────────────────────────────────────────────────────────────
//  CONFIGURACIÓN — Solenoide PWM
//
//  Voltajes esperados con fuente ~23.2V:
//    SOL_ABIERTA_PCT 50% →  ~11.6V  garra abierta (reposo/movimiento)
//    SOL_CIERRE_WIN   0% →    0V    resorte full → agarre FUERTE (WIN)
//    SOL_CIERRE_LOSE 35% →   ~8V    resorte parcial → agarre DÉBIL (LOSE)
//
//  Ajustar SOL_ABIERTA_PCT si la garra no se mantiene bien abierta.
// ─────────────────────────────────────────────────────────────
#define LEDC_RESOLUTION   LEDC_TIMER_10_BIT
#define DUTY_MAX          1023
#define LEDC_FREQ_HZ      2000
#define LEDC_CANAL        LEDC_CHANNEL_0
#define LEDC_TIMER_SOL    LEDC_TIMER_0

#define SOL_ABIERTA_PCT   0   // % duty para mantener garra abierta
#define SOL_CIERRE_WIN     95   // WIN  : duty=0%  → resorte full → agarre fuerte
#define SOL_CIERRE_LOSE   45   // LOSE : duty=35% → resorte débil → agarre débil
#define PROB_GANAR        10   // 1/PROB_GANAR = 10% probabilidad de ganar

// ─────────────────────────────────────────────────────────────
//  CONFIGURACIÓN — MP3
// ─────────────────────────────────────────────────────────────
#define TRACK_WIN          1
#define TRACK_LOSE         2
#define TRACK_JUEGO_INI    3      // primer track de juego en SD
#define NUM_CANCIONES      5      // tracks 3–7
#define VOLUMEN            10
#define DUR_CANCION_US     (30ULL * 1000ULL * 1000ULL)

// ─────────────────────────────────────────────────────────────
//  ESTADOS
// ─────────────────────────────────────────────────────────────
typedef enum {
    GAME_ATTRACT,       // Bienvenida — espera botón o señal externa
    GAME_PLAYING,       // Juego activo 20 s — joystick habilitado
    GAME_CLAW_SEQ,      // Secuencia garra: baja → agarra → sube
    GAME_RESULT,        // Muestra WIN / LOSE (4 s)
    GAME_RETURN_HOME    // Regresa X luego Y a home por límites
} GameState;

typedef enum {
    CLAW_GOING_DOWN,
    CLAW_CLOSING,
    CLAW_GRABBING,
    CLAW_GOING_UP
} ClawSeqState;

typedef enum {
    HOME_MOVING_X,
    HOME_MOVING_Y,
    HOME_DONE
} HomeState;

// ─────────────────────────────────────────────────────────────
//  VARIABLES GLOBALES
// ─────────────────────────────────────────────────────────────
static GameState    gameState    = GAME_ATTRACT;
static ClawSeqState clawSeqState = CLAW_GOING_DOWN;
static HomeState    homeState    = HOME_MOVING_X;

static uint64_t     gameStateTs  = 0;
static uint64_t     clawSeqTs    = 0;
static uint64_t     songStartTs  = 0;
static uint64_t     lastBtnTime  = 0;

static bool         ganoJuego    = false;
static uint8_t      fuerzaSol    = SOL_CIERRE_LOSE;
static uint8_t      cancionIdx   = 0;
static int          lastSecsLeft = -1;

// ─────────────────────────────────────────────────────────────
//  HELPERS — GPIO
// ─────────────────────────────────────────────────────────────
static void configInputPullup(gpio_num_t pin) {
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
}

// Pines 34, 36, 39: INPUT ONLY, sin pullup interno disponible
static void configInputOnly(gpio_num_t pin) {
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT);
}

// ─────────────────────────────────────────────────────────────
//  LCD 20×4
// ─────────────────────────────────────────────────────────────
static void lcdMsg(I2C_LCD &lcd,
                   const char* l0,
                   const char* l1 = "                    ",
                   const char* l2 = "                    ",
                   const char* l3 = "                    ")
{
    char buf[90];
    snprintf(buf, sizeof(buf),
             "%-20.20s\n%-20.20s\n%-20.20s\n%-20.20s",
             l0, l1, l2, l3);
    lcd.printStr(buf);
}

// ─────────────────────────────────────────────────────────────
//  SOLENOIDE
// ─────────────────────────────────────────────────────────────
static inline uint32_t pctADuty(uint8_t pct) {
    return (DUTY_MAX * (uint32_t)(pct > 100 ? 100 : pct)) / 100;
}

static void solSetDuty(uint32_t duty) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CANAL, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CANAL);
}

// Garra ABIERTA — llamar en reposo, movimiento y descenso
static void solMantenerAbierta(void) {
    solSetDuty(pctADuty(SOL_ABIERTA_PCT));
}

// Garra CIERRA — llamar al fondo según resultado del dado
//   dutyCierrePct = SOL_CIERRE_WIN  (0%)  → resorte full → agarre fuerte
//   dutyCierrePct = SOL_CIERRE_LOSE (35%) → resorte débil → agarre débil
static void solCerrarConFuerza(uint8_t dutyCierrePct) {
    solSetDuty(pctADuty(dutyCierrePct));
    ESP_LOGI(TAG, "Solenoide cierre duty=%d%% | %s",
             dutyCierrePct,
             dutyCierrePct == SOL_CIERRE_WIN ? "AGARRE FUERTE (WIN)"
                                             : "agarre debil (LOSE)");
}

static void initLedc(void) {
    ledc_timer_config_t tc = {};
    tc.speed_mode      = LEDC_LOW_SPEED_MODE;
    tc.duty_resolution = LEDC_RESOLUTION;
    tc.timer_num       = LEDC_TIMER_SOL;
    tc.freq_hz         = LEDC_FREQ_HZ;
    tc.clk_cfg         = LEDC_AUTO_CLK;
    ledc_timer_config(&tc);

    ledc_channel_config_t cc = {};
    cc.gpio_num   = PIN_MOSFET;
    cc.speed_mode = LEDC_LOW_SPEED_MODE;
    cc.channel    = LEDC_CANAL;
    cc.intr_type  = LEDC_INTR_DISABLE;
    cc.timer_sel  = LEDC_TIMER_SOL;
    cc.duty       = 0;
    cc.hpoint     = 0;
    ledc_channel_config(&cc);
}

// ─────────────────────────────────────────────────────────────
//  MÚSICA
// ─────────────────────────────────────────────────────────────
static void playJuegoTrack(DFPlayer &mp3, uint8_t idx) {
    cancionIdx  = idx % NUM_CANCIONES;
    uint8_t trk = TRACK_JUEGO_INI + cancionIdx;
    mp3.playTrack(trk);
    songStartTs = (uint64_t)esp_timer_get_time();
    ESP_LOGI(TAG, "Cancion juego: track %d", trk);
}

static void updateMusica(DFPlayer &mp3) {
    if (((uint64_t)esp_timer_get_time() - songStartTs) >= DUR_CANCION_US) {
        playJuegoTrack(mp3, cancionIdx + 1);
    }
}

// ─────────────────────────────────────────────────────────────
//  SECUENCIA GARRA (no bloqueante)
// ─────────────────────────────────────────────────────────────
static void updateClawSeq(StepperMotor &motorZ, I2C_LCD &lcd,
                           DFPlayer &mp3, uint64_t now)
{
    switch (clawSeqState) {

        // ── Bajando con garra ABIERTA ─────────────────────────
        case CLAW_GOING_DOWN:
            if ((now - clawSeqTs) >= CLAW_DOWN_US) {
                motorZ.setMoving(false);

                // Dado de 10 caras
                int  dado = rand() % PROB_GANAR;
                ganoJuego = (dado == 0);
                fuerzaSol = ganoJuego ? SOL_CIERRE_WIN : SOL_CIERRE_LOSE;

                ESP_LOGI(TAG, "DADO: %d/9 → %s | cierre duty=%d%%",
                         dado,
                         ganoJuego ? "*** GANA! ***" : "pierde",
                         fuerzaSol);

                // Cerrar garra según resultado
                solCerrarConFuerza(fuerzaSol);

                lcdMsg(lcd,
                    ganoJuego ? " >> AGARRANDO!! <<  "
                              : " Intentando agarrar ",
                    ganoJuego ? " Fuerza: MAXIMA!    "
                              : " Fuerza: debil...   ",
                    "                    ",
                    "                    ");

                clawSeqState = CLAW_CLOSING;
                clawSeqTs    = now;
            }
            break;

        // ── Pausa mientras la garra se cierra completamente ─────
        case CLAW_CLOSING:
            if ((now - clawSeqTs) >= pdMS_TO_TICKS(CLAW_CLOSE_PAUSE_MS)) {
                clawSeqState = CLAW_GRABBING;
                clawSeqTs    = now;
            }
            break;

        // ── Espera con garra cerrada ──────────────────────────
        case CLAW_GRABBING:
            if ((now - clawSeqTs) >= CLAW_GRAB_US) {
                motorZ.setDirection(Z_DIR_UP);
                motorZ.setMoving(true);

                lcdMsg(lcd,
                    " Garra subiendo...  ",
                    "                    ",
                    "                    ",
                    "                    ");

                clawSeqState = CLAW_GOING_UP;
                clawSeqTs    = now;
            }
            break;

        // ── Subiendo — al llegar arriba: abre garra y resultado ──
        case CLAW_GOING_UP:
            if ((now - clawSeqTs) >= CLAW_UP_US) {
                motorZ.setMoving(false);
                vTaskDelay(pdMS_TO_TICKS(CLAW_TOP_PAUSE_MS));

                // Abrir garra → suelta el premio al cajón
                solMantenerAbierta();

                mp3.stop();
                vTaskDelay(pdMS_TO_TICKS(200));

                if (ganoJuego) {
                    mp3.playTrack(TRACK_WIN);
                    lcdMsg(lcd,
                        "********************",
                        "*  FELICIDADES!! :D*",
                        "*   GANASTE!!!     *",
                        "********************");
                    ESP_LOGI(TAG, "========== GANASTE!! ==========");
                } else {
                    mp3.playTrack(TRACK_LOSE);
                    lcdMsg(lcd,
                        "  No fue esta vez   ",
                        "    Animo...  :(    ",
                        "                    ",
                        "  Intenta de nuevo! ");
                    ESP_LOGI(TAG, "No ganaste esta vez.");
                }

                gameState   = GAME_RESULT;
                gameStateTs = (uint64_t)esp_timer_get_time();
            }
            break;
    }
}

// ─────────────────────────────────────────────────────────────
//  RETORNO A HOME — Guiado por límites NC
// ─────────────────────────────────────────────────────────────
static void startReturnHome(StepperMotor &motorX, StepperMotor &motorY,
                             I2C_LCD &lcd)
{
    ESP_LOGI(TAG, "Iniciando retorno a home...");
    lcdMsg(lcd,
        " Regresando a home  ",
        "   Por favor espera ",
        "                    ",
        "                    ");

    if (LIM_ACTIVO(PIN_X_LIM_HOME)) {
        // X ya en home → ir directo a Y
        ESP_LOGI(TAG, "X ya en home.");
        homeState = HOME_MOVING_Y;
        if (!LIM_ACTIVO(PIN_Y_LIM_HOME)) {
            motorY.setDirection(HOME_DIR_Y);
            motorY.setMoving(true);
        }
        // Si Y también está en home, updateReturnHome lo detecta inmediatamente
    } else {
        homeState = HOME_MOVING_X;
        motorX.setDirection(HOME_DIR_X);
        motorX.setMoving(true);
    }
}

static void updateReturnHome(StepperMotor &motorX, StepperMotor &motorY,
                              I2C_LCD &lcd)
{
    switch (homeState) {

        case HOME_MOVING_X:
            if (LIM_ACTIVO(PIN_X_LIM_HOME)) {
                motorX.setMoving(false);
                ESP_LOGI(TAG, "Home X alcanzado.");
                homeState = HOME_MOVING_Y;

                if (!LIM_ACTIVO(PIN_Y_LIM_HOME)) {
                    motorY.setDirection(HOME_DIR_Y);
                    motorY.setMoving(true);
                }
            }
            break;

        case HOME_MOVING_Y:
            if (LIM_ACTIVO(PIN_Y_LIM_HOME)) {
                motorY.setMoving(false);
                ESP_LOGI(TAG, "Home Y alcanzado. Retorno completo.");
                homeState    = HOME_DONE;
                lastSecsLeft = -1;
                gameState    = GAME_ATTRACT;
                lcdMsg(lcd,
                    " MAQUINA DE GARRA!  ",
                    "                    ",
                    "  Presiona boton    ",
                    "   para jugar! :)   ");
            }
            break;

        case HOME_DONE:
            if (gameState != GAME_ATTRACT) gameState = GAME_ATTRACT;
            break;
    }
}

// ─────────────────────────────────────────────────────────────
//  APP MAIN
// ─────────────────────────────────────────────────────────────
extern "C" void app_main(void) {
    esp_task_wdt_deinit();
    srand((unsigned int)esp_timer_get_time());

    initLedc();
    solMantenerAbierta();   // Garra ABIERTA desde el arranque

    StepperMotor motorX(PIN_X_STEP, PIN_X_DIR, STEP_DELAY_US);
    StepperMotor motorY(PIN_Y_STEP, PIN_Y_DIR, STEP_DELAY_US);
    StepperMotor motorZ(PIN_Z_STEP, PIN_Z_DIR, STEP_DELAY_Z_US);
    I2C_LCD      lcd;
    DFPlayer     mp3(UART_NUM_2, 17, 16);

    motorX.begin();
    motorY.begin();
    motorZ.begin();
    lcd.setup();

    if (mp3.begin(VOLUMEN) != ESP_OK) {
        ESP_LOGE(TAG, "DFPlayer no responde. Revisa TX/RX.");
    }

    // Joystick + botón garra (pullup interno)
    configInputPullup(PIN_JOY_UP);
    configInputPullup(PIN_JOY_DOWN);
    configInputPullup(PIN_JOY_LEFT);
    configInputPullup(PIN_JOY_RIGHT);
    configInputPullup(PIN_BTN_CLAW);

    // Límites X (pullup interno)
    configInputPullup(PIN_X_LIM_HOME);
    configInputPullup(PIN_X_LIM_MAX);

    // Límites Y y señal externa (INPUT ONLY — sin pullup interno)
    // PIN_Y_LIM_HOME y PIN_Y_LIM_MAX: conectar resistencia 10kΩ entre pin y 3.3V
    configInputOnly(PIN_Y_LIM_HOME);
    configInputOnly(PIN_Y_LIM_MAX);
    configInputOnly(PIN_EXT_START);

    ESP_LOGI(TAG, "============================================");
    ESP_LOGI(TAG, "  Maquina de Garra — Sistema listo");
    ESP_LOGI(TAG, "  Solenoide: %d%% duty en reposo (~%.1fV con 0V)",
             SOL_ABIERTA_PCT, 23.0f * SOL_ABIERTA_PCT / 100.0f);
    ESP_LOGI(TAG, "============================================");

    // LCD inicial
    lcdMsg(lcd,
        " MAQUINA DE GARRA!  ",
        "                    ",
        " Boton o señal ext  ",
        "   para jugar! :)   ");

    // Estados previos para detección de flancos
    bool prevBtnClaw  = (bool)gpio_get_level(PIN_BTN_CLAW);
    bool prevExtStart = (bool)gpio_get_level(PIN_EXT_START);

    bool movingX = false, movingY = false;
    bool dirX    = true,  dirY    = true;
    bool prevMovingX = false, prevMovingY = false;
    bool prevDirX    = true,  prevDirY    = true;

    gameState   = GAME_ATTRACT;
    gameStateTs = (uint64_t)esp_timer_get_time();

    // ─────────────────────────────────────────────────────────
    //  LOOP PRINCIPAL
    // ─────────────────────────────────────────────────────────
    while (1) {
        uint64_t now      = (uint64_t)esp_timer_get_time();
        bool     btnClaw  = (bool)gpio_get_level(PIN_BTN_CLAW);
        bool     extStart = (bool)gpio_get_level(PIN_EXT_START);

        // Límites — activos en HIGH (NC + pullup)
        bool xAtHome = LIM_ACTIVO(PIN_X_LIM_HOME);
        bool xAtMax  = LIM_ACTIVO(PIN_X_LIM_MAX);
        bool yAtHome = LIM_ACTIVO(PIN_Y_LIM_HOME);
        bool yAtMax  = LIM_ACTIVO(PIN_Y_LIM_MAX);

        switch (gameState) {

            // ═══════════════════════════════════════════════
            //  ATTRACT
            //  1er press botón  → inicia juego
            //  Flanco HIGH ext  → inicia juego
            // ═══════════════════════════════════════════════
            case GAME_ATTRACT: {
                bool btnEdge = (btnClaw == 0 && prevBtnClaw == 1 &&
                                (now - lastBtnTime) > BTN_DEBOUNCE_US);
                bool extEdge = (extStart == 1 && prevExtStart == 0);

                if (btnEdge || extEdge) {
                    if (btnEdge) lastBtnTime = now;

                    movingX      = false;
                    movingY      = false;
                    lastSecsLeft = -1;

                    playJuegoTrack(mp3, 0);

                    // Indicar en LCD que el botón ahora baja la garra
                    lcdMsg(lcd,
                        " ***  A JUGAR!  *** ",
                        " Mueve la garra!    ",
                        " Tiempo:  20 seg    ",
                        " [BTN] baja la garra");

                    gameState   = GAME_PLAYING;
                    gameStateTs = now;

                    ESP_LOGI(TAG, "JUEGO INICIADO — %s",
                             extEdge ? "señal externa" : "boton fisico");
                }
                break;
            }

            // ═══════════════════════════════════════════════
            //  PLAYING — Joystick con límites + countdown
            //  BTN_CLAW baja la garra
            // ═══════════════════════════════════════════════
            case GAME_PLAYING: {
                uint64_t elapsed  = now - gameStateTs;
                int      secsLeft = 20 - (int)(elapsed / 1000000ULL);
                if (secsLeft < 0) secsLeft = 0;

                // ── Eje X con límites NC ───────────────────
                if (gpio_get_level(PIN_JOY_RIGHT) == 0 && !xAtMax) {
                    dirX = true;  movingX = true;
                    motorX.setDirection(true);
                    motorX.setMoving(true);
                } else if (gpio_get_level(PIN_JOY_LEFT) == 0 && !xAtHome) {
                    dirX = false; movingX = true;
                    motorX.setDirection(false);
                    motorX.setMoving(true);
                } else {
                    movingX = false;
                    motorX.setMoving(false);
                }
                // Seguridad extra: detener si llega al límite en movimiento
                if (movingX &&  dirX && xAtMax)  { movingX = false; motorX.setMoving(false); }
                if (movingX && !dirX && xAtHome)  { movingX = false; motorX.setMoving(false); }

                // ── Eje Y con límites NC ───────────────────
                if (gpio_get_level(PIN_JOY_UP) == 0 && !yAtMax) {
                    dirY = true;  movingY = true;
                    motorY.setDirection(true);
                    motorY.setMoving(true);
                } else if (gpio_get_level(PIN_JOY_DOWN) == 0 && !yAtHome) {
                    dirY = false; movingY = true;
                    motorY.setDirection(false);
                    motorY.setMoving(true);
                } else {
                    movingY = false;
                    motorY.setMoving(false);
                }
                if (movingY &&  dirY && yAtMax)  { movingY = false; motorY.setMoving(false); }
                if (movingY && !dirY && yAtHome)  { movingY = false; motorY.setMoving(false); }

                // Log de cambios (solo cuando cambia)
                if (movingX != prevMovingX || (movingX && dirX != prevDirX))
                    ESP_LOGI(TAG, "Motor X: %s",
                             movingX ? (dirX ? "Derecha" : "Izquierda") : "Detenido");
                if (movingY != prevMovingY || (movingY && dirY != prevDirY))
                    ESP_LOGI(TAG, "Motor Y: %s",
                             movingY ? (dirY ? "Adelante" : "Atras") : "Detenido");
                prevMovingX = movingX; prevDirX = dirX;
                prevMovingY = movingY; prevDirY = dirY;

                // ── Bajar garra: botón o tiempo agotado ───
                bool btnGarra  = (btnClaw == 0 && prevBtnClaw == 1 &&
                                  (now - lastBtnTime) > BTN_DEBOUNCE_US);
                bool tiempoFin = (secsLeft <= 0);

                if (btnGarra || tiempoFin) {
                    if (btnGarra) lastBtnTime = now;

                    motorX.setMoving(false);
                    motorY.setMoving(false);
                    movingX = false;
                    movingY = false;

                    // Bajar con garra ABIERTA (solenoide mantiene abierta)
                    solMantenerAbierta();

                    gameState    = GAME_CLAW_SEQ;
                    clawSeqState = CLAW_GOING_DOWN;
                    clawSeqTs    = now;
                    motorZ.setDirection(Z_DIR_DOWN);
                    motorZ.setMoving(true);

                    lcdMsg(lcd,
                        tiempoFin ? " TIEMPO AGOTADO!    "
                                  : " Garra bajando...   ",
                        "                    ",
                        "                    ",
                        "                    ");

                    ESP_LOGI(TAG, "Garra: %s",
                             tiempoFin ? "tiempo agotado (auto)"
                                       : "boton presionado");
                }
                // ── Countdown — solo actualiza al cambiar el segundo ──
                else if (secsLeft != lastSecsLeft) {
                    lastSecsLeft = secsLeft;
                    char t[32];
                    snprintf(t, sizeof(t), " Tiempo: %2d seg     ", secsLeft);
                    lcdMsg(lcd,
                        " ***  JUEGO!  ***   ",
                        " Mueve la garra!    ",
                        t,
                        " [BTN] baja la garra");
                }

                if (gameState == GAME_PLAYING) updateMusica(mp3);
                break;
            }

            // ═══════════════════════════════════════════════
            //  CLAW_SEQ
            // ═══════════════════════════════════════════════
            case GAME_CLAW_SEQ:
                updateClawSeq(motorZ, lcd, mp3, now);
                break;

            // ═══════════════════════════════════════════════
            //  RESULT — 4 segundos
            // ═══════════════════════════════════════════════
            case GAME_RESULT:
                if ((now - gameStateTs) >= RESULT_SHOW_US) {
                    mp3.stop();
                    gameState = GAME_RETURN_HOME;
                    startReturnHome(motorX, motorY, lcd);
                }
                break;

            // ═══════════════════════════════════════════════
            //  RETURN_HOME — Guiado por límites NC
            // ═══════════════════════════════════════════════
            case GAME_RETURN_HOME:
              updateReturnHome(motorX, motorY, lcd);
                break;
        }

        prevBtnClaw  = btnClaw;
        prevExtStart = extStart;

        motorX.update();
        motorY.update();
        motorZ.update();
    }
}
