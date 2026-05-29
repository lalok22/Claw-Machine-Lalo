/**
 * ============================================================
 *  Máquina de Garra — Código Integrado con Máquina de Estados
 * ============================================================
 *  Plataforma  : ESP32
 *  Framework   : ESP-IDF / PlatformIO (Espressif 32)
 *
 *  Flujo de estados:
 *    GAME_ATTRACT → GAME_PLAYING → GAME_CLAW_SEQ
 *                 → GAME_RESULT  → GAME_RETURN_HOME
 *                 → GAME_ATTRACT (loop)
 *
 *  Probabilidad solenoide:
 *    1/10  (10%) → fuerza MÁXIMA → agarra el premio
 *    9/10  (90%) → fuerza DÉBIL  → no agarra (como en la realidad)
 *
 *  Organización de tracks en la SD del DFPlayer:
 *    0001.mp3  → Victoria (WIN)
 *    0002.mp3  → Derrota  (LOSE)
 *    0003.mp3  → Canción juego 1
 *    0004.mp3  → Canción juego 2
 *    0005.mp3  → Canción juego 3
 *    0006.mp3  → Canción juego 4
 *    0007.mp3  → Canción juego 5
 *
 *  Pines:
 *    Joystick  : UP=4, DOWN=5, LEFT=32, RIGHT=33, BTN_CLAW=35
 *    Motor X   : STEP=18, DIR=19
 *    Motor Y   : STEP=13, DIR=23
 *    Motor Z   : STEP=26, DIR=27
 *    Solenoide : GPIO=25 (MOSFET D4184)
 *    LCD I2C   : SDA=21, SCL=22  (20x4)
 *    DFPlayer  : TX=17, RX=16 (UART2)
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

#define PIN_MOSFET      GPIO_NUM_25   // ← Movido de 18 a 25 (conflicto con X_STEP)

// ─────────────────────────────────────────────────────────────
//  CONFIGURACIÓN — MOTORES
// ─────────────────────────────────────────────────────────────
#define STEP_DELAY_US       600
#define STEP_DELAY_Z_US     600
#define BTN_DEBOUNCE_US     50000ULL

#define Z_DIR_DOWN          true
#define Z_DIR_UP            false

// Tiempos de secuencia garra (microsegundos)
#define CLAW_DOWN_US        (4000ULL * 1000ULL)
#define CLAW_GRAB_US        (2000ULL * 1000ULL)
#define CLAW_UP_US          (4000ULL * 1000ULL)
#define RESULT_SHOW_US      (4000ULL * 1000ULL)   // 4 s mostrando resultado
#define GAME_DURATION_US    (20ULL * 1000ULL * 1000ULL)  // 20 s de juego

// ─────────────────────────────────────────────────────────────
//  CONFIGURACIÓN — SOLENOIDE PWM (LEDC)
// ─────────────────────────────────────────────────────────────
#define LEDC_RESOLUTION     LEDC_TIMER_10_BIT
#define DUTY_MAX            1023
#define LEDC_FREQ_HZ        2000
#define LEDC_CANAL          LEDC_CHANNEL_0
#define LEDC_TIMER_SOL      LEDC_TIMER_0

// Probabilidad: dado de 10 caras, solo "0" gana (10%)
#define PROB_GANAR          10    // rand() % PROB_GANAR == 0 → gana

// Fuerza del solenoide según resultado del dado
#define FUERZA_FUERTE_PCT   65    // 10% prob → fuerza máxima → agarra
#define FUERZA_DEBIL_PCT    15    // 90% prob → fuerza débil  → no agarra

// Rampeo de cierre suave
#define FUERZA_RAMPA_MIN    10
#define TIEMPO_RAMPA_MS     800
#define PASOS_RAMPA         40

// ─────────────────────────────────────────────────────────────
//  CONFIGURACIÓN — MP3 / DFPlayer
// ─────────────────────────────────────────────────────────────
#define TRACK_WIN           1     // 0001.mp3 → victoria
#define TRACK_LOSE          2     // 0002.mp3 → derrota
#define TRACK_JUEGO_INICIO  3     // 0003–0007.mp3 → canciones del juego
#define NUM_CANCIONES       5     // cantidad de canciones del juego (tracks 3–7)
#define VOLUMEN             25    // 0–30
#define DUR_CANCION_US      (30ULL * 1000ULL * 1000ULL)  // cambiar cada 30 s

// ─────────────────────────────────────────────────────────────
//  ESTADOS
// ─────────────────────────────────────────────────────────────
typedef enum {
    GAME_ATTRACT,       // Pantalla de bienvenida, espera botón
    GAME_PLAYING,       // Juego activo: 20 s, joystick habilitado
    GAME_CLAW_SEQ,      // Secuencia garra: baja → agarra → sube
    GAME_RESULT,        // Muestra resultado WIN/LOSE (4 s)
    GAME_RETURN_HOME    // Regresa garra a posición inicial
} GameState;

typedef enum {
    CLAW_GOING_DOWN,
    CLAW_GRABBING,
    CLAW_GOING_UP
} ClawSeqState;

typedef enum {
    HOME_MOVING_X,
    HOME_MOVING_Y,
    HOME_DONE
} HomeState;

// ─────────────────────────────────────────────────────────────
//  VARIABLES GLOBALES DE ESTADO
// ─────────────────────────────────────────────────────────────
static GameState    gameState       = GAME_ATTRACT;
static ClawSeqState clawSeqState    = CLAW_GOING_DOWN;
static HomeState    homeState       = HOME_MOVING_X;

static uint64_t     gameStateTs     = 0;
static uint64_t     clawSeqTs      = 0;
static uint64_t     songStartTs     = 0;
static uint64_t     lastBtnTime    = 0;

static bool         ganoJuego      = false;
static uint8_t      fuerzaSol      = FUERZA_DEBIL_PCT;

// Tracking de posición para retorno a home (en microsegundos netos)
static int64_t      posX_us        = 0;
static int64_t      posY_us        = 0;
static uint64_t     movStartX      = 0;
static uint64_t     movStartY      = 0;
static bool         wasMovingX     = false;
static bool         wasMovingY     = false;
static bool         wasDirX        = true;
static bool         wasDirY        = true;

// Para retorno a home
static uint64_t     homeTimeX_us   = 0;
static uint64_t     homeTimeY_us   = 0;
static uint64_t     homeMoveTs     = 0;

// Para canción y countdown
static uint8_t      cancionIdx     = 0;       // índice 0–(NUM_CANCIONES-1)
static int          lastSecsLeft   = -1;

// ─────────────────────────────────────────────────────────────
//  HELPERS — GPIO
// ─────────────────────────────────────────────────────────────
static void configInputPullup(gpio_num_t pin) {
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
}

// ─────────────────────────────────────────────────────────────
//  HELPERS — LCD 20x4
//  Usa lcd.printStr() con '\n' tal como en el código original.
//  Cada línea se rellena a 20 chars para limpiar residuos.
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
//  SOLENOIDE — Control PWM
// ─────────────────────────────────────────────────────────────
static inline uint32_t pctADuty(uint8_t pct) {
    return (DUTY_MAX * (uint32_t)(pct > 100 ? 100 : pct)) / 100;
}

static void solSetDuty(uint32_t duty) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CANAL, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CANAL);
}

static void solAbrir(uint8_t fuerzaPct) {
    solSetDuty(pctADuty(fuerzaPct));
    ESP_LOGI(TAG, "Solenoide ABIERTO %d%% duty", fuerzaPct);
}

// Cierre con rampeo suave (~800 ms, brevemente bloqueante).
// Es seguro aquí porque X/Y/Z ya están detenidos en este momento.
static void solCerrar(uint8_t fuerzaInicioPct) {
    uint32_t dI    = pctADuty(fuerzaInicioPct);
    uint32_t dF    = pctADuty(FUERZA_RAMPA_MIN);
    uint32_t msPaso = TIEMPO_RAMPA_MS / PASOS_RAMPA;

    for (int i = 0; i <= PASOS_RAMPA; i++) {
        solSetDuty(dI - ((dI - dF) * i / PASOS_RAMPA));
        vTaskDelay(pdMS_TO_TICKS(msPaso));
    }
    solSetDuty(0);
    ESP_LOGI(TAG, "Solenoide CERRADO");
}

static void initLedc(void) {
    ledc_timer_config_t tc = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_RESOLUTION,
        .timer_num       = LEDC_TIMER_SOL,
        .freq_hz         = LEDC_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&tc);

    ledc_channel_config_t cc = {
        .gpio_num   = PIN_MOSFET,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CANAL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER_SOL,
        .duty       = 0,
        .hpoint     = 0,
    };
    ledc_channel_config(&cc);
}

// ─────────────────────────────────────────────────────────────
//  MÚSICA — Canciones del juego (tracks 3 … 3+NUM_CANCIONES-1)
// ─────────────────────────────────────────────────────────────
static void playJuegoTrack(DFPlayer &mp3, uint8_t idx) {
    uint8_t track = TRACK_JUEGO_INICIO + (idx % NUM_CANCIONES);
    mp3.playTrack(track);
    songStartTs  = esp_timer_get_time();
    cancionIdx   = idx % NUM_CANCIONES;
    ESP_LOGI(TAG, "Cancion juego: track %d (idx %d)", track, cancionIdx);
}

static void updateMusica(DFPlayer &mp3) {
    uint64_t now = (uint64_t)esp_timer_get_time();
    if ((now - songStartTs) >= DUR_CANCION_US) {
        playJuegoTrack(mp3, cancionIdx + 1);   // siguiente canción
    }
}

// ─────────────────────────────────────────────────────────────
//  TRACKING DE POSICIÓN (para retorno a home sin encoders)
//  Acumula tiempo neto de movimiento en cada eje.
//  Positivo = derecha/adelante, Negativo = izquierda/atrás.
// ─────────────────────────────────────────────────────────────
static void trackPos(bool movX, bool movY, bool dX, bool dY, uint64_t now) {
    // Detectar INICIO de movimiento
    if (movX && !wasMovingX) movStartX = now;
    if (movY && !wasMovingY) movStartY = now;

    // Detectar FIN de movimiento → acumular tiempo
    if (!movX && wasMovingX) {
        int64_t dt = (int64_t)(now - movStartX);
        posX_us   += wasDirX ? dt : -dt;
    }
    if (!movY && wasMovingY) {
        int64_t dt = (int64_t)(now - movStartY);
        posY_us   += wasDirY ? dt : -dt;
    }

    wasMovingX = movX;  wasDirX = dX;
    wasMovingY = movY;  wasDirY = dY;
}

// ─────────────────────────────────────────────────────────────
//  INICIAR RETORNO A HOME
// ─────────────────────────────────────────────────────────────
static void startReturnHome(StepperMotor &motorX, StepperMotor &motorY,
                             I2C_LCD &lcd, uint64_t now)
{
    homeTimeX_us = (uint64_t)(posX_us > 0 ? posX_us : -posX_us);
    homeTimeY_us = (uint64_t)(posY_us > 0 ? posY_us : -posY_us);
    homeMoveTs   = now;
    homeState    = HOME_MOVING_X;

    ESP_LOGI(TAG, "Return home → X: %lld us | Y: %lld us", posX_us, posY_us);

    lcdMsg(lcd,
        " Regresando a home  ",
        "   Por favor espera ",
        "                    ",
        "                    ");

    if (homeTimeX_us > 0) {
        motorX.setDirection(posX_us > 0 ? false : true);  // inverso para regresar
        motorX.setMoving(true);
    } else {
        // Ya está en home X, saltar directo a Y
        homeState = HOME_MOVING_Y;
        if (homeTimeY_us > 0) {
            motorY.setDirection(posY_us > 0 ? false : true);
            motorY.setMoving(true);
        }
    }
}

// ─────────────────────────────────────────────────────────────
//  ACTUALIZAR RETORNO A HOME (no bloqueante)
// ─────────────────────────────────────────────────────────────
static void updateReturnHome(StepperMotor &motorX, StepperMotor &motorY,
                              I2C_LCD &lcd, uint64_t now)
{
    switch (homeState) {

        case HOME_MOVING_X:
            if ((now - homeMoveTs) >= homeTimeX_us) {
                motorX.setMoving(false);
                posX_us    = 0;
                homeState  = HOME_MOVING_Y;
                homeMoveTs = now;

                if (homeTimeY_us > 0) {
                    motorY.setDirection(posY_us > 0 ? false : true);
                    motorY.setMoving(true);
                }
            }
            break;

        case HOME_MOVING_Y:
            if ((now - homeMoveTs) >= homeTimeY_us) {
                motorY.setMoving(false);
                posY_us   = 0;
                homeState = HOME_DONE;

                // Resetear variables para el siguiente juego
                lastSecsLeft = -1;
                gameState    = GAME_ATTRACT;

                lcdMsg(lcd,
                    " MAQUINA DE GARRA!  ",
                    "                    ",
                    "  Presiona boton    ",
                    "   para jugar! :)   ");

                ESP_LOGI(TAG, "Home completo. Volviendo a ATTRACT.");
            }
            break;

        case HOME_DONE:
            break;
    }
}

// ─────────────────────────────────────────────────────────────
//  ACTUALIZAR SECUENCIA GARRA (no bloqueante, excepto rampeo)
// ─────────────────────────────────────────────────────────────
static void updateClawSeq(StepperMotor &motorZ, I2C_LCD &lcd,
                           DFPlayer &mp3, uint64_t now)
{
    switch (clawSeqState) {

        // ── 1. Bajando ───────────────────────────────────────
        case CLAW_GOING_DOWN:
            if ((now - clawSeqTs) >= CLAW_DOWN_US) {
                motorZ.setMoving(false);

                // ── DADO DE 10 CARAS ─────────────────────────
                // Solo una cara (0) activa la fuerza máxima → 10%
                int dado  = rand() % PROB_GANAR;
                ganoJuego = (dado == 0);
                fuerzaSol = ganoJuego ? FUERZA_FUERTE_PCT : FUERZA_DEBIL_PCT;

                ESP_LOGI(TAG, "DADO: %d/9 → %s | Solenoide: %d%%",
                         dado,
                         ganoJuego ? "*** GANA! FUERZA MAX ***" : "pierde (fuerza debil)",
                         fuerzaSol);

                solAbrir(fuerzaSol);

                if (ganoJuego) {
                    lcdMsg(lcd,
                        "  >> AGARRO!! <<    ",
                        " Fuerza: MAXIMA!    ",
                        " Sujetando objeto...",
                        "                    ");
                } else {
                    lcdMsg(lcd,
                        " Abriendo garra...  ",
                        " Fuerza: debil...   ",
                        " Sujetando...       ",
                        "                    ");
                }

                clawSeqState = CLAW_GRABBING;
                clawSeqTs    = now;
            }
            break;

        // ── 2. Agarrando (solenoide activo) ─────────────────
        case CLAW_GRABBING:
            if ((now - clawSeqTs) >= CLAW_GRAB_US) {
                // Cierre suave (~800 ms bloqueante — X/Y/Z detenidos)
                solCerrar(fuerzaSol);

                motorZ.setDirection(Z_DIR_UP);
                motorZ.setMoving(true);

                lcdMsg(lcd,
                    " Garra subiendo...  ",
                    "                    ",
                    "                    ",
                    "                    ");

                clawSeqState = CLAW_GOING_UP;
                // Recalcular 'now' tras el bloqueo del rampeo
                clawSeqTs    = (uint64_t)esp_timer_get_time();
            }
            break;

        // ── 3. Subiendo ──────────────────────────────────────
        case CLAW_GOING_UP:
            if ((now - clawSeqTs) >= CLAW_UP_US) {
                motorZ.setMoving(false);

                // Parar música del juego y poner canción de resultado
                mp3.stop();
                vTaskDelay(pdMS_TO_TICKS(300));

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
                        "    Animo... :(     ",
                        "                    ",
                        "  Intenta de nuevo! ");
                    ESP_LOGI(TAG, "No ganaste. Suerte la proxima.");
                }

                gameState   = GAME_RESULT;
                gameStateTs = (uint64_t)esp_timer_get_time();
            }
            break;
    }
}

// ─────────────────────────────────────────────────────────────
//  APP MAIN
// ─────────────────────────────────────────────────────────────
extern "C" void app_main(void) {
    esp_task_wdt_deinit();
    srand((unsigned int)esp_timer_get_time());  // Semilla aleatoria

    // ── Inicializar periféricos ──────────────────────────────
    initLedc();
    solSetDuty(0);  // Solenoide cerrado al arrancar (seguro)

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
        ESP_LOGE(TAG, "DFPlayer no responde. Revisa TX/RX y modulo.");
    }

    configInputPullup(PIN_JOY_UP);
    configInputPullup(PIN_JOY_DOWN);
    configInputPullup(PIN_JOY_LEFT);
    configInputPullup(PIN_JOY_RIGHT);
    configInputPullup(PIN_BTN_CLAW);
    //arturo

    ESP_LOGI(TAG, "============================================");
    ESP_LOGI(TAG, "  Maquina de Garra — Sistema listo");
    ESP_LOGI(TAG, "============================================");

    // ── Pantalla de bienvenida ───────────────────────────────
    lcdMsg(lcd,
        " MAQUINA DE GARRA!  ",
        "                    ",
        "  Presiona boton    ",
        "   para jugar! :)   ");

    // ── Variables de loop ────────────────────────────────────
    bool prevBtnClaw = (bool)gpio_get_level(PIN_BTN_CLAW);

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
        uint64_t now     = (uint64_t)esp_timer_get_time();
        bool     btnClaw = (bool)gpio_get_level(PIN_BTN_CLAW);

        switch (gameState) {

            // ═══════════════════════════════════════════════════
            //  ATTRACT — Pantalla de bienvenida
            // ═══════════════════════════════════════════════════
            case GAME_ATTRACT:
                if (btnClaw == 0 && prevBtnClaw == 1 &&
                    (now - lastBtnTime) > BTN_DEBOUNCE_US)
                {
                    lastBtnTime = now;

                    // Reset de variables de juego
                    posX_us      = 0;
                    posY_us      = 0;
                    wasMovingX   = false;
                    wasMovingY   = false;
                    lastSecsLeft = -1;
                    movingX      = false;
                    movingY      = false;

                    // Iniciar música del juego (track 3 primero)
                    playJuegoTrack(mp3, 0);

                    lcdMsg(lcd,
                        " ***  A JUGAR!  *** ",
                        " Mueve la garra!    ",
                        " Tiempo:  20 seg    ",
                        " [BTN] = soltar     ");

                    gameState   = GAME_PLAYING;
                    gameStateTs = now;

                    ESP_LOGI(TAG, "=========== JUEGO INICIADO ===========");
                }
                break;

            // ═══════════════════════════════════════════════════
            //  PLAYING — Juego activo (20 segundos)
            // ═══════════════════════════════════════════════════
            case GAME_PLAYING: {
                uint64_t elapsed    = now - gameStateTs;
                int      secsLeft   = 20 - (int)(elapsed / 1000000ULL);
                if (secsLeft < 0) secsLeft = 0;

                // ── Joystick X ──────────────────────────────
                if (gpio_get_level(PIN_JOY_RIGHT) == 0) {
                    dirX = true;  movingX = true;
                    motorX.setDirection(true);
                    motorX.setMoving(true);
                } else if (gpio_get_level(PIN_JOY_LEFT) == 0) {
                    dirX = false; movingX = true;
                    motorX.setDirection(false);
                    motorX.setMoving(true);
                } else {
                    movingX = false;
                    motorX.setMoving(false);
                }

                // ── Joystick Y ──────────────────────────────
                if (gpio_get_level(PIN_JOY_UP) == 0) {
                    dirY = true;  movingY = true;
                    motorY.setDirection(true);
                    motorY.setMoving(true);
                } else if (gpio_get_level(PIN_JOY_DOWN) == 0) {
                    dirY = false; movingY = true;
                    motorY.setDirection(false);
                    motorY.setMoving(true);
                } else {
                    movingY = false;
                    motorY.setMoving(false);
                }

                // Tracking posición para retorno a home
                trackPos(movingX, movingY, dirX, dirY, now);

                // Log cambios de motor (solo al cambiar)
                if (movingX != prevMovingX || (movingX && dirX != prevDirX)) {
                    ESP_LOGI(TAG, "Motor X: %s",
                             movingX ? (dirX ? "Derecha" : "Izquierda") : "Detenido");
                }
                if (movingY != prevMovingY || (movingY && dirY != prevDirY)) {
                    ESP_LOGI(TAG, "Motor Y: %s",
                             movingY ? (dirY ? "Adelante" : "Atras") : "Detenido");
                }
                prevMovingX = movingX; prevDirX = dirX;
                prevMovingY = movingY; prevDirY = dirY;

                // ── Botón: bajar garra ───────────────────────
                bool btnPresionado = (btnClaw == 0 && prevBtnClaw == 1 &&
                                      (now - lastBtnTime) > BTN_DEBOUNCE_US);
                bool tiempoAgotado = (secsLeft <= 0);

                if (btnPresionado || tiempoAgotado) {
                    if (btnPresionado) lastBtnTime = now;

                    // Finalizar tracking y detener X/Y
                    movingX = false; movingY = false;
                    motorX.setMoving(false);
                    motorY.setMoving(false);
                    trackPos(false, false, dirX, dirY, now);

                    // Iniciar secuencia garra
                    gameState    = GAME_CLAW_SEQ;
                    clawSeqState = CLAW_GOING_DOWN;
                    clawSeqTs    = now;

                    motorZ.setDirection(Z_DIR_DOWN);
                    motorZ.setMoving(true);

                    if (tiempoAgotado) {
                        lcdMsg(lcd,
                            " TIEMPO AGOTADO!    ",
                            " Garra bajando...   ",
                            "                    ",
                            "                    ");
                        ESP_LOGI(TAG, "Tiempo agotado — garra automatica");
                    } else {
                        lcdMsg(lcd,
                            " Garra bajando...   ",
                            "                    ",
                            "                    ",
                            "                    ");
                        ESP_LOGI(TAG, "Boton presionado — garra bajando");
                    }
                }
                // ── Countdown LCD (solo cuando cambia el segundo) ──
                else if (secsLeft != lastSecsLeft) {
                    lastSecsLeft = secsLeft;
                    char timeBuf[32];
                    snprintf(timeBuf, sizeof(timeBuf),
                             " Tiempo: %2d seg     ", secsLeft);
                    lcdMsg(lcd,
                        " ***  JUEGO!  ***   ",
                        " Mueve la garra!    ",
                        timeBuf,
                        " [BTN] = soltar     ");
                }

                // ── Rotar canciones ──────────────────────────
                if (gameState == GAME_PLAYING) {
                    updateMusica(mp3);
                }
                break;
            }

            // ═══════════════════════════════════════════════════
            //  CLAW_SEQ — Secuencia de la garra
            // ═══════════════════════════════════════════════════
            case GAME_CLAW_SEQ:
                updateClawSeq(motorZ, lcd, mp3, now);
                break;

            // ═══════════════════════════════════════════════════
            //  RESULT — Mostrar resultado (4 segundos)
            // ═══════════════════════════════════════════════════
            case GAME_RESULT:
                if ((now - gameStateTs) >= RESULT_SHOW_US) {
                    mp3.stop();
                    gameState = GAME_RETURN_HOME;
                    startReturnHome(motorX, motorY, lcd, now);
                }
                break;

            // ═══════════════════════════════════════════════════
            //  RETURN_HOME — Regresa X luego Y a posición inicial
            // ═══════════════════════════════════════════════════
            case GAME_RETURN_HOME:
                updateReturnHome(motorX, motorY, lcd, now);
                break;
        }

        prevBtnClaw = btnClaw;

        // ── Actualizar motores (siempre en cada iteración) ───
        motorX.update();
        motorY.update();
        motorZ.update();
    }
}
