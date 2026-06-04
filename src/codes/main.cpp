/**
 * ============================================================
 *  Claw Machine — v5
 * ============================================================
 *  Platform  : ESP32 / ESP-IDF / PlatformIO (Espressif 32)
 *
 *  State flow:
 *    BOOT → HOMING → ATTRACT → PLAYING → CLAW_SEQ → RESULT → ATTRACT
 *
 *  Homing (auto on boot, independent of pin 39):
 *    Moves X to home limit, then Y to home limit.
 *    Ensures consistent start position regardless of shutdown point.
 *
 *  Music per state:
 *    ATTRACT   → track 0001
 *    PLAYING   → track 0002
 *    CLAW_SEQ  → track 0003
 *    RESULT    → track 0004 (lose) / track 0005 (win)
 *
 *  Claw sequence:
 *    Descend (open) → Close (dice roll) → Hold → Ascend →
 *    Return X to home → Return Y to home → Open (drop prize) → Result
 *
 *  Game start: rising edge LOW→HIGH on PIN_EXT_START (GPIO 39)
 *
 *  Pins:
 *    Joystick   UP=4  DOWN=5  LEFT=32  RIGHT=33  BTN=35
 *    Motor X    STEP=18  DIR=19
 *    Motor Y    STEP=13  DIR=23
 *    Motor Z    STEP=26  DIR=27
 *    Solenoid   GPIO=25  (MOSFET D4184)
 *    LCD I2C    SDA=21   SCL=22  (20x4)
 *    DFPlayer   TX=17    RX=16   (UART2)
 *    X_LIM_HOME GPIO=14  (internal pullup)
 *    X_LIM_MAX  GPIO=15  (internal pullup)
 *    Y_LIM_HOME GPIO=34  (INPUT ONLY — external 10kΩ pullup to 3.3V)
 *    Y_LIM_MAX  GPIO=36  (INPUT ONLY — external 10kΩ pullup to 3.3V)
 *    EXT_START  GPIO=39  (INPUT ONLY — HIGH signal from other ESP32)
 *
 *  NC limit switches + pullup:
 *    Away from limit : switch closed → pin LOW  (0) → free
 *    At limit        : switch open   → pin HIGH (1) → limit active
 *
 *  Solenoid NC (claw normally OPEN):
 *    duty =  0% → no force   → claw OPEN
 *    duty = 95% → max force  → claw CLOSED strong (WIN  10%)
 *    duty = 45% → half force → claw CLOSED weak   (LOSE 90%)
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

static const char* TAG = "CLAW";

// ─────────────────────────────────────────────────────────────
//  PINS
// ─────────────────────────────────────────────────────────────
#define PIN_JOY_UP      GPIO_NUM_4
#define PIN_JOY_DOWN    GPIO_NUM_5
#define PIN_JOY_LEFT    GPIO_NUM_32
#define PIN_JOY_RIGHT   GPIO_NUM_33
#define PIN_BTN_CLAW    GPIO_NUM_2

#define PIN_X_STEP      GPIO_NUM_18
#define PIN_X_DIR       GPIO_NUM_19
#define PIN_Y_STEP      GPIO_NUM_13
#define PIN_Y_DIR       GPIO_NUM_23
#define PIN_Z_STEP      GPIO_NUM_26
#define PIN_Z_DIR       GPIO_NUM_27

#define PIN_SOLENOID    GPIO_NUM_25

#define PIN_X_LIM_HOME  GPIO_NUM_14   // internal pullup
#define PIN_X_LIM_MAX   GPIO_NUM_15   // internal pullup
#define PIN_Y_LIM_HOME  GPIO_NUM_34   // INPUT ONLY — external 10kΩ to 3.3V
#define PIN_Y_LIM_MAX   GPIO_NUM_36   // INPUT ONLY — external 10kΩ to 3.3V
#define PIN_EXT_START   GPIO_NUM_39   // INPUT ONLY — signal from other ESP32

// NC switch + pullup: free = LOW(0), at limit = HIGH(1)
#define LIM_ACTIVE(pin)  (gpio_get_level(pin) == 1)

// Home direction per axis — swap false/true if motor runs backwards
#define HOME_DIR_X  false
#define HOME_DIR_Y  false

#define Z_DIR_DOWN  true
#define Z_DIR_UP    false

// ─────────────────────────────────────────────────────────────
//  TIMING
// ─────────────────────────────────────────────────────────────
#define STEP_DELAY_US       600
#define STEP_DELAY_Z_US     600
#define BTN_DEBOUNCE_US     50000ULL

#define CLAW_DOWN_US        (4000ULL * 1000ULL)   // 4 s descending
#define CLAW_CLOSE_WAIT_US  (300ULL  * 1000ULL)   // 0.3 s solenoid settle
#define CLAW_HOLD_US        (2000ULL * 1000ULL)   // 2 s holding
#define CLAW_UP_US          (4000ULL * 1000ULL)   // 4 s ascending
#define RESULT_SHOW_US      (4000ULL * 1000ULL)   // 4 s showing result
#define GAME_DURATION_US    (20ULL * 1000ULL * 1000ULL)  // 20 s game

// ─────────────────────────────────────────────────────────────
//  SOLENOID  (LEDC PWM)
// ─────────────────────────────────────────────────────────────
#define LEDC_RESOLUTION  LEDC_TIMER_10_BIT
#define DUTY_MAX         1023
#define LEDC_FREQ_HZ     2000
#define LEDC_CHANNEL     LEDC_CHANNEL_0
#define LEDC_TIMER       LEDC_TIMER_0

#define SOL_OPEN_PCT     0    // claw open  (resting state)
#define SOL_CLOSE_WIN    70   // WIN  strong grip (10% prob)
#define SOL_CLOSE_LOSE   45   // LOSE weak   grip (90% prob)
#define WIN_PROBABILITY  10   // 1 in WIN_PROBABILITY

// ─────────────────────────────────────────────────────────────
//  MUSIC TRACKS (DFPlayer SD card)
// ─────────────────────────────────────────────────────────────
#define TRACK_ATTRACT   1   // 0001.mp3
#define TRACK_PLAYING   2   // 0002.mp3
#define TRACK_CLAW      3   // 0003.mp3
#define TRACK_LOSE      4   // 0004.mp3
#define TRACK_WIN       5   // 0005.mp3
#define VOLUME          25

// ─────────────────────────────────────────────────────────────
//  STATE MACHINES
// ─────────────────────────────────────────────────────────────
typedef enum {
    STATE_HOMING,    // auto-home on boot (independent of pin 39)
    STATE_ATTRACT,   // idle — waiting for external signal
    STATE_PLAYING,   // active game — joystick enabled, 20 s countdown
    STATE_CLAW,      // full claw sequence
    STATE_RESULT     // display win/lose result
} GameState;

typedef enum {
    HOMING_X,        // moving X axis to home limit
    HOMING_Y,        // moving Y axis to home limit
    HOMING_DONE      // both axes at home
} HomingState;

typedef enum {
    CLAW_DESCEND,    // Z going down, claw open
    CLAW_CLOSE_WAIT, // short pause after solenoid fires
    CLAW_HOLD,       // holding at bottom
    CLAW_ASCEND,     // Z going up, claw closed
    CLAW_HOME_X,     // returning X to home (claw still closed)
    CLAW_HOME_Y      // returning Y to home → open claw → result
} ClawState;

// ─────────────────────────────────────────────────────────────
//  GLOBAL STATE VARIABLES
// ─────────────────────────────────────────────────────────────
static GameState  gameState   = STATE_HOMING;
static HomingState homingState = HOMING_X;
static ClawState  clawState   = CLAW_DESCEND;

static uint64_t   stateTs     = 0;   // timestamp of last state entry
static uint64_t   clawTs      = 0;   // timestamp of last claw sub-state
static uint64_t   lastBtnTs   = 0;   // last valid button press

static bool       playerWon   = false;
static uint8_t    solDuty     = SOL_CLOSE_LOSE;
static int        lastSecs    = -1;

// ─────────────────────────────────────────────────────────────
//  GPIO HELPERS
// ─────────────────────────────────────────────────────────────
static void configInput(gpio_num_t pin) {
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
}

// For INPUT-ONLY pins (34, 36, 39) — no internal pullup available
static void configInputRaw(gpio_num_t pin) {
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT);
}

// ─────────────────────────────────────────────────────────────
//  LCD 20x4
//  Each line is padded/truncated to exactly 20 chars so previous
//  content is always fully overwritten.
// ─────────────────────────────────────────────────────────────
static void lcdPrint(I2C_LCD &lcd,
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
//  SOLENOID
// ─────────────────────────────────────────────────────────────
static inline uint32_t pctToDuty(uint8_t pct) {
    return (DUTY_MAX * (uint32_t)(pct > 100 ? 100 : pct)) / 100;
}

static void solSetDuty(uint32_t duty) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL);
}

static void solOpen(void) {
    solSetDuty(pctToDuty(SOL_OPEN_PCT));
}

static void solClose(uint8_t pct) {
    solSetDuty(pctToDuty(pct));
    ESP_LOGI(TAG, "[SOLENOID] %d%% → %s",
             pct, pct >= SOL_CLOSE_WIN ? "STRONG grip (WIN)" : "weak grip (LOSE)");
}

static void initPWM(void) {
    ledc_timer_config_t tc = {};
    tc.speed_mode      = LEDC_LOW_SPEED_MODE;
    tc.duty_resolution = LEDC_RESOLUTION;
    tc.timer_num       = LEDC_TIMER;
    tc.freq_hz         = LEDC_FREQ_HZ;
    tc.clk_cfg         = LEDC_AUTO_CLK;
    ledc_timer_config(&tc);

    ledc_channel_config_t cc = {};
    cc.gpio_num   = PIN_SOLENOID;
    cc.speed_mode = LEDC_LOW_SPEED_MODE;
    cc.channel    = LEDC_CHANNEL;
    cc.intr_type  = LEDC_INTR_DISABLE;
    cc.timer_sel  = LEDC_TIMER;
    cc.duty       = 0;
    cc.hpoint     = 0;
    ledc_channel_config(&cc);
}

// ─────────────────────────────────────────────────────────────
//  HOMING — Start (called once before loop)
// ─────────────────────────────────────────────────────────────
static void startHoming(StepperMotor &motorX, StepperMotor &motorY,
                         I2C_LCD &lcd)
{
    ESP_LOGI(TAG, "[HOMING] Starting auto-homing...");
    lcdPrint(lcd,
        "   CLAW MACHINE!    ",
        "   Initializing...  ",
        "   Homing X...      ",
        "                    ");

    homingState = HOMING_X;

    if (!LIM_ACTIVE(PIN_X_LIM_HOME)) {
        motorX.setDirection(HOME_DIR_X);
        motorX.setMoving(true);
        ESP_LOGI(TAG, "[HOMING] Moving X to home...");
    } else {
        // X already at home — skip to Y
        ESP_LOGI(TAG, "[HOMING] X at home already.");
        homingState = HOMING_Y;
        lcdPrint(lcd,
            "   CLAW MACHINE!    ",
            "   Initializing...  ",
            "   Homing Y...      ",
            "                    ");
        if (!LIM_ACTIVE(PIN_Y_LIM_HOME)) {
            motorY.setDirection(HOME_DIR_Y);
            motorY.setMoving(true);
            ESP_LOGI(TAG, "[HOMING] Moving Y to home...");
        }
    }
}

// ─────────────────────────────────────────────────────────────
//  HOMING — Update (called every loop iteration in STATE_HOMING)
// ─────────────────────────────────────────────────────────────
static void updateHoming(StepperMotor &motorX, StepperMotor &motorY,
                          I2C_LCD &lcd, DFPlayer &mp3)
{
    switch (homingState) {

        case HOMING_X:
            if (LIM_ACTIVE(PIN_X_LIM_HOME)) {
                motorX.setMoving(false);
                ESP_LOGI(TAG, "[HOMING] X done. Moving Y...");
                lcdPrint(lcd,
                    "   CLAW MACHINE!    ",
                    "   Initializing...  ",
                    "   Homing Y...      ",
                    "                    ");
                homingState = HOMING_Y;
                if (!LIM_ACTIVE(PIN_Y_LIM_HOME)) {
                    motorY.setDirection(HOME_DIR_Y);
                    motorY.setMoving(true);
                }
            }
            break;

        case HOMING_Y:
            if (LIM_ACTIVE(PIN_Y_LIM_HOME)) {
                motorY.setMoving(false);
                ESP_LOGI(TAG, "[HOMING] Complete. System ready.");
                homingState = HOMING_DONE;
                gameState   = STATE_ATTRACT;

                mp3.playTrack(TRACK_ATTRACT);
                lcdPrint(lcd,
                    "   CLAW MACHINE!    ",
                    "                    ",
                    "    Waiting...      ",
                    "                    ");
                ESP_LOGI(TAG, "[ATTRACT] Waiting for signal...");
            }
            break;

        case HOMING_DONE:
            // Safety — should not stay here
            if (gameState == STATE_HOMING) gameState = STATE_ATTRACT;
            break;
    }
}

// ─────────────────────────────────────────────────────────────
//  CLAW SEQUENCE — Update (non-blocking)
// ─────────────────────────────────────────────────────────────
static void updateClaw(StepperMotor &motorX, StepperMotor &motorY,
                        StepperMotor &motorZ, I2C_LCD &lcd,
                        DFPlayer &mp3, uint64_t now)
{
    switch (clawState) {

        // ── Z descends, claw OPEN ─────────────────────────────
        case CLAW_DESCEND:
            if ((now - clawTs) >= CLAW_DOWN_US) {
                motorZ.setMoving(false);

                // 10-sided dice — determines grip force
                int  roll   = rand() % WIN_PROBABILITY;
                playerWon   = (roll == 0);
                solDuty     = playerWon ? SOL_CLOSE_WIN : SOL_CLOSE_LOSE;

                ESP_LOGI(TAG, "[DICE] Roll=%d → %s | duty=%d%%",
                         roll, playerWon ? "WIN!" : "lose", solDuty);

                solClose(solDuty);

                lcdPrint(lcd,
                    playerWon ? " >>  GRABBING!!  << " : "  Attempting grab... ",
                    playerWon ? "  Force: MAXIMUM!   " : "  Force: weak...    ");

                clawState = CLAW_CLOSE_WAIT;
                clawTs    = now;
            }
            break;

        // ── Brief pause for solenoid to settle ───────────────
        case CLAW_CLOSE_WAIT:
            if ((now - clawTs) >= CLAW_CLOSE_WAIT_US) {
                clawState = CLAW_HOLD;
                clawTs    = now;
            }
            break;

        // ── Hold at bottom ────────────────────────────────────
        case CLAW_HOLD:
            if ((now - clawTs) >= CLAW_HOLD_US) {
                motorZ.setDirection(Z_DIR_UP);
                motorZ.setMoving(true);
                lcdPrint(lcd, "   Claw ascending...  ");
                clawState = CLAW_ASCEND;
                clawTs    = now;
            }
            break;

        // ── Z ascends, claw CLOSED (carrying prize) ───────────
        case CLAW_ASCEND:
            if ((now - clawTs) >= CLAW_UP_US) {
                motorZ.setMoving(false);
                lcdPrint(lcd,
                    "  Moving to home... ",
                    "  Claw closed...    ");

                // Move X to home (claw stays closed to keep prize)
                if (!LIM_ACTIVE(PIN_X_LIM_HOME)) {
                    motorX.setDirection(HOME_DIR_X);
                    motorX.setMoving(true);
                    clawState = CLAW_HOME_X;
                } else {
                    // X already at home — go straight to Y
                    clawState = CLAW_HOME_Y;
                    if (!LIM_ACTIVE(PIN_Y_LIM_HOME)) {
                        motorY.setDirection(HOME_DIR_Y);
                        motorY.setMoving(true);
                    }
                }
            }
            break;

        // ── Return X to home (claw still closed) ─────────────
        case CLAW_HOME_X:
            if (LIM_ACTIVE(PIN_X_LIM_HOME)) {
                motorX.setMoving(false);
                ESP_LOGI(TAG, "[RETURN] X home.");
                clawState = CLAW_HOME_Y;
                if (!LIM_ACTIVE(PIN_Y_LIM_HOME)) {
                    motorY.setDirection(HOME_DIR_Y);
                    motorY.setMoving(true);
                }
            }
            break;

        // ── Return Y to home → open claw → show result ───────
        case CLAW_HOME_Y:
            if (LIM_ACTIVE(PIN_Y_LIM_HOME)) {
                motorY.setMoving(false);
                ESP_LOGI(TAG, "[RETURN] Y home. Opening claw.");

                // Open claw — prize drops into chute
                solOpen();
                vTaskDelay(pdMS_TO_TICKS(300));

                // Stop game music, play result track
                mp3.stop();
                vTaskDelay(pdMS_TO_TICKS(100));

                if (playerWon) {
                    mp3.playTrack(TRACK_WIN);
                    lcdPrint(lcd,
                        "********************",
                        "* CONGRATULATIONS! *",
                        "*   YOU WIN!!  :D  *",
                        "********************");
                    ESP_LOGI(TAG, "[RESULT] WIN!");
                } else {
                    mp3.playTrack(TRACK_LOSE);
                    lcdPrint(lcd,
                        "  Not this time...  ",
                        "    Keep trying!    ",
                        "                    ",
                        "  Better luck next! ");
                    ESP_LOGI(TAG, "[RESULT] Lose.");
                }

                gameState = STATE_RESULT;
                stateTs   = (uint64_t)esp_timer_get_time();
            }
            break;
    }
}

// ─────────────────────────────────────────────────────────────
//  APP MAIN
// ─────────────────────────────────────────────────────────────
extern "C" void app_main(void) {
    esp_task_wdt_deinit();
    srand((unsigned int)esp_timer_get_time());

    initPWM();
    solOpen();   // Claw OPEN from power-on

    StepperMotor motorX(PIN_X_STEP, PIN_X_DIR, STEP_DELAY_US);
    StepperMotor motorY(PIN_Y_STEP, PIN_Y_DIR, STEP_DELAY_US);
    StepperMotor motorZ(PIN_Z_STEP, PIN_Z_DIR, STEP_DELAY_Z_US);
    I2C_LCD      lcd;
    DFPlayer     mp3(UART_NUM_2, 17, 16);

    motorX.begin();
    motorY.begin();
    motorZ.begin();
    lcd.setup();

    if (mp3.begin(VOLUME) != ESP_OK) {
        ESP_LOGE(TAG, "DFPlayer not responding. Check TX/RX wiring.");
    }

    // Internal pullup pins
    configInput(PIN_JOY_UP);
    configInput(PIN_JOY_DOWN);
    configInput(PIN_JOY_LEFT);
    configInput(PIN_JOY_RIGHT);
    configInput(PIN_BTN_CLAW);
    configInput(PIN_X_LIM_HOME);
    configInput(PIN_X_LIM_MAX);

    // INPUT-ONLY pins (34, 36, 39) — no internal pullup
    configInputRaw(PIN_Y_LIM_HOME);  // needs external 10kΩ to 3.3V
    configInputRaw(PIN_Y_LIM_MAX);   // needs external 10kΩ to 3.3V
    configInputRaw(PIN_EXT_START);   // driven by other ESP32

    ESP_LOGI(TAG, "============================================");
    ESP_LOGI(TAG, "  Claw Machine v5 — Booting");
    ESP_LOGI(TAG, "============================================");

    // ── Auto-homing on boot ──────────────────────────────────
    gameState = STATE_HOMING;
    startHoming(motorX, motorY, lcd);

    bool prevBtn = (bool)gpio_get_level(PIN_BTN_CLAW);
    bool prevExt = (bool)gpio_get_level(PIN_EXT_START);

    bool movingX = false, movingY = false;
    bool dirX = true, dirY = true;
    bool prevMovingX = false, prevMovingY = false;
    bool prevDirX = true, prevDirY = true;

    stateTs = (uint64_t)esp_timer_get_time();

    // ─────────────────────────────────────────────────────────
    //  MAIN LOOP
    // ─────────────────────────────────────────────────────────
    while (1) {
        uint64_t now = (uint64_t)esp_timer_get_time();
        bool     btn = (bool)gpio_get_level(PIN_BTN_CLAW);
        bool     ext = (bool)gpio_get_level(PIN_EXT_START);

        bool xHome = LIM_ACTIVE(PIN_X_LIM_HOME);
        bool xMax  = LIM_ACTIVE(PIN_X_LIM_MAX);
        bool yHome = LIM_ACTIVE(PIN_Y_LIM_HOME);
        bool yMax  = LIM_ACTIVE(PIN_Y_LIM_MAX);

        switch (gameState) {

            // ═══════════════════════════════════════════════
            //  HOMING — Auto-home on boot
            //  Not triggered by pin 39 — runs automatically.
            // ═══════════════════════════════════════════════
            case STATE_HOMING:
                updateHoming(motorX, motorY, lcd, mp3);
                break;

            // ═══════════════════════════════════════════════
            //  ATTRACT — Idle screen, waiting for signal
            //  Track 0001 playing.
            // ═══════════════════════════════════════════════
            case STATE_ATTRACT: {
                // Rising edge LOW→HIGH on pin 39
                bool extEdge = (ext == 1 && prevExt == 0);
                if (extEdge) {
                    movingX  = false;
                    movingY  = false;
                    lastSecs = -1;

                    mp3.stop();
                    vTaskDelay(pdMS_TO_TICKS(50));
                    mp3.playTrack(TRACK_PLAYING);

                    lcdPrint(lcd,
                        " ***  GAME ON!  *** ",
                        "  Move the claw!    ",
                        "  Time:   20 sec    ",
                        "  [BTN] drop claw   ");

                    gameState = STATE_PLAYING;
                    stateTs   = now;
                    ESP_LOGI(TAG, "[PLAYING] Game started.");
                }
                break;
            }

            // ═══════════════════════════════════════════════
            //  PLAYING — Joystick + limit switches + countdown
            //  Track 0002 playing.
            // ═══════════════════════════════════════════════
            case STATE_PLAYING: {
                int secs = 20 - (int)((now - stateTs) / 1000000ULL);
                if (secs < 0) secs = 0;

                // ── X axis with limit protection ────────────
                if      (gpio_get_level(PIN_JOY_RIGHT) == 0 && !xMax)  { dirX = true;  movingX = true;  motorX.setDirection(true);  motorX.setMoving(true); }
                else if (gpio_get_level(PIN_JOY_LEFT)  == 0 && !xHome) { dirX = false; movingX = true;  motorX.setDirection(false); motorX.setMoving(true); }
                else                                                      { movingX = false; motorX.setMoving(false); }
                if (movingX &&  dirX && xMax)  { movingX = false; motorX.setMoving(false); }
                if (movingX && !dirX && xHome) { movingX = false; motorX.setMoving(false); }

                // ── Y axis with limit protection ────────────
                if      (gpio_get_level(PIN_JOY_UP)   == 0 && !yMax)  { dirY = true;  movingY = true;  motorY.setDirection(true);  motorY.setMoving(true); }
                else if (gpio_get_level(PIN_JOY_DOWN)  == 0 && !yHome) { dirY = false; movingY = true;  motorY.setDirection(false); motorY.setMoving(true); }
                else                                                      { movingY = false; motorY.setMoving(false); }
                if (movingY &&  dirY && yMax)  { movingY = false; motorY.setMoving(false); }
                if (movingY && !dirY && yHome) { movingY = false; motorY.setMoving(false); }

                // Motor change log
                if (movingX != prevMovingX || (movingX && dirX != prevDirX))
                    ESP_LOGI(TAG, "[X] %s", movingX ? (dirX ? "Right" : "Left") : "Stop");
                if (movingY != prevMovingY || (movingY && dirY != prevDirY))
                    ESP_LOGI(TAG, "[Y] %s", movingY ? (dirY ? "Fwd" : "Back") : "Stop");
                prevMovingX = movingX; prevDirX = dirX;
                prevMovingY = movingY; prevDirY = dirY;

                // ── Drop claw: button or time up ────────────
                bool btnDrop  = (btn == 0 && prevBtn == 1 &&
                                 (now - lastBtnTs) > BTN_DEBOUNCE_US);
                bool timeUp   = (secs <= 0);

                if (btnDrop || timeUp) {
                    if (btnDrop) lastBtnTs = now;

                    motorX.setMoving(false);
                    motorY.setMoving(false);
                    movingX = false;
                    movingY = false;

                    solOpen();  // claw open while descending

                    mp3.stop();
                    vTaskDelay(pdMS_TO_TICKS(50));
                    mp3.playTrack(TRACK_CLAW);

                    gameState = STATE_CLAW;
                    clawState = CLAW_DESCEND;
                    clawTs    = now;
                    motorZ.setDirection(Z_DIR_DOWN);
                    motorZ.setMoving(true);

                    lcdPrint(lcd,
                        timeUp ? "   TIME IS UP!      "
                               : "  Claw descending...",
                        "                    ");

                    ESP_LOGI(TAG, "[CLAW] %s", timeUp ? "Time up — auto drop"
                                                       : "Button — claw drop");
                }
                // ── Countdown (updates only on second change) ──
                else if (secs != lastSecs) {
                    lastSecs = secs;
                    char t[32];
                    snprintf(t, sizeof(t), "  Time:  %2d sec     ", secs);
                    lcdPrint(lcd,
                        " ***  GAME ON!  *** ",
                        "  Move the claw!    ",
                        t,
                        "  [BTN] drop claw   ");
                    ESP_LOGI(TAG, "[PLAYING] Time left: %d s", secs);
                }
                break;
            }

            // ═══════════════════════════════════════════════
            //  CLAW — Full claw sequence
            //  Track 0003 playing.
            // ═══════════════════════════════════════════════
            case STATE_CLAW:
                updateClaw(motorX, motorY, motorZ, lcd, mp3, now);
                break;

            // ═══════════════════════════════════════════════
            //  RESULT — Show win/lose 4 s → back to ATTRACT
            //  Track 0004 (lose) or 0005 (win) playing.
            // ═══════════════════════════════════════════════
            case STATE_RESULT:
                if ((now - stateTs) >= RESULT_SHOW_US) {
                    mp3.stop();
                    vTaskDelay(pdMS_TO_TICKS(50));
                    mp3.playTrack(TRACK_ATTRACT);

                    lastSecs  = -1;
                    gameState = STATE_ATTRACT;

                    lcdPrint(lcd,
                        "   CLAW MACHINE!    ",
                        "                    ",
                        "    Waiting...      ",
                        "                    ");
                    ESP_LOGI(TAG, "[ATTRACT] Waiting for signal...");
                }
                break;
        }

        prevBtn = btn;
        prevExt = ext;

        motorX.update();
        motorY.update();
        motorZ.update();
    }
}
