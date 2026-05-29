#pragma once

#include <cstdint>
#include "driver/uart.h"
#include "esp_err.h"

// ─── Comandos del protocolo ────────────────────────────────────────────────
namespace DFCmd {
    constexpr uint8_t Next          = 0x01;
    constexpr uint8_t Prev          = 0x02;
    constexpr uint8_t PlayTrack     = 0x03;
    constexpr uint8_t VolUp         = 0x04;
    constexpr uint8_t VolDown       = 0x05;
    constexpr uint8_t SetVolume     = 0x06;
    constexpr uint8_t SetEQ         = 0x07;
    constexpr uint8_t RepeatTrack   = 0x08;
    constexpr uint8_t Reset         = 0x0C;
    constexpr uint8_t Play          = 0x0D;
    constexpr uint8_t Pause         = 0x0E;
    constexpr uint8_t PlayFolder    = 0x0F;
    constexpr uint8_t RepeatAll     = 0x11;
    constexpr uint8_t PlayMp3       = 0x12;
    constexpr uint8_t Stop          = 0x16;
    constexpr uint8_t RandomAll     = 0x18;
    constexpr uint8_t RepeatCurrent = 0x19;
}

enum class EQMode : uint8_t {
    Normal  = 0,
    Pop     = 1,
    Rock    = 2,
    Jazz    = 3,
    Classic = 4,
    Bass    = 5
};

// ─── Clase DFPlayer ────────────────────────────────────────────────────────
class DFPlayer {
public:
    // Constructor: pasa el número de UART y los pines TX/RX
    DFPlayer(uart_port_t uart = UART_NUM_2,
             int txPin = 17,
             int rxPin = 16);

    // Inicializa UART y el módulo; llama a esto en app_main antes de todo
    esp_err_t begin(uint8_t volume = 20);

    // ── Reproducción ──────────────────────────────────────────────────────
    // Pista en raíz: 0001.mp3, 0002.mp3, ...
    void playTrack(uint16_t track);

    // Pista en carpeta /mp3/: /mp3/0001.mp3, ...
    void playMp3(uint16_t track);

    // Pista dentro de una carpeta numerada /01/, /02/, ...
    // folder: 1–99 | track: 1–255
    void playFolder(uint8_t folder, uint8_t track);

    void next();
    void prev();
    void play();
    void pause();
    void stop();
    void reset();

    // ── Volumen (0–30) ────────────────────────────────────────────────────
    void setVolume(uint8_t vol);
    void volUp();
    void volDown();

    // ── Modos ─────────────────────────────────────────────────────────────
    void repeatAll(bool enable);
    void randomAll();
    void repeatCurrent(bool enable);
    void setEQ(EQMode eq);

private:
    uart_port_t _uart;
    int         _tx;
    int         _rx;

    static constexpr uint8_t  START_BYTE   = 0x7E;
    static constexpr uint8_t  VERSION      = 0xFF;
    static constexpr uint8_t  LENGTH       = 0x06;
    static constexpr uint8_t  END_BYTE     = 0xEF;
    static constexpr uint8_t  FEEDBACK_OFF = 0x00;
    static constexpr int      BAUD_RATE    = 9600;
    static constexpr int      BUF_SIZE     = 256;
    static constexpr uint8_t  VOL_MAX      = 30;

    void sendCmd(uint8_t cmd, uint16_t param);
};
