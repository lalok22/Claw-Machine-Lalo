#include "drivers/dfplayer.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "DFPlayer";

// ─── Constructor ───────────────────────────────────────────────────────────
DFPlayer::DFPlayer(uart_port_t uart, int txPin, int rxPin)
    : _uart(uart), _tx(txPin), _rx(rxPin)
{}

// ─── begin ─────────────────────────────────────────────────────────────────
esp_err_t DFPlayer::begin(uint8_t volume)
{
    ESP_LOGI(TAG, "Inicializando UART%d → TX=GPIO%d  RX=GPIO%d  baud=%d",
             _uart, _tx, _rx, BAUD_RATE);

    uart_config_t cfg = {
        .baud_rate  = BAUD_RATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    esp_err_t err;

    err = uart_driver_install(_uart, BUF_SIZE * 2, 0, 0, nullptr, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install: %s", esp_err_to_name(err));
        return err;
    }

    err = uart_param_config(_uart, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config: %s", esp_err_to_name(err));
        return err;
    }

    err = uart_set_pin(_uart, _tx, _rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin: %s", esp_err_to_name(err));
        return err;
    }

    // El módulo necesita ~1.5 s para arrancar
    ESP_LOGI(TAG, "Esperando arranque del módulo...");
    vTaskDelay(pdMS_TO_TICKS(2000));

    reset();
    vTaskDelay(pdMS_TO_TICKS(1500));

    setVolume(volume);

    ESP_LOGI(TAG, "DFPlayer listo (vol=%d)", volume);
    return ESP_OK;
}

// ─── sendCmd (privado) ─────────────────────────────────────────────────────
//  Trama de 10 bytes:
//  7E FF 06 CMD 00 DH DL CKH CKL EF
void DFPlayer::sendCmd(uint8_t cmd, uint16_t param)
{
    uint8_t buf[10];
    buf[0] = START_BYTE;
    buf[1] = VERSION;
    buf[2] = LENGTH;
    buf[3] = cmd;
    buf[4] = FEEDBACK_OFF;
    buf[5] = static_cast<uint8_t>(param >> 8);
    buf[6] = static_cast<uint8_t>(param & 0xFF);

    // Checksum = complemento a 2 de la suma de bytes [1..6]
    int16_t cs = 0;
    for (int i = 1; i <= 6; i++) cs += buf[i];
    cs = -cs;
    buf[7] = static_cast<uint8_t>(cs >> 8);
    buf[8] = static_cast<uint8_t>(cs & 0xFF);
    buf[9] = END_BYTE;

    uart_write_bytes(_uart, reinterpret_cast<const char *>(buf), sizeof(buf));
    ESP_LOGD(TAG, "TX → cmd=0x%02X param=%u", cmd, param);

    // Pausa mínima para no saturar el módulo
    vTaskDelay(pdMS_TO_TICKS(30));
}

// ─── Reproducción ─────────────────────────────────────────────────────────
void DFPlayer::playTrack(uint16_t track)
{
    ESP_LOGI(TAG, "Reproduciendo pista %u", track);
    sendCmd(DFCmd::PlayTrack, track);
}

void DFPlayer::playMp3(uint16_t track)
{
    ESP_LOGI(TAG, "Reproduciendo /mp3/%04u.mp3", track);
    sendCmd(DFCmd::PlayMp3, track);
}

void DFPlayer::playFolder(uint8_t folder, uint8_t track)
{
    ESP_LOGI(TAG, "Reproduciendo carpeta %u pista %u", folder, track);
    uint16_t param = (static_cast<uint16_t>(folder) << 8) | track;
    sendCmd(DFCmd::PlayFolder, param);
}

void DFPlayer::next()  { ESP_LOGI(TAG, "Siguiente");  sendCmd(DFCmd::Next, 0); }
void DFPlayer::prev()  { ESP_LOGI(TAG, "Anterior");   sendCmd(DFCmd::Prev, 0); }
void DFPlayer::play()  { ESP_LOGI(TAG, "Play");       sendCmd(DFCmd::Play, 0); }
void DFPlayer::pause() { ESP_LOGI(TAG, "Pausa");      sendCmd(DFCmd::Pause, 0); }
void DFPlayer::stop()  { ESP_LOGI(TAG, "Stop");       sendCmd(DFCmd::Stop, 0); }
void DFPlayer::reset() { ESP_LOGI(TAG, "Reset");      sendCmd(DFCmd::Reset, 0); }

// ─── Volumen ───────────────────────────────────────────────────────────────
void DFPlayer::setVolume(uint8_t vol)
{
    if (vol > VOL_MAX) vol = VOL_MAX;
    ESP_LOGI(TAG, "Volumen → %u", vol);
    sendCmd(DFCmd::SetVolume, vol);
}

void DFPlayer::volUp()   { sendCmd(DFCmd::VolUp, 0); }
void DFPlayer::volDown() { sendCmd(DFCmd::VolDown, 0); }

// ─── Modos ────────────────────────────────────────────────────────────────
void DFPlayer::repeatAll(bool enable)
{
    ESP_LOGI(TAG, "Repetir todo: %s", enable ? "ON" : "OFF");
    sendCmd(DFCmd::RepeatAll, enable ? 1 : 0);
}

void DFPlayer::randomAll()
{
    ESP_LOGI(TAG, "Modo aleatorio");
    sendCmd(DFCmd::RandomAll, 0);
}

void DFPlayer::repeatCurrent(bool enable)
{
    ESP_LOGI(TAG, "Repetir actual: %s", enable ? "ON" : "OFF");
    sendCmd(DFCmd::RepeatCurrent, enable ? 1 : 0);
}

void DFPlayer::setEQ(EQMode eq)
{
    ESP_LOGI(TAG, "EQ → %d", static_cast<int>(eq));
    sendCmd(DFCmd::SetEQ, static_cast<uint16_t>(eq));
}
