#include "I2C_LCD.h"
#include <esp_rom_sys.h>

I2C_LCD::I2C_LCD() : _backlight(true) {}

I2C_LCD::~I2C_LCD() {}

// ─────────────────────────────────────────────────────────────
//  SETUP
// ─────────────────────────────────────────────────────────────

void I2C_LCD::setup() {
    // Configurar bus I2C
    i2c_config_t conf = {};
    conf.mode             = I2C_MODE_MASTER;
    conf.sda_io_num       = LCD_SDA_PIN;
    conf.scl_io_num       = LCD_SCL_PIN;
    conf.sda_pullup_en    = GPIO_PULLUP_ENABLE;
    conf.scl_pullup_en    = GPIO_PULLUP_ENABLE;
    conf.master.clk_speed = LCD_I2C_FREQ;

    i2c_param_config(LCD_I2C_PORT, &conf);
    i2c_driver_install(LCD_I2C_PORT, I2C_MODE_MASTER, 0, 0, 0);

    // Esperar >40ms tras encendido
    vTaskDelay(pdMS_TO_TICKS(100));

    // Secuencia de inicialización en 4 bits (igual que modo paralelo)
    sendNibble(0x03, false);
    vTaskDelay(pdMS_TO_TICKS(10));
    sendNibble(0x03, false);
    vTaskDelay(pdMS_TO_TICKS(10));
    sendNibble(0x03, false);
    vTaskDelay(pdMS_TO_TICKS(10));
    sendNibble(0x02, false);   // Cambiar a 4 bits
    vTaskDelay(pdMS_TO_TICKS(5));

    writeCommand_nodelay(LCD_CMD_4BIT_2LINE);  // 4 bits, 2 líneas, fuente 5x8
    vTaskDelay(pdMS_TO_TICKS(5));
    writeCommand_nodelay(LCD_CMD_DISPLAY_ON);  // Display ON, cursor OFF
    vTaskDelay(pdMS_TO_TICKS(5));
    writeCommand_nodelay(LCD_CMD_ENTRY_MODE);  // Cursor se mueve a la derecha
    vTaskDelay(pdMS_TO_TICKS(5));
    writeCommand_nodelay(LCD_CMD_CLEAR);
    vTaskDelay(pdMS_TO_TICKS(10));
}

// ─────────────────────────────────────────────────────────────
//  API PÚBLICA
// ─────────────────────────────────────────────────────────────

void I2C_LCD::writeCommand(uint8_t cmd) {
    sendByte(cmd, false);
    vTaskDelay(pdMS_TO_TICKS(10));
}

void I2C_LCD::print(char character) {
    sendByte(character, true);
    esp_rom_delay_us(50);
}

void I2C_LCD::printStr(const char* str) {
    writeCommand(LCD_CMD_CLEAR);
    writeCommand(LCD_CMD_HOME);
    while (*str) {
        if (*str == '\n') {
            writeCommand(LCD_CMD_LINE2);
            str++;
        } else {
            print(*str++);
        }
    }
}

void I2C_LCD::setBacklight(bool on) {
    _backlight = on;
    // Enviar un byte vacío solo para actualizar el bit de backlight
    i2cWrite(_backlight ? PCF_BL : 0x00);
}

// ─────────────────────────────────────────────────────────────
//  PRIVADOS
// ─────────────────────────────────────────────────────────────

/**
 * Envía un byte al PCF8574 por I2C.
 */
void I2C_LCD::i2cWrite(uint8_t data) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (LCD_I2C_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, data, true);
    i2c_master_stop(cmd);
    i2c_master_cmd_begin(LCD_I2C_PORT, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
}

/**
 * Pulso en el pin EN para que el LCD lea el dato.
 */
void I2C_LCD::pulseEnable(uint8_t data) {
    i2cWrite(data | PCF_EN);        // EN = 1
    esp_rom_delay_us(1);
    i2cWrite(data & ~PCF_EN);       // EN = 0
    esp_rom_delay_us(100);
}

/**
 * Envía los 4 bits bajos del nibble a D4-D7 del LCD.
 */
void I2C_LCD::sendNibble(uint8_t nibble, bool isData) {
    uint8_t data = 0;
    if (_backlight) data |= PCF_BL;
    if (isData)     data |= PCF_RS;

    if (nibble & 0x01) data |= PCF_D4;
    if (nibble & 0x02) data |= PCF_D5;
    if (nibble & 0x04) data |= PCF_D6;
    if (nibble & 0x08) data |= PCF_D7;

    pulseEnable(data);
}

/**
 * Envía un byte completo en dos nibbles (high primero, luego low).
 */
void I2C_LCD::sendByte(uint8_t byte, bool isData) {
    sendNibble(byte >> 4, isData);    // Nibble alto
    sendNibble(byte & 0x0F, isData);  // Nibble bajo
}

void I2C_LCD::writeCommand_nodelay(uint8_t cmd) {
    sendByte(cmd, false);
    esp_rom_delay_us(50);
}
