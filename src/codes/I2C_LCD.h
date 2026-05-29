#ifndef _I2C_LCD_H
#define _I2C_LCD_H

#include <stdint.h>
#include <driver/i2c.h>
#include <FreeRTOS/FreeRTOS.h>

// ─────────────────────────────────────────────────────────────
//  Dirección I2C del adaptador PCF8574
//  Prueba 0x27 primero. Si no responde, cambia a 0x3F.
// ─────────────────────────────────────────────────────────────
#define LCD_I2C_ADDR    0x27

// Pines I2C del ESP32 — ajusta si los necesitas en otros GPIO
#define LCD_SDA_PIN     21
#define LCD_SCL_PIN     22
#define LCD_I2C_PORT    I2C_NUM_0
#define LCD_I2C_FREQ    100000   // 100 kHz

// Bits del PCF8574 que mapean al LCD
// (orden estándar del adaptador chino más común)
#define PCF_RS  (1 << 0)
#define PCF_EN  (1 << 2)
#define PCF_BL  (1 << 3)   // Backlight

#define PCF_D4  (1 << 4)
#define PCF_D5  (1 << 5)
#define PCF_D6  (1 << 6)
#define PCF_D7  (1 << 7)

// Comandos LCD HD44780
#define LCD_CMD_CLEAR       0x01
#define LCD_CMD_HOME        0x02
#define LCD_CMD_ENTRY_MODE  0x06
#define LCD_CMD_DISPLAY_ON  0x0C
#define LCD_CMD_4BIT_2LINE  0x28
#define LCD_CMD_LINE2       0xC0

/**
 * I2C_LCD
 * ─────────────────────────────────────────────────────────────
 * Driver para LCD 16x2 con adaptador I2C (PCF8574).
 * Misma interfaz que NibbleLCD para facilitar integración.
 *
 * Uso:
 *   I2C_LCD lcd;
 *   lcd.setup();
 *   lcd.printStr("Hola\nMundo");
 */
class I2C_LCD {
public:
    I2C_LCD();
    ~I2C_LCD();

    void setup();                       // Inicializa I2C y el LCD
    void writeCommand(uint8_t cmd);     // Envía comando al LCD
    void print(char character);         // Imprime un carácter
    void printStr(const char* str);     // Imprime string (\n = segunda línea)
    void setBacklight(bool on);         // Enciende/apaga backlight

private:
    bool     _backlight;

    void     i2cWrite(uint8_t data);
    void     pulseEnable(uint8_t data);
    void     sendNibble(uint8_t nibble, bool isData);
    void     sendByte(uint8_t byte, bool isData);
    void     writeCommand_nodelay(uint8_t cmd);
};

#endif // _I2C_LCD_H
