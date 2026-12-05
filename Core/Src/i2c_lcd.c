/*
 * i2c_lcd.c
 *
 *  Created on: 15-Nov-2026
 *      Author: VANDIT GUPTA
 */


#include "i2c_lcd.h"

extern I2C_HandleTypeDef hi2c1;  // Uses the I2C1 peripheral configured in CubeMX
#define SLAVE_ADDRESS_LCD 0x4E  // Change to 0x3F (0x27 << 1) or 0x4E (0x27 << 1) depending on PCF8574 chip

void lcd_send_cmd(char cmd) {
    char data_u, data_l;
    uint8_t data_t[4];
    data_u = (cmd & 0xf0);
    data_l = ((cmd << 4) & 0xf0);
    data_t[0] = data_u | 0x0C;  // en=1, rs=0
    data_t[1] = data_u | 0x08;  // en=0, rs=0
    data_t[2] = data_l | 0x0C;  // en=1, rs=0
    data_t[3] = data_l | 0x08;  // en=0, rs=0
    HAL_I2C_Master_Transmit(&hi2c1, SLAVE_ADDRESS_LCD, (uint8_t *)data_t, 4, 100);
}

void lcd_send_data(char data) {
    char data_u, data_l;
    uint8_t data_t[4];
    data_u = (data & 0xf0);
    data_l = ((data << 4) & 0xf0);
    data_t[0] = data_u | 0x0D;  // en=1, rs=1
    data_t[1] = data_u | 0x09;  // en=0, rs=1
    data_t[2] = data_l | 0x0D;  // en=1, rs=1
    data_t[3] = data_l | 0x09;  // en=0, rs=1
    HAL_I2C_Master_Transmit(&hi2c1, SLAVE_ADDRESS_LCD, (uint8_t *)data_t, 4, 100);
}

void lcd_clear(void) {
    lcd_send_cmd(0x01);
    HAL_Delay(2);
}

void lcd_put_cur(int row, int col) {
    switch (row) {
        case 0: col |= 0x80; break;
        case 1: col |= 0xC0; break;
    }
    lcd_send_cmd(col);
}

void lcd_init(void) {
    HAL_Delay(50);
    lcd_send_cmd(0x30);
    HAL_Delay(5);
    lcd_send_cmd(0x30);
    HAL_Delay(1);
    lcd_send_cmd(0x32);
    HAL_Delay(10);
    lcd_send_cmd(0x28); // 4-bit mode, 2 lines, 5x7 font
    HAL_Delay(1);
    lcd_send_cmd(0x0C); // Display ON, Cursor OFF
    HAL_Delay(1);
    lcd_send_cmd(0x06); // Auto increment cursor
    HAL_Delay(1);
    lcd_clear();
}

void lcd_send_string(char *str) {
    while (*str) lcd_send_data(*str++);
}
