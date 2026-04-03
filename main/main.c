#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

// --- Cấu hình chân ---
#define TRIG_PIN            32
#define ECHO_PIN            33
#define SERVO_PIN           13
#define BUZZER_PIN          14
#define I2C_SDA             26
#define I2C_SCL             25
#define LCD_ADDR            0x27

// --- Cấu hình PWM ---
#define LEDC_MODE           LEDC_LOW_SPEED_MODE
#define SERVO_CH            LEDC_CHANNEL_0
#define BUZZER_CH           LEDC_CHANNEL_1
#define LEDC_RES            LEDC_TIMER_13_BIT // 0-8191

// --- Driver LCD 1602 I2C Mini ---
void lcd_send_byte(uint8_t val, uint8_t mode) {
    uint8_t data_u = (val & 0xf0) | mode | 0x08; // Backlight ON (0x08)
    uint8_t data_l = ((val << 4) & 0xf0) | mode | 0x08;
    uint8_t data_t[4] = {data_u | 0x04, data_u, data_l | 0x04, data_l}; // Toggle Enable
    i2c_master_write_to_device(I2C_NUM_0, LCD_ADDR, data_t, 4, 100);
}

void lcd_init() {
    vTaskDelay(pdMS_TO_TICKS(50));
    lcd_send_byte(0x33, 0); vTaskDelay(pdMS_TO_TICKS(5));
    lcd_send_byte(0x32, 0);
    lcd_send_byte(0x28, 0); // 4-bit, 2 line, 5x8
    lcd_send_byte(0x0C, 0); // Display ON
    lcd_send_byte(0x01, 0); // Clear
    vTaskDelay(pdMS_TO_TICKS(5));
    lcd_send_byte(0x06, 0); // Entry mode
}

void lcd_put_str(char *str) {
    while (*str) lcd_send_byte(*str++, 1);
}

void lcd_clear_line(int line) {
    lcd_send_byte(line == 0 ? 0x80 : 0xC0, 0);
    lcd_put_str("                ");
}

// --- Hàm bổ trợ ---
int angle_to_duty(int angle) {
    // SG90: 0.5ms (0 deg) to 2.4ms (180 deg) at 50Hz
    return (int)(205 + (((float)angle / 180.0) * (983 - 205)));
}

int get_dist() {
    gpio_set_level(TRIG_PIN, 0); esp_rom_delay_us(2);
    gpio_set_level(TRIG_PIN, 1); esp_rom_delay_us(10);
    gpio_set_level(TRIG_PIN, 0);
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(ECHO_PIN) == 0 && esp_timer_get_time() - start < 30000);
    int64_t t1 = esp_timer_get_time();
    while (gpio_get_level(ECHO_PIN) == 1 && esp_timer_get_time() - t1 < 30000);
    int64_t t2 = esp_timer_get_time();
    int d = (int)((t2 - t1) * 0.034 / 2);
    return (d > 400 || d < 0) ? 0 : d; // Loại bỏ nhiễu xa
}

void set_buzzer_volume(int volume) {
    int duty = (volume * 8191) / 100; // Ánh xạ 0-100% sang 13-bit
    ledc_set_duty(LEDC_MODE, BUZZER_CH, duty);
    ledc_update_duty(LEDC_MODE, BUZZER_CH);
}

void app_main(void) {
    // Khởi động I2C, GPIO, PWM (như cũ)
    i2c_config_t conf = { .mode = I2C_MODE_MASTER, .sda_io_num = I2C_SDA, .scl_io_num = I2C_SCL,
                          .sda_pullup_en = 1, .scl_pullup_en = 1, .master.clk_speed = 100000 };
    i2c_param_config(I2C_NUM_0, &conf);
    i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);
    gpio_set_direction(TRIG_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(ECHO_PIN, GPIO_MODE_INPUT);

    ledc_timer_config_t s_tim = { .speed_mode = LEDC_MODE, .duty_resolution = LEDC_RES, 
                                 .timer_num = LEDC_TIMER_0, .freq_hz = 50, .clk_cfg = LEDC_AUTO_CLK };
    ledc_timer_config(&s_tim);
    ledc_channel_config_t s_ch = { .gpio_num = SERVO_PIN, .speed_mode = LEDC_MODE, .channel = SERVO_CH,
                                   .timer_sel = LEDC_TIMER_0, .duty = angle_to_duty(90), .intr_type = 0 };
    ledc_channel_config(&s_ch);

    ledc_timer_config_t b_tim = { .speed_mode = LEDC_MODE, .duty_resolution = LEDC_RES, 
                                 .timer_num = LEDC_TIMER_1, .freq_hz = 2000, .clk_cfg = LEDC_AUTO_CLK };
    ledc_timer_config(&b_tim);
    ledc_channel_config_t b_ch = { .gpio_num = BUZZER_PIN, .speed_mode = LEDC_MODE, .channel = BUZZER_CH,
                                   .timer_sel = LEDC_TIMER_1, .duty = 0, .intr_type = 0 };
    ledc_channel_config(&b_ch);

    lcd_init();
    int angle = 15;
    int step = 1;
    char lcd_buf[16];

    while (1) {
        // 1. Điều khiển Servo
        ledc_set_duty(LEDC_MODE, SERVO_CH, angle_to_duty(angle));
        ledc_update_duty(LEDC_MODE, SERVO_CH);
        
        // 2. Đo khoảng cách (lấy trung bình 2 lần để ổn định)
        int d1 = get_dist();
        esp_rom_delay_us(500);
        int d2 = get_dist();
        int d = (d1 + d2) / 2;

        // 3. LOG TERMINAL
        printf("[ULTRASONIC] angle=%d, dist=%d cm\n", angle, d);

        // 4. HIỂN THỊ LCD & CẢNH BÁO
        if (d > 0 && d < 15) {
            lcd_send_byte(0x80, 0);
            lcd_put_str("!! WARNING !!   ");
            lcd_send_byte(0xC0, 0);
            snprintf(lcd_buf, sizeof(lcd_buf), "OBJ:%3d cm     ", d);
            lcd_put_str(lcd_buf);
            printf("[LCD] Line1=!! WARNING !!  Line2=OBJ:%3d cm\n", d);

            set_buzzer_volume(5); // Hú còi 5% volume
        } else {
            if (angle % 10 == 0) {
                lcd_send_byte(0x80, 0);
                lcd_put_str("RADAR SCANNING..");
                lcd_send_byte(0xC0, 0);
                snprintf(lcd_buf, sizeof(lcd_buf), "Deg:%3d Dist:OK", angle);
                lcd_put_str(lcd_buf);
                printf("[LCD] Line1=RADAR SCANNING.. Line2=Deg:%3d Dist:OK\n", angle);
            }
            set_buzzer_volume(0); // Tắt còi
        }

        // 5. Cập nhật góc quét
        angle += step;
        if (angle >= 165 || angle <= 15) {
            step = -step; // Đổi chiều quét
        }

        vTaskDelay(pdMS_TO_TICKS(40)); // Thời gian chờ để Servo kịp xoay
    }
}