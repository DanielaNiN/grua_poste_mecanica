#include "motor_control.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_err.h"

#define TAG "MOTOR_CONTROL"

// Pines del L298N
#define MOTOR_IN1  25  // Motor Derecho - Dirección 1
#define MOTOR_IN2  26  // Motor Derecho - Dirección 2
#define MOTOR_IN3  27  // Motor Izquierdo - Dirección 1
#define MOTOR_IN4  14  // Motor Izquierdo - Dirección 2

// Configuración PWM (si quieres control de velocidad)
#define LEDC_TIMER              LEDC_TIMER_0
#define LEDC_MODE               LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL_IN1        LEDC_CHANNEL_0
#define LEDC_CHANNEL_IN2        LEDC_CHANNEL_1
#define LEDC_CHANNEL_IN3        LEDC_CHANNEL_2
#define LEDC_CHANNEL_IN4        LEDC_CHANNEL_3
#define LEDC_DUTY_RES           LEDC_TIMER_8_BIT  // Resolución 8 bits (0-255)
#define LEDC_FREQUENCY          1000              // Frecuencia 1kHz

// ========== INICIALIZACIÓN ==========
void motor_init(void) {
    ESP_LOGI(TAG, "Inicializando control de motores L298N...");

    // Configurar el timer LEDC
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_MODE,
        .timer_num        = LEDC_TIMER,
        .duty_resolution  = LEDC_DUTY_RES,
        .freq_hz          = LEDC_FREQUENCY,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // Configurar canales PWM para cada pin
    ledc_channel_config_t ledc_channel[4] = {
        {
            .channel    = LEDC_CHANNEL_IN1,
            .duty       = 0,
            .gpio_num   = MOTOR_IN1,
            .speed_mode = LEDC_MODE,
            .hpoint     = 0,
            .timer_sel  = LEDC_TIMER
        },
        {
            .channel    = LEDC_CHANNEL_IN2,
            .duty       = 0,
            .gpio_num   = MOTOR_IN2,
            .speed_mode = LEDC_MODE,
            .hpoint     = 0,
            .timer_sel  = LEDC_TIMER
        },
        {
            .channel    = LEDC_CHANNEL_IN3,
            .duty       = 0,
            .gpio_num   = MOTOR_IN3,
            .speed_mode = LEDC_MODE,
            .hpoint     = 0,
            .timer_sel  = LEDC_TIMER
        },
        {
            .channel    = LEDC_CHANNEL_IN4,
            .duty       = 0,
            .gpio_num   = MOTOR_IN4,
            .speed_mode = LEDC_MODE,
            .hpoint     = 0,
            .timer_sel  = LEDC_TIMER
        }
    };

    for (int i = 0; i < 4; i++) {
        ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel[i]));
    }

    ESP_LOGI(TAG, "Motores inicializados correctamente");
}

// ========== MOTOR DERECHO (IN1, IN2) ==========
void motor_right_forward(uint8_t speed) {
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN1, speed);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN1);
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN2, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN2);
}

void motor_right_backward(uint8_t speed) {
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN1, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN1);
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN2, speed);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN2);
}

void motor_right_stop(void) {
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN1, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN1);
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN2, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN2);
}

// ========== MOTOR IZQUIERDO (IN3, IN4) ==========
void motor_left_forward(uint8_t speed) {
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN3, speed);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN3);
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN4, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN4);
}

void motor_left_backward(uint8_t speed) {
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN3, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN3);
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN4, speed);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN4);
}

void motor_left_stop(void) {
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN3, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN3);
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL_IN4, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL_IN4);
}

// ========== AMBOS MOTORES (VERTICAL) ==========
void motor_forward(uint8_t speed) {
    // Ambos motores hacia adelante
    motor_right_forward(speed);
    motor_left_forward(speed);
}

void motor_backward(uint8_t speed) {
    // Ambos motores hacia atrás
    motor_right_backward(speed);
    motor_left_backward(speed);
}

void motor_stop(void) {
    // Detener ambos motores
    motor_right_stop();
    motor_left_stop();
}