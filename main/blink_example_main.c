#include <stdio.h>
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "motor_control.h"
#include "esp_adc/adc_oneshot.h"

#define TAG "GRUA"

// Pines de botones
#define BTN_DERECHA    18  // Motor DC 1 - Horizontal
#define BTN_IZQUIERDA  19  // Motor DC 1 - Horizontal
#define BTN_SUBIR      21  // Motor DC 2 - Vertical
#define BTN_BAJAR      22  // Motor DC 2 - Vertical

// Pines ADC
#define ADC_PESO_CHANNEL   ADC_CHANNEL_6  // GPIO34
#define ADC_CARGA_CHANNEL  ADC_CHANNEL_7  // GPIO35

// ADC Handle
static adc_oneshot_unit_handle_t adc_handle = NULL;

// ---- Conversión (simple, sin calibración) ----
static const float FACTOR_KG_MV = 10.0f / 2475.0f;
static float offset_peso_mv = 249.0f;

// ========== INICIALIZACIÓN ==========
void buttons_init(void) {
    gpio_config_t btn_conf = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL<<BTN_DERECHA) | (1ULL<<BTN_IZQUIERDA) |
                        (1ULL<<BTN_SUBIR) | (1ULL<<BTN_BAJAR),
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&btn_conf));
}

// ---- ADC SIN CALIBRACIÓN ----
void adc_init(void) {
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle));

    adc_oneshot_chan_cfg_t cfg = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };

    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_PESO_CHANNEL, &cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CARGA_CHANNEL, &cfg));
}

// ---- LECTURA ADC ----
int read_peso_voltage(void) {
    int raw = 0;
    ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, ADC_PESO_CHANNEL, &raw));
    return (raw * 3300) / 4095;
}

int read_carga_voltage(void) {
    int raw = 0;
    ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, ADC_CARGA_CHANNEL, &raw));
    return (raw * 3300) / 4095;
}

// ---- TAREA CELDAS DE CARGA ----
#define SAMPLE_COUNT       10
#define SAMPLE_INTERVAL_MS 20

#ifndef AMPLIFIER_GAIN
#define AMPLIFIER_GAIN 1000.0f
#endif

void load_cell_monitor_task(void *pvParameters) {
    (void) pvParameters;

    const float VREF_MV = 3300.0f;
    const float AREA_M2 = 0.0625f;

    while (1) {
        long acc_peso = 0;
        long acc_carga = 0;

        for (int i = 0; i < SAMPLE_COUNT; i++) {
            acc_peso += read_peso_voltage();
            acc_carga += read_carga_voltage();
            vTaskDelay(pdMS_TO_TICKS(SAMPLE_INTERVAL_MS));
        }

        float peso_mv = (float)acc_peso / (float)SAMPLE_COUNT;
        float carga_mv = (float)acc_carga / (float)SAMPLE_COUNT;

        float peso_mv_real = peso_mv / AMPLIFIER_GAIN;
        float carga_mv_real = carga_mv / AMPLIFIER_GAIN;
        float offset_mv_real = offset_peso_mv / AMPLIFIER_GAIN;

        bool peso_saturado = (peso_mv >= (int)(VREF_MV * 0.98f));
        bool carga_saturado = (carga_mv >= (int)(VREF_MV * 0.98f));
        if (peso_saturado) {
            ESP_LOGW(TAG, "CELDA1: posible saturacion ADC (lectura raw=%d mV)", (int)peso_mv);
        }
        if (carga_saturado) {
            ESP_LOGW(TAG, "CELDA2: posible saturacion ADC (lectura raw=%d mV)", (int)carga_mv);
        }

        float peso_cor = peso_mv_real - offset_mv_real;
        if (peso_cor < 0.0f) peso_cor = 0.0f;
        float peso_kg = peso_cor * FACTOR_KG_MV;
        float peso_N = peso_kg * 9.81f;

        float carga_cor = carga_mv_real - offset_mv_real;
        if (carga_cor < 0.0f) carga_cor = 0.0f;
        float carga_kg = carga_cor * FACTOR_KG_MV;
        float fuerza_N = carga_kg * 9.81f;

        float esfuerzo_pa = 0.0f;
        if (AREA_M2 > 0.0f) {
            esfuerzo_pa = fuerza_N / AREA_M2;
        }
        float esfuerzo_kpa = esfuerzo_pa / 1000.0f;

        ESP_LOGI(TAG,
                 "CELDA1: raw=%.0f mV (amp) -> real=%.3f mV -> %.3f kg (%.2f N) | "
                 "CELDA2: raw=%.0f mV (amp) -> %.2f N | ESFUERZO: %.2f Pa (%.3f kPa)",
                 peso_mv, peso_mv_real, peso_kg, peso_N,
                 carga_mv, fuerza_N, esfuerzo_pa, esfuerzo_kpa);
    }
}

// ========== CONTROL DE BOTONES - DOS MOTORES DC ==========
void button_control_task(void *pvParameters) {
    while (1) {
        bool derecha = gpio_get_level(BTN_DERECHA);
        bool izquierda = gpio_get_level(BTN_IZQUIERDA);
        bool subir = gpio_get_level(BTN_SUBIR);
        bool bajar = gpio_get_level(BTN_BAJAR);

        // ========== MOTOR DC 1: MOVIMIENTO HORIZONTAL ==========
        if (derecha == 0) {
            // Mover a la derecha (motor derecho adelante)
            motor_right_forward(160);
            motor_left_stop();
            //ESP_LOGI(TAG, "Motor 1 → Derecha");
        }
        else if (izquierda == 0) {
            // Mover a la izquierda (motor izquierdo adelante)
            motor_left_forward(160);
            motor_right_stop();
            //ESP_LOGI(TAG, "Motor 1 → Izquierda");
        }
        else {
            // Detener movimiento horizontal
            motor_right_stop();
            motor_left_stop();
        }

        // ========== MOTOR DC 2: MOVIMIENTO VERTICAL ==========
        if (subir == 0) {
            // Subir (ambos motores en reversa - ajusta según tu cableado)
            motor_backward(160);
            //ESP_LOGI(TAG, "Motor 2 ↑ Subir");
        }
        else if (bajar == 0) {
            // Bajar (ambos motores adelante - ajusta según tu cableado)
            motor_forward(160);
            //ESP_LOGI(TAG, "Motor 2 ↓ Bajar");
        }
        else {
            // Si no hay comando horizontal, detener motor 2
            if (derecha != 0 && izquierda != 0) {
                motor_stop();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ========== MAIN ==========
void app_main(void) {
    ESP_LOGI(TAG, "=== Sistema de Control de Grúa - 2 Motores DC ===");
    ESP_LOGI(TAG, "Motor DC 1 (Derecho/Izquierdo): Movimiento Horizontal");
    ESP_LOGI(TAG, "Motor DC 2 (Forward/Backward):  Movimiento Vertical");

    // Inicializar control de motores DC
    motor_init();

    // Inicializar botones y ADC
    buttons_init();
    adc_init();

    // Crear tareas
    xTaskCreate(button_control_task, "button_ctrl", 4096, NULL, 5, NULL);
    xTaskCreate(load_cell_monitor_task, "load_cell_mon", 4096, NULL, 4, NULL);

    ESP_LOGI(TAG, "Sistema listo!");
}