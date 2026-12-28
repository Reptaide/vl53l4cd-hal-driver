/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Copyright (c) 2026 Reptaide.
 *
 * Redistributed under the terms of the BSD 3-Clause License.
 * See LICENSE in the root of this repository for the full license text.
 */

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "vl53l4cd_core.h"
#include "vl53l4cd_platform.h"

#define I2C_BUS          I2C_NUM_0  // Periferica I2C
#define I2C_PIN_SDA      GPIO_NUM_2 // SDA
#define I2C_PIN_SCL      GPIO_NUM_3 // SCL
#define I2C_SCL_SPEED_HZ 100000     // Velocità del bus I2C, range [100, 400] kHz
#define I2C_TIMEOUT_MS   200        // Tempo massimo di una transazione I2C
#define XSHUT_PIN        GPIO_NUM_0 // Alimentazione del dispositivo
#define INT_PIN          GPIO_NUM_1 // Interrupt del dispositivo

static const char *TAG                   = "main";
static TaskHandle_t vl53l4cd_task_handle = NULL;

/**
 * @brief Inizializza e configura il bus I2C.
 *
 * @param[out] i2c_bus Handle del bus I2C.
 */
static void i2c_bus_init(i2c_master_bus_handle_t *i2c_bus)
{
    // Configura il bus I2C
    const i2c_master_bus_config_t i2c_bus_config = {
        .i2c_port                     = I2C_BUS,
        .sda_io_num                   = I2C_PIN_SDA,
        .scl_io_num                   = I2C_PIN_SCL,
        .clk_source                   = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt            = 7,
        .flags.enable_internal_pullup = false,
    };

    // Inizializza il bus I2C
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, i2c_bus));

    ESP_LOGI(TAG, "I2C bus ready");
}

/**
 * @brief Task che legge un campione a ogni interrupt.
 *
 * @param[in] arg Dispositivo VL53L4CD.
 */
static void vl53l4cd_task(void *arg)
{
    const vl53l4cd_t *device = (const vl53l4cd_t *)arg;
    vl53l4cd_result_t result = {0};

    for (;;)
    {
        // Attende la notifica della ISR
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        // Ottiene i dati della misura
        const vl53l4cd_err_t err = vl53l4cd_get_result(device, &result);

        if (err != VL53L4CD_ERR_OK)
            ESP_LOGE(TAG, "Read result failed: %d", err);
        else if (result.range_status == VL53L4CD_RANGE_VALID)
            ESP_LOGI(TAG, "Distance: %u mm", result.distance_mm);
        else
            ESP_LOGW(TAG, "Invalid measurement, status: %d", result.range_status);

        // Cancella l'interrupt per ricevere il campione successivo
        vl53l4cd_clear_interrupt(device);
    }
}

/**
 * @brief Funzione chiamata dalla ISR del driver: notifica il task che legge il campione.
 *
 * @param[in] device  Dispositivo che ha generato l'interrupt.
 * @param[in] context Task da notificare (TaskHandle_t).
 */
static void IRAM_ATTR vl53l4cd_isr_handler(vl53l4cd_t *device, void *context)
{
    BaseType_t high_task_wakeup = pdFALSE;

    vTaskNotifyGiveFromISR((TaskHandle_t)context, &high_task_wakeup);

    portYIELD_FROM_ISR(high_task_wakeup);
}

void app_main(void)
{
    // Inizializza il bus I2C
    i2c_master_bus_handle_t i2c_bus = NULL;
    i2c_bus_init(&i2c_bus);

    // Definisce il dispositivo e la sua descrizione hardware
    vl53l4cd_t device  = {0};
    vl53l4cd_hal_t hal = {0};

    // Inizializza l'interfaccia hardware
    vl53l4cd_err_t err = vl53l4cd_init_hal(
        &device,
        &hal,
        i2c_bus,
        VL53L4CD_I2C_DEFAULT_ADDRESS,
        I2C_SCL_SPEED_HZ,
        I2C_TIMEOUT_MS
    );
    ESP_LOGI(TAG, "Init HAL: %d (expected: 0)", err);

    // Configura il pin di alimentazione e accende il dispositivo
    err = vl53l4cd_hal_setup_xshut(&device, XSHUT_PIN);
    ESP_LOGI(TAG, "Setup XSHUT: %d (expected: 0)", err);

    err = vl53l4cd_power_on(&device);
    ESP_LOGI(TAG, "Power on: %d (expected: 0)", err);

    // Inizializza il core con la configurazione predefinita
    err = vl53l4cd_init_core(&device);
    ESP_LOGI(TAG, "Init core: %d (expected: 0)", err);

    // Ferma l'esempio se il dispositivo non risponde
    if (err != VL53L4CD_ERR_OK)
    {
        ESP_LOGE(TAG, "Sensor not found: check power and wiring, then reset");
        return;
    }

    // Imposta una misura di 50 ms ogni 500 ms
    err = vl53l4cd_set_range_timing(&device, 50, 500);
    ESP_LOGI(TAG, "Set range timing: %d (expected: 0)", err);

    // Installa nella IRAM il servizio di interrupt GPIO globale
    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));

    // Crea il task che legge i campioni
    const BaseType_t created =
        xTaskCreate(vl53l4cd_task, "vl53l4cd_task", 4096, &device, 5, &vl53l4cd_task_handle);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    // Registra la funzione chiamata dalla ISR e le associa il task
    err = vl53l4cd_set_isr_handler(&device, vl53l4cd_isr_handler, (void *)vl53l4cd_task_handle);
    ESP_LOGI(TAG, "Set ISR handler: %d (expected: 0)", err);

    // Configura il pin di interrupt
    err = vl53l4cd_hal_setup_int(&device, INT_PIN);
    ESP_LOGI(TAG, "Setup interrupt: %d (expected: 0)", err);

    // Avvia le misure
    err = vl53l4cd_start_ranging(&device);
    ESP_LOGI(TAG, "Start ranging: %d (expected: 0)", err);

    // Loop infinito, previene la chiusura del programma
    for (;;)
        vTaskDelay(pdMS_TO_TICKS(1000));
}
