/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Copyright (c) 2026 Reptaide.
 *
 * Redistributed under the terms of the BSD 3-Clause License.
 * See LICENSE in the root of this repository for the full license text.
 */

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "vl53l4cd_core.h"
#include "vl53l4cd_platform.h"

#include <inttypes.h>

#define I2C_BUS          I2C_NUM_0  // Periferica I2C
#define I2C_PIN_SDA      GPIO_NUM_2 // SDA
#define I2C_PIN_SCL      GPIO_NUM_3 // SCL
#define I2C_SCL_SPEED_HZ 100000     // Velocità del bus I2C, range [100, 400] kHz
#define I2C_TIMEOUT_MS   200        // Tempo massimo di una transazione I2C
#define XSHUT_PIN        GPIO_NUM_0 // Alimentazione del dispositivo

static const char *TAG = "main";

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

void app_main(void)
{
    uint16_t device_id               = 0U;
    uint32_t timing_budget_ms        = 0U;
    uint32_t inter_measurement_ms    = 0U;
    uint16_t signal_threshold_kcps   = 0U;
    uint16_t sigma_threshold_mm      = 0U;
    int16_t offset_mm                = 0;
    uint32_t xtalk_cps               = 0U;
    vl53l4cd_int_polarity_t polarity = VL53L4CD_INT_ACTIVE_LOW;
    uint8_t is_ready                 = 0U;
    vl53l4cd_result_t result         = {0};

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

    // Ottiene l'ID del dispositivo
    vl53l4cd_get_device_id(&device, &device_id);
    ESP_LOGI(TAG, "Device ID: 0x%04X (expected: 0xEBAA)", device_id);

    // Imposta misure continue della durata di 100 ms
    err = vl53l4cd_set_range_timing(&device, 100, 0);
    ESP_LOGI(TAG, "Set range timing: %d (expected: 0)", err);

    // Ottiene la configurazione del dispositivo
    vl53l4cd_get_range_timing(&device, &timing_budget_ms, &inter_measurement_ms);
    ESP_LOGI(TAG, "Timing budget: %" PRIu32 " ms", timing_budget_ms);
    ESP_LOGI(TAG, "Inter-measurement: %" PRIu32 " ms (0: continuous)", inter_measurement_ms);

    vl53l4cd_get_signal_threshold(&device, &signal_threshold_kcps);
    ESP_LOGI(TAG, "Signal threshold: %u kcps", signal_threshold_kcps);

    vl53l4cd_get_sigma_threshold(&device, &sigma_threshold_mm);
    ESP_LOGI(TAG, "Sigma threshold: %u mm", sigma_threshold_mm);

    vl53l4cd_get_offset(&device, &offset_mm);
    ESP_LOGI(TAG, "Offset: %d mm", offset_mm);

    vl53l4cd_get_xtalk(&device, &xtalk_cps);
    ESP_LOGI(TAG, "Xtalk: %" PRIu32 " cps/SPAD", xtalk_cps);

    vl53l4cd_get_interrupt_polarity(&device, &polarity);
    ESP_LOGI(TAG, "Interrupt polarity: %d (0: active low, 1: active high)", polarity);

    // Avvia le misure
    err = vl53l4cd_start_ranging(&device);
    ESP_LOGI(TAG, "Start ranging: %d (expected: 0)", err);

    // Attende un campione per il doppio della durata di una misura
    for (uint8_t i = 0U; i < 20U && !is_ready; i++)
    {
        vTaskDelay(pdMS_TO_TICKS(10));
        vl53l4cd_check_for_data_ready(&device, &is_ready);
    }

    // Ferma l'esempio se il campione non è arrivato
    if (!is_ready)
    {
        ESP_LOGE(TAG, "Measurement timeout");
        return;
    }

    // Ottiene i dati della misura
    err = vl53l4cd_get_result(&device, &result);
    ESP_LOGI(TAG, "Read result: %d (expected: 0)", err);
    ESP_LOGI(TAG, "Range status: %d (0: valid)", result.range_status);
    ESP_LOGI(TAG, "Distance: %u mm", result.distance_mm);
    ESP_LOGI(TAG, "Sigma: %u mm", result.sigma_mm);
    ESP_LOGI(TAG, "Signal: %" PRIu32 " kcps/SPAD", result.signal_per_spad_kcps);
    ESP_LOGI(TAG, "Ambient: %" PRIu32 " kcps/SPAD", result.ambient_per_spad_kcps);
    ESP_LOGI(TAG, "Active SPADs: %u", result.number_of_spad);

    // Ferma le misure e spegne il dispositivo
    err = vl53l4cd_stop_ranging(&device);
    ESP_LOGI(TAG, "Stop ranging: %d (expected: 0)", err);

    err = vl53l4cd_power_off(&device);
    ESP_LOGI(TAG, "Power off: %d (expected: 0)", err);

    // Rimuove il dispositivo VL53L4CD dal bus I2C
    ESP_ERROR_CHECK(i2c_master_bus_rm_device(hal.i2c_device));
    ESP_LOGI(TAG, "Device removed");

    // Libera il bus I2C
    ESP_ERROR_CHECK(i2c_del_master_bus(i2c_bus));
    ESP_LOGI(TAG, "I2C bus freed");
}
