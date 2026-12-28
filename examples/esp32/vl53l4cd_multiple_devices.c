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
#include "freertos/queue.h"
#include "freertos/task.h"
#include "vl53l4cd_core.h"
#include "vl53l4cd_platform.h"

#define I2C_BUS          I2C_NUM_0  // Periferica I2C
#define I2C_PIN_SDA      GPIO_NUM_2 // SDA
#define I2C_PIN_SCL      GPIO_NUM_3 // SCL
#define I2C_SCL_SPEED_HZ 100000     // Velocità del bus I2C, range [100, 400] kHz
#define I2C_TIMEOUT_MS   200        // Tempo massimo di una transazione I2C
#define DEVICES_COUNT    2          // Numero di dispositivi

static const char *TAG                     = "main";
static QueueHandle_t vl53l4cd_sample_queue = NULL;

// Indirizzi I2C e pin dei dispositivi. All'accensione hanno tutti l'indirizzo 0x29
static const uint8_t I2C_ADDRESSES[DEVICES_COUNT] = {0x30, 0x31};
static const gpio_num_t XSHUT_PINS[DEVICES_COUNT] = {GPIO_NUM_0, GPIO_NUM_4};
static const gpio_num_t INT_PINS[DEVICES_COUNT]   = {GPIO_NUM_1, GPIO_NUM_5};

// Dispositivi e loro descrizioni hardware
static vl53l4cd_t devices[DEVICES_COUNT];
static vl53l4cd_hal_t hals[DEVICES_COUNT];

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
 * @brief Task che legge il campione del dispositivo che ha generato l'interrupt.
 *
 * @param[in] arg Inutilizzato.
 */
static void vl53l4cd_task(void *arg)
{
    vl53l4cd_t *device       = NULL;
    vl53l4cd_result_t result = {0};

    for (;;)
    {
        // Attende il dispositivo inviato dalla ISR
        xQueueReceive(vl53l4cd_sample_queue, &device, portMAX_DELAY);

        const int number = (int)(device - devices) + 1;

        // Ottiene i dati della misura
        const vl53l4cd_err_t err = vl53l4cd_get_result(device, &result);

        if (err != VL53L4CD_ERR_OK)
            ESP_LOGE(TAG, "Sensor %d: read result failed: %d", number, err);
        else if (result.range_status == VL53L4CD_RANGE_VALID)
            ESP_LOGI(TAG, "Sensor %d: %u mm", number, result.distance_mm);
        else
            ESP_LOGW(
                TAG,
                "Sensor %d: invalid measurement, status: %d",
                number,
                result.range_status
            );

        // Cancella l'interrupt per ricevere il campione successivo
        vl53l4cd_clear_interrupt(device);
    }
}

/**
 * @brief Funzione chiamata dalla ISR del driver: invia al task il dispositivo da leggere.
 *
 * @param[in] device  Dispositivo che ha generato l'interrupt.
 * @param[in] context Coda dei campioni (QueueHandle_t).
 */
static void IRAM_ATTR vl53l4cd_isr_handler(vl53l4cd_t *device, void *context)
{
    BaseType_t high_task_wakeup = pdFALSE;

    xQueueSendFromISR((QueueHandle_t)context, &device, &high_task_wakeup);

    portYIELD_FROM_ISR(high_task_wakeup);
}

void app_main(void)
{
    vl53l4cd_err_t err = VL53L4CD_ERR_OK;

    // Inizializza il bus I2C
    i2c_master_bus_handle_t i2c_bus = NULL;
    i2c_bus_init(&i2c_bus);

    // Inizializza l'interfaccia hardware e spegne tutti i dispositivi
    for (uint8_t i = 0U; i < DEVICES_COUNT; i++)
    {
        err = vl53l4cd_init_hal(
            &devices[i],
            &hals[i],
            i2c_bus,
            VL53L4CD_I2C_DEFAULT_ADDRESS,
            I2C_SCL_SPEED_HZ,
            I2C_TIMEOUT_MS
        );
        ESP_LOGI(TAG, "Sensor %d init HAL: %d (expected: 0)", i + 1, err);

        err = vl53l4cd_hal_setup_xshut(&devices[i], XSHUT_PINS[i]);
        ESP_LOGI(TAG, "Sensor %d setup XSHUT: %d (expected: 0)", i + 1, err);
    }

    // Accende un dispositivo alla volta e gli assegna il suo indirizzo
    for (uint8_t i = 0U; i < DEVICES_COUNT; i++)
    {
        err = vl53l4cd_power_on(&devices[i]);
        ESP_LOGI(TAG, "Sensor %d power on: %d (expected: 0)", i + 1, err);

        err = vl53l4cd_set_i2c_address(&devices[i], I2C_ADDRESSES[i]);
        ESP_LOGI(TAG, "Sensor %d set address: %d (expected: 0)", i + 1, err);

        // Inizializza il core con la configurazione predefinita
        err = vl53l4cd_init_core(&devices[i]);
        ESP_LOGI(TAG, "Sensor %d init core: %d (expected: 0)", i + 1, err);

        // Ferma l'esempio se il dispositivo non risponde
        if (err != VL53L4CD_ERR_OK)
        {
            ESP_LOGE(TAG, "Sensor %d not found: check power and wiring, then reset", i + 1);
            return;
        }

        // Imposta una misura di 50 ms ogni 500 ms
        err = vl53l4cd_set_range_timing(&devices[i], 50, 500);
        ESP_LOGI(TAG, "Sensor %d set range timing: %d (expected: 0)", i + 1, err);
    }

    // Installa nella IRAM il servizio di interrupt GPIO globale
    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));

    // Crea la coda dei campioni: ogni dispositivo ne ha al massimo due in attesa
    vl53l4cd_sample_queue = xQueueCreate(2 * DEVICES_COUNT, sizeof(vl53l4cd_t *));
    ESP_ERROR_CHECK(vl53l4cd_sample_queue ? ESP_OK : ESP_ERR_NO_MEM);

    // Registra la funzione chiamata dalla ISR, configura i pin di interrupt e avvia le misure
    for (uint8_t i = 0U; i < DEVICES_COUNT; i++)
    {
        err = vl53l4cd_set_isr_handler(
            &devices[i],
            vl53l4cd_isr_handler,
            (void *)vl53l4cd_sample_queue
        );
        ESP_LOGI(TAG, "Sensor %d set ISR handler: %d (expected: 0)", i + 1, err);

        err = vl53l4cd_hal_setup_int(&devices[i], INT_PINS[i]);
        ESP_LOGI(TAG, "Sensor %d setup interrupt: %d (expected: 0)", i + 1, err);

        err = vl53l4cd_start_ranging(&devices[i]);
        ESP_LOGI(TAG, "Sensor %d start ranging: %d (expected: 0)", i + 1, err);
    }

    // Crea il task che legge i campioni
    const BaseType_t created = xTaskCreate(vl53l4cd_task, "vl53l4cd_task", 4096, NULL, 5, NULL);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    // Loop infinito, previene la chiusura del programma
    for (;;)
        vTaskDelay(pdMS_TO_TICKS(1000));
}
