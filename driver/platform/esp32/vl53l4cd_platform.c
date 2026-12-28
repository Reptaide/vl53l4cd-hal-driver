/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Copyright (c) 2026 Reptaide.
 *
 * Redistributed under the terms of the BSD 3-Clause License.
 * See LICENSE in the root of this repository for the full license text.
 */

#include "vl53l4cd_platform.h"

#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

/**
 * @brief Funzione chiamata dopo un evento di interrupt.
 *
 * @param[in] arg Dispositivo che ha generato l'interrupt.
 */
static void IRAM_ATTR gpio_isr_handler(void *arg)
{
    vl53l4cd_t *device = (vl53l4cd_t *)arg;

    // Il core può sospendere la callback in qualsiasi momento: la legge una volta sola
    const vl53l4cd_isr_handler_t isr_handler = device->isr_handler;

    if (isr_handler)
        isr_handler(device, device->isr_context);
}

/**
 * @brief Legge uno o più registri consecutivi tramite il bus I2C dell'ESP32.
 *
 * @param[in]  context              Descrizione hardware del dispositivo.
 * @param[in]  reg                  Indirizzo del primo registro.
 * @param[in]  length               Numero di byte da leggere.
 * @param[out] data                 Dati letti.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t i2c_read_register(
    void *context,
    const uint16_t reg,
    const size_t length,
    uint8_t *data
)
{
    // Verifica i parametri
    if (!context || !data || length == 0U)
        return VL53L4CD_ERR_INVALID_ARG;

    const vl53l4cd_hal_t *hal = (const vl53l4cd_hal_t *)context;

    // Indirizzo del registro (big-endian: MSB first)
    const uint8_t address[2] = {(uint8_t)(reg >> 8), (uint8_t)(reg & 0xFFU)};

    // Invia il registro e legge i dati nella stessa transazione
    const esp_err_t status = i2c_master_transmit_receive(
        hal->i2c_device,
        address,
        sizeof(address),
        data,
        length,
        hal->i2c_timeout_ms
    );

    if (status == ESP_ERR_TIMEOUT)
        return VL53L4CD_ERR_TIMEOUT;

    if (status != ESP_OK)
        return VL53L4CD_ERR_FAIL;

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Scrive fino a 32 byte in registri consecutivi tramite il bus I2C dell'ESP32.
 *
 * @param[in] context               Descrizione hardware del dispositivo.
 * @param[in] reg                   Indirizzo del primo registro.
 * @param[in] length                Numero di byte da scrivere [1, 32].
 * @param[in] data                  Dati da scrivere.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t i2c_write_register(
    void *context,
    const uint16_t reg,
    const size_t length,
    const uint8_t *data
)
{
    // Verifica i parametri
    if (!context || !data || length == 0U || length > VL53L4CD_I2C_MAX_WRITE_LENGTH)
        return VL53L4CD_ERR_INVALID_ARG;

    const vl53l4cd_hal_t *hal = (const vl53l4cd_hal_t *)context;

    // Alloca un buffer con 2 byte per il registro (MSB first), seguiti dai dati
    uint8_t buffer[2U + VL53L4CD_I2C_MAX_WRITE_LENGTH] = {
        (uint8_t)(reg >> 8),
        (uint8_t)(reg & 0xFFU)
    };
    memcpy(&buffer[2], data, length);

    const esp_err_t status =
        i2c_master_transmit(hal->i2c_device, buffer, length + 2U, hal->i2c_timeout_ms);

    if (status == ESP_ERR_TIMEOUT)
        return VL53L4CD_ERR_TIMEOUT;

    if (status != ESP_OK)
        return VL53L4CD_ERR_FAIL;

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Aggiorna l'indirizzo I2C usato dall'ESP32 per comunicare con il dispositivo.
 *
 * @param[in] context               Descrizione hardware del dispositivo.
 * @param[in] address               Nuovo indirizzo I2C.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore nella configurazione del dispositivo I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo di attesa del bus I2C scaduto.
 */
static vl53l4cd_err_t update_i2c_address(void *context, const uint8_t address)
{
    // Verifica il parametro
    if (!context)
        return VL53L4CD_ERR_INVALID_ARG;

    const vl53l4cd_hal_t *hal = (const vl53l4cd_hal_t *)context;

    const esp_err_t status =
        i2c_master_device_change_address(hal->i2c_device, address, hal->i2c_timeout_ms);

    if (status == ESP_ERR_TIMEOUT)
        return VL53L4CD_ERR_TIMEOUT;

    if (status != ESP_OK)
        return VL53L4CD_ERR_FAIL;

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Imposta il livello logico del pin di alimentazione.
 *
 * @param[in] context               Descrizione hardware del dispositivo.
 * @param[in] level                 Livello logico (0: basso, 1: alto).
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi o pin non configurato.
 * @retval VL53L4CD_ERR_FAIL        Errore di impostazione del pin.
 */
static vl53l4cd_err_t set_xshut_level(void *context, const uint8_t level)
{
    // Verifica i parametri
    if (!context || level > 1U)
        return VL53L4CD_ERR_INVALID_ARG;

    const vl53l4cd_hal_t *hal = (const vl53l4cd_hal_t *)context;

    // Verifica se il pin è configurato
    if (hal->xshut_pin == GPIO_NUM_NC)
        return VL53L4CD_ERR_INVALID_ARG;

    if (gpio_set_level(hal->xshut_pin, level) != ESP_OK)
        return VL53L4CD_ERR_FAIL;

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Attende almeno il tempo indicato in ms.
 *
 * @param[in] ms Tempo di attesa.
 */
static void delay_ms(const uint32_t ms)
{
    // Converte i ms in tick, arrotondando per eccesso
    const TickType_t ticks = (ms + portTICK_PERIOD_MS - 1U) / portTICK_PERIOD_MS;

    // Aggiunge un tick perché quello in corso è già iniziato
    vTaskDelay(ticks + 1U);
}

static const vl53l4cd_platform_t vl53l4cd_platform = {
    .i2c_read        = i2c_read_register,
    .i2c_write       = i2c_write_register,
    .update_address  = update_i2c_address,
    .xshut_set_level = set_xshut_level,
    .delay_ms        = delay_ms,
};

vl53l4cd_err_t vl53l4cd_init_hal(
    vl53l4cd_t *device,
    vl53l4cd_hal_t *hal,
    const i2c_master_bus_handle_t i2c_bus,
    const uint8_t i2c_address,
    const uint32_t i2c_scl_speed,
    const int i2c_timeout_ms
)
{
    // Verifica i parametri
    if (!device || !hal || !i2c_bus || i2c_timeout_ms <= 0)
        return VL53L4CD_ERR_INVALID_ARG;

    if (i2c_address < VL53L4CD_I2C_MIN_ADDRESS || i2c_address > VL53L4CD_I2C_MAX_ADDRESS)
        return VL53L4CD_ERR_INVALID_ARG;

    if (i2c_scl_speed == 0U || i2c_scl_speed > VL53L4CD_I2C_MAX_SCL_SPEED)
        return VL53L4CD_ERR_INVALID_ARG;

    // Configura il dispositivo I2C
    const i2c_device_config_t i2c_device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = i2c_address,
        .scl_speed_hz    = i2c_scl_speed,
    };

    // Aggiunge il dispositivo al bus I2C
    i2c_master_dev_handle_t i2c_device = NULL;

    if (i2c_master_bus_add_device(i2c_bus, &i2c_device_config, &i2c_device) != ESP_OK)
        return VL53L4CD_ERR_FAIL;

    // Imposta i campi della descrizione hardware
    hal->i2c_device     = i2c_device;
    hal->i2c_timeout_ms = i2c_timeout_ms;
    hal->xshut_pin      = GPIO_NUM_NC;
    hal->int_pin        = GPIO_NUM_NC;

    // Collega la descrizione hardware e le funzioni della platform al dispositivo
    device->context  = hal;
    device->platform = &vl53l4cd_platform;

    // Inizializza i campi restanti
    device->isr_handler = NULL;
    device->isr_context = NULL;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_hal_setup_xshut(vl53l4cd_t *device, const gpio_num_t xshut_pin)
{
    // Verifica i parametri
    if (!device || !device->context)
        return VL53L4CD_ERR_INVALID_ARG;

    if (xshut_pin >= GPIO_NUM_MAX || !GPIO_IS_VALID_OUTPUT_GPIO(xshut_pin))
        return VL53L4CD_ERR_INVALID_ARG;

    vl53l4cd_hal_t *hal = (vl53l4cd_hal_t *)device->context;

    // Configura il pin di alimentazione
    const gpio_config_t xshut_pin_config = {
        .intr_type    = GPIO_INTR_DISABLE,     // Disabilita l'interrupt
        .mode         = GPIO_MODE_OUTPUT,      // Configura il pin come output
        .pin_bit_mask = (1ULL << xshut_pin),   // Valore del pin da configurare
        .pull_down_en = GPIO_PULLDOWN_DISABLE, // Disabilita il pull-down interno sul pin
        .pull_up_en   = GPIO_PULLUP_DISABLE,   // Disabilita il pull-up interno sul pin
    };

    // Imposta il livello prima di attivare l'uscita: il dispositivo parte spento
    if (gpio_set_level(xshut_pin, 0) != ESP_OK)
        return VL53L4CD_ERR_FAIL;

    // Applica la configurazione al GPIO
    if (gpio_config(&xshut_pin_config) != ESP_OK)
        return VL53L4CD_ERR_FAIL;

    hal->xshut_pin = xshut_pin;

    // Da spento il dispositivo perde l'indirizzo I2C impostato
    return update_i2c_address(hal, VL53L4CD_I2C_DEFAULT_ADDRESS);
}

vl53l4cd_err_t vl53l4cd_hal_setup_int(vl53l4cd_t *device, const gpio_num_t int_pin)
{
    // Verifica i parametri
    if (!device || !device->context)
        return VL53L4CD_ERR_INVALID_ARG;

    if (int_pin >= GPIO_NUM_MAX || !GPIO_IS_VALID_GPIO(int_pin))
        return VL53L4CD_ERR_INVALID_ARG;

    vl53l4cd_hal_t *hal = (vl53l4cd_hal_t *)device->context;

    // Configura il pin, con l'interrupt disabilitato finché la ISR non è registrata
    const gpio_config_t int_pin_config = {
        .intr_type    = GPIO_INTR_DISABLE,     // Disabilita l'interrupt
        .mode         = GPIO_MODE_INPUT,       // Configura il pin come input
        .pin_bit_mask = (1ULL << int_pin),     // Valore del pin da configurare
        .pull_down_en = GPIO_PULLDOWN_DISABLE, // Disabilita il pull-down interno sul pin
        .pull_up_en   = GPIO_PULLUP_ENABLE,    // Abilita il pull-up interno sul pin
    };

    // Applica la configurazione al GPIO
    if (gpio_config(&int_pin_config) != ESP_OK)
        return VL53L4CD_ERR_FAIL;

    // Aggiunge l'ISR handler al GPIO
    if (gpio_isr_handler_add(int_pin, gpio_isr_handler, device) != ESP_OK)
        return VL53L4CD_ERR_FAIL;

    // Imposta l'interrupt sul fronte di discesa
    if (gpio_set_intr_type(int_pin, GPIO_INTR_NEGEDGE) != ESP_OK)
        return VL53L4CD_ERR_FAIL;

    hal->int_pin = int_pin;

    return VL53L4CD_ERR_OK;
}
