/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Copyright (c) 2021 STMicroelectronics.
 * Portions Copyright (c) 2026 Reptaide.
 *
 * This file is derived from the VL53L4CD ULD driver published by
 * STMicroelectronics (STSW-IMG026, https://github.com/stm32duino/VL53L4CD)
 * and is redistributed under the terms of the BSD 3-Clause License.
 * See LICENSE in the root of this repository for the full license text.
 */

#include "vl53l4cd_core.h"

#include <stdbool.h>

/**
 * @brief Esegue una funzione e se restituisce
 * errore, lo propaga interrompendo l'esecuzione.
 */
#define VL53L4CD_ERROR_CHECK(func)                                                                 \
    do                                                                                             \
    {                                                                                              \
        vl53l4cd_err_t err_ = (func);                                                              \
        if (err_ != VL53L4CD_ERR_OK)                                                               \
            return err_;                                                                           \
    } while (0)

/**
 * @brief Definizione dei registri.
 */
static const uint16_t REG_I2C_SLAVE_DEVICE_ADDRESS             = 0x0001U;
static const uint16_t REG_OSC_FREQUENCY                        = 0x0006U;
static const uint16_t REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND = 0x0008U;
static const uint16_t REG_VHV_CONFIG_INIT                      = 0x000BU;
static const uint16_t REG_XTALK_PLANE_OFFSET_KCPS              = 0x0016U; // Registri [0x16, 0x1B]
static const uint16_t REG_RANGE_OFFSET_MM                      = 0x001EU; // Registri [0x1E, 0x23]
static const uint16_t REG_DSS_CONFIG_TARGET_RATE               = 0x0024U;
static const uint16_t REG_DEFAULT_CONFIG                       = 0x002DU;
static const uint16_t REG_GPIO_HV_MUX_CTRL                     = 0x0030U; // Registri [0x30, 0x31]
static const uint16_t REG_SYSTEM_INTERRUPT                     = 0x0046U;
static const uint16_t REG_RANGE_CONFIG_A                       = 0x005EU;
static const uint16_t REG_RANGE_CONFIG_B                       = 0x0061U;
static const uint16_t REG_RANGE_CONFIG_SIGMA_THRESH            = 0x0064U;
static const uint16_t REG_MIN_COUNT_RATE_RTN_LIMIT_MCPS        = 0x0066U;
static const uint16_t REG_INTERMEASUREMENT_MS                  = 0x006CU;
static const uint16_t REG_THRESH_HIGH                          = 0x0072U; // Registri [0x72, 0x75]
static const uint16_t REG_SYSTEM_INTERRUPT_CLEAR               = 0x0086U;
static const uint16_t REG_SYSTEM_START                         = 0x0087U;
static const uint16_t REG_RESULT_RANGE_STATUS                  = 0x0089U;
static const uint16_t REG_RESULT_OSC_CALIBRATE_VAL             = 0x00DEU;
static const uint16_t REG_FIRMWARE_SYSTEM_STATUS               = 0x00E5U;
static const uint16_t REG_IDENTIFICATION_MODEL_ID              = 0x010FU;

// Bit 4 del registro GPIO_HV_MUX_CTRL (1: interrupt attivo basso, 0: attivo alto)
static const uint8_t MASK_GPIO_HV_MUX_CTRL_POLARITY = 0x10U;

// Bit 0 del registro GPIO_TIO_HV_STATUS (0x31): livello del pin di interrupt
static const uint8_t MASK_GPIO_TIO_HV_STATUS_LEVEL = 0x01U;

// Comandi del registro SYSTEM_START
static const uint8_t START_STOP       = 0x00U; // Ferma le misure
static const uint8_t START_CONTINUOUS = 0x21U; // Misure continue
static const uint8_t START_AUTONOMOUS = 0x40U; // Misure a intervalli (inter-measurement)

// Valore del registro FIRMWARE_SYSTEM_STATUS a dispositivo avviato
static const uint8_t BOOT_STATE_READY = 0x03U;

// ID del dispositivo VL53L4CD
static const uint16_t DEVICE_ID = 0xEBAAU;

// Converte l'inter-measurement da ms a cicli dell'oscillatore interno
static const float INTER_MEASUREMENT_FACTOR = 1.055f;

// Valore massimo di xtalk contenuto nel registro, in cps/SPAD
static const uint32_t XTALK_MAX_CPS = 127998U;

// Intervallo tra due letture durante un'attesa, in ms
static const uint32_t WAIT_STEP_MS = 10U;

// Tempo massimo di avvio e di calibrazione VHV, in ms
static const uint32_t STARTUP_TIMEOUT_MS = 1000U;

// Tempo massimo di arrivo di un campione, in ms: inter-measurement massimo (5000) più un margine
static const uint32_t SAMPLE_TIMEOUT_MS = 6000U;

// Durata massima di una misura (timing-budget), in ms
static const uint32_t MAX_TIMING_BUDGET_MS = 200U;

// Inter-measurement usato durante la calibrazione VHV, in cicli dell'oscillatore interno
static const uint32_t VHV_INTER_MEASUREMENT = 0x00010000U;

// Campioni scartati per preriscaldare il dispositivo prima di una calibrazione
static const uint8_t WARMUP_SAMPLES = 10U;

/**
 * @brief Definisce la somma dei campioni raccolti durante una calibrazione.
 */
typedef struct {
    uint32_t distance_mm;      // Distanza in mm
    uint32_t signal_rate_kcps; // Segnale in kcps
    uint32_t number_of_spad;   // SPAD attivi
} sample_sum_t;

/**
 * @brief Configurazione di default, registri [0x2D, 0x87].
 */
static const uint8_t DEFAULT_CONFIG[] = {
    0x12, // 0x2D: Velocità I2C, bit 2 e 5 (1: fino a 1 MHz)
    0x00, // 0x2E: Livello del bus I2C, bit 0 (0: 1,8 V, 1: AVDD)
    0x00, // 0x2F: Livello del pin di interrupt, bit 0 (0: 1,8 V, 1: AVDD)
    0x11, // 0x30: Polarità dell'interrupt, bit 4 (0: attivo alto, 1: attivo basso)
    0x02, // 0x31: Livello del pin di interrupt, bit 0
    0x00, // 0x32: Riservato
    0x02, // 0x33: Riservato
    0x08, // 0x34: Riservato
    0x00, // 0x35: Riservato
    0x08, // 0x36: Riservato
    0x10, // 0x37: Riservato
    0x01, // 0x38: Riservato
    0x01, // 0x39: Riservato
    0x00, // 0x3A: Riservato
    0x00, // 0x3B: Riservato
    0x00, // 0x3C: Riservato
    0x00, // 0x3D: Riservato
    0xFF, // 0x3E: Riservato
    0x00, // 0x3F: Riservato
    0x0F, // 0x40: Riservato
    0x00, // 0x41: Riservato
    0x00, // 0x42: Riservato
    0x00, // 0x43: Riservato
    0x00, // 0x44: Riservato
    0x00, // 0x45: Riservato
    0x20, // 0x46: Condizione di segnalazione (vl53l4cd_window_t)
    0x0B, // 0x47: Riservato
    0x00, // 0x48: Riservato
    0x00, // 0x49: Riservato
    0x02, // 0x4A: Riservato
    0x14, // 0x4B: Riservato
    0x21, // 0x4C: Riservato
    0x00, // 0x4D: Riservato
    0x00, // 0x4E: Riservato
    0x05, // 0x4F: Riservato
    0x00, // 0x50: Riservato
    0x00, // 0x51: Riservato
    0x00, // 0x52: Riservato
    0x00, // 0x53: Riservato
    0xC8, // 0x54: Riservato
    0x00, // 0x55: Riservato
    0x00, // 0x56: Riservato
    0x38, // 0x57: Riservato
    0xFF, // 0x58: Riservato
    0x01, // 0x59: Riservato
    0x00, // 0x5A: Riservato
    0x08, // 0x5B: Riservato
    0x00, // 0x5C: Riservato
    0x00, // 0x5D: Riservato
    0x01, // 0x5E: Timing-budget A MSB
    0xCC, // 0x5F: Timing-budget A LSB
    0x07, // 0x60: Riservato
    0x01, // 0x61: Timing-budget B MSB
    0xF1, // 0x62: Timing-budget B LSB
    0x05, // 0x63: Riservato
    0x00, // 0x64: Soglia di sigma MSB
    0xA0, // 0x65: Soglia di sigma LSB
    0x00, // 0x66: Soglia del segnale MSB
    0x80, // 0x67: Soglia del segnale LSB
    0x08, // 0x68: Riservato
    0x38, // 0x69: Riservato
    0x00, // 0x6A: Riservato
    0x00, // 0x6B: Riservato
    0x00, // 0x6C: Inter-measurement MSB
    0x00, // 0x6D: Inter-measurement
    0x0F, // 0x6E: Inter-measurement
    0x89, // 0x6F: Inter-measurement LSB
    0x00, // 0x70: Riservato
    0x00, // 0x71: Riservato
    0x00, // 0x72: Soglia di distanza superiore MSB
    0x00, // 0x73: Soglia di distanza superiore LSB
    0x00, // 0x74: Soglia di distanza inferiore MSB
    0x00, // 0x75: Soglia di distanza inferiore LSB
    0x00, // 0x76: Riservato
    0x01, // 0x77: Riservato
    0x07, // 0x78: Riservato
    0x05, // 0x79: Riservato
    0x06, // 0x7A: Riservato
    0x06, // 0x7B: Riservato
    0x00, // 0x7C: Riservato
    0x00, // 0x7D: Riservato
    0x02, // 0x7E: Riservato
    0xC7, // 0x7F: Riservato
    0xFF, // 0x80: Riservato
    0x9B, // 0x81: Riservato
    0x00, // 0x82: Riservato
    0x00, // 0x83: Riservato
    0x00, // 0x84: Riservato
    0x01, // 0x85: Riservato
    0x00, // 0x86: Cancellazione dell'interrupt
    0x00, // 0x87: Avvio delle misure
};

/**
 * @brief Converte lo stato letto dal registro RESULT_RANGE_STATUS in vl53l4cd_range_status_t.
 */
static const uint8_t RANGE_STATUS[24] = {255, 255, 255, 5,   2,   4,   1,  7, 3,   0,   255, 255,
                                         9,   255, 255, 255, 255, 255, 10, 6, 255, 255, 11,  12};

/**
 * @brief Legge un byte (8 bit) da un registro del dispositivo, tramite il protocollo I2C.
 *
 * @param[in]  device               Dispositivo VL53L4CD.
 * @param[in]  reg                  Indirizzo del registro.
 * @param[out] data                 Dati da leggere.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t read_register_8(const vl53l4cd_t *device, const uint16_t reg, uint8_t *data)
{
    // Verifica i parametri
    if (!device || !data)
        return VL53L4CD_ERR_INVALID_ARG;

    VL53L4CD_ERROR_CHECK(device->platform->i2c_read(device->context, reg, 1, data));

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Scrive un byte (8 bit) in un registro del dispositivo, tramite il protocollo I2C.
 *
 * @param[in] device                Dispositivo VL53L4CD.
 * @param[in] reg                   Indirizzo del registro.
 * @param[in] data                  Dati da scrivere.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t write_register_8(
    const vl53l4cd_t *device,
    const uint16_t reg,
    const uint8_t data
)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    VL53L4CD_ERROR_CHECK(device->platform->i2c_write(device->context, reg, 1, &data));

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Legge 2 byte (16 bit) da un registro del dispositivo, tramite il protocollo I2C.
 *
 * @param[in]  device               Dispositivo VL53L4CD.
 * @param[in]  reg                  Indirizzo del registro.
 * @param[out] data                 Dati da leggere.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t read_register_16(const vl53l4cd_t *device, const uint16_t reg, uint16_t *data)
{
    // Verifica i parametri
    if (!device || !data)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t buffer[2];
    VL53L4CD_ERROR_CHECK(device->platform->i2c_read(device->context, reg, 2, buffer));

    // Combina i byte per ricostruire il dato (big-endian: MSB first)
    *data = ((uint16_t)buffer[0] << 8) | ((uint16_t)buffer[1]);

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Scrive 2 byte (16 bit) in un registro del dispositivo, tramite il protocollo I2C.
 *
 * @param[in] device                Dispositivo VL53L4CD.
 * @param[in] reg                   Indirizzo del registro.
 * @param[in] data                  Dati da scrivere.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t write_register_16(
    const vl53l4cd_t *device,
    const uint16_t reg,
    const uint16_t data
)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    // Definisce il buffer (big-endian: MSB first)
    uint8_t buffer[2];
    buffer[0] = (uint8_t)(data >> 8);   // MSB
    buffer[1] = (uint8_t)(data & 0xFF); // LSB

    VL53L4CD_ERROR_CHECK(device->platform->i2c_write(device->context, reg, 2, buffer));

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Legge 4 byte (32 bit) da un registro del dispositivo, tramite il protocollo I2C.
 *
 * @param[in]  device               Dispositivo VL53L4CD.
 * @param[in]  reg                  Indirizzo del registro.
 * @param[out] data                 Dati da leggere.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t read_register_32(const vl53l4cd_t *device, const uint16_t reg, uint32_t *data)
{
    // Verifica i parametri
    if (!device || !data)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t buffer[4];
    VL53L4CD_ERROR_CHECK(device->platform->i2c_read(device->context, reg, 4, buffer));

    // Combina i byte per ricostruire il dato (big-endian: MSB first)
    *data = ((uint32_t)buffer[0] << 24) | ((uint32_t)buffer[1] << 16) | ((uint32_t)buffer[2] << 8) |
        (uint32_t)buffer[3];

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Scrive 4 byte (32 bit) in un registro del dispositivo, tramite il protocollo I2C.
 *
 * @param[in] device                Dispositivo VL53L4CD.
 * @param[in] reg                   Indirizzo del registro.
 * @param[in] data                  Dati da scrivere.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t write_register_32(
    const vl53l4cd_t *device,
    const uint16_t reg,
    const uint32_t data
)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    // Definisce il buffer (big-endian: MSB first)
    uint8_t buffer[4];
    buffer[0] = (uint8_t)(data >> 24);
    buffer[1] = (uint8_t)(data >> 16);
    buffer[2] = (uint8_t)(data >> 8);
    buffer[3] = (uint8_t)(data & 0xFF);

    VL53L4CD_ERROR_CHECK(device->platform->i2c_write(device->context, reg, 4, buffer));

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Legge in burst più registri consecutivi, tramite il protocollo I2C.
 *
 * @param[in]  device               Dispositivo VL53L4CD.
 * @param[in]  reg                  Primo registro da leggere.
 * @param[in]  length               Numero di byte da leggere.
 * @param[out] data                 Buffer in cui salvare i dati letti.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t read_register_burst(
    const vl53l4cd_t *device,
    const uint16_t reg,
    const size_t length,
    uint8_t *data
)
{
    // Verifica i parametri
    if (!device || !data || length == 0U)
        return VL53L4CD_ERR_INVALID_ARG;

    VL53L4CD_ERROR_CHECK(device->platform->i2c_read(device->context, reg, length, data));

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Scrive in burst più registri consecutivi, tramite il protocollo I2C.
 *
 * @param[in] device                Dispositivo VL53L4CD.
 * @param[in] reg                   Primo registro da scrivere.
 * @param[in] length                Numero di byte da scrivere [1, 32].
 * @param[in] data                  Dati da scrivere.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t write_register_burst(
    const vl53l4cd_t *device,
    const uint16_t reg,
    const size_t length,
    const uint8_t *data
)
{
    // Verifica i parametri
    if (!device || !data || length == 0U || length > VL53L4CD_I2C_MAX_WRITE_LENGTH)
        return VL53L4CD_ERR_INVALID_ARG;

    VL53L4CD_ERROR_CHECK(device->platform->i2c_write(device->context, reg, length, data));

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Attende l'avvio del dispositivo o lo scadere del timeout.
 *
 * @param[in] device                Dispositivo VL53L4CD.
 * @param[in] timeout_ms            Tempo massimo di attesa in ms.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
 */
static vl53l4cd_err_t wait_for_boot(const vl53l4cd_t *device, const uint32_t timeout_ms)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t state       = 0;
    uint32_t elapsed_ms = 0;

    do
    {
        VL53L4CD_ERROR_CHECK(vl53l4cd_get_boot_state(device, &state));

        // Boot avvenuto correttamente
        if (state == BOOT_STATE_READY)
            return VL53L4CD_ERR_OK;

        device->platform->delay_ms(WAIT_STEP_MS);
        elapsed_ms += WAIT_STEP_MS;

    } while (elapsed_ms <= timeout_ms);

    return VL53L4CD_ERR_TIMEOUT;
}

/**
 * @brief Attende un nuovo campione o lo scadere del timeout.
 *
 * @param[in] device                Dispositivo VL53L4CD.
 * @param[in] timeout_ms            Tempo massimo di attesa in ms.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
 */
static vl53l4cd_err_t wait_for_data_ready(const vl53l4cd_t *device, const uint32_t timeout_ms)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t ready       = 0;
    uint32_t elapsed_ms = 0;

    do
    {
        VL53L4CD_ERROR_CHECK(vl53l4cd_check_for_data_ready(device, &ready));

        // Campione pronto
        if (ready == 1)
            return VL53L4CD_ERR_OK;

        device->platform->delay_ms(WAIT_STEP_MS);
        elapsed_ms += WAIT_STEP_MS;

    } while (elapsed_ms <= timeout_ms);

    return VL53L4CD_ERR_TIMEOUT;
}

/**
 * @brief Elimina i campioni in attesa di misure precedenti.
 *
 * @param[in] device                Dispositivo VL53L4CD.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t clear_pending_samples(const vl53l4cd_t *device)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    // Il dispositivo conserva fino a due campioni: ogni chiamata ne elimina uno
    VL53L4CD_ERROR_CHECK(vl53l4cd_clear_interrupt(device));

    VL53L4CD_ERROR_CHECK(vl53l4cd_clear_interrupt(device));

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Esegue la calibrazione VHV (very high voltage) e ne attende la fine. Richiede un
 * inter-measurement diverso da zero e la segnalazione di ogni campione. Non ferma le misure.
 *
 * @param[in] device                Dispositivo VL53L4CD.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
 */
static vl53l4cd_err_t run_vhv_calibration(vl53l4cd_t *device)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    // Sospende la callback: il campione non va segnalato all'applicazione
    const vl53l4cd_isr_handler_t isr_handler = device->isr_handler;
    device->isr_handler                      = NULL;

    vl53l4cd_err_t status = clear_pending_samples(device);

    if (status == VL53L4CD_ERR_OK)
        status = write_register_8(device, REG_SYSTEM_START, START_AUTONOMOUS);

    if (status == VL53L4CD_ERR_OK)
        status = wait_for_data_ready(device, STARTUP_TIMEOUT_MS);

    device->isr_handler = isr_handler;

    if (status == VL53L4CD_ERR_OK)
        status = vl53l4cd_clear_interrupt(device);

    return status;
}

/**
 * @brief Preriscalda il dispositivo e somma i campioni validi. Non ferma le misure.
 *
 * @param[in]  device               Dispositivo VL53L4CD.
 * @param[in]  nb_samples           Numero di campioni validi da sommare.
 * @param[out] sum                  Somma dei campioni.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C o troppi campioni non validi.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
 */
static vl53l4cd_err_t collect_samples(
    vl53l4cd_t *device,
    const uint8_t nb_samples,
    sample_sum_t *sum
)
{
    // Verifica i parametri
    if (!device || !sum)
        return VL53L4CD_ERR_INVALID_ARG;

    // Preriscalda il dispositivo
    VL53L4CD_ERROR_CHECK(vl53l4cd_start_ranging(device));

    for (uint8_t i = 0; i < WARMUP_SAMPLES; i++)
    {
        VL53L4CD_ERROR_CHECK(wait_for_data_ready(device, SAMPLE_TIMEOUT_MS));

        VL53L4CD_ERROR_CHECK(vl53l4cd_clear_interrupt(device));
    }

    VL53L4CD_ERROR_CHECK(vl53l4cd_stop_ranging(device));

    // Somma i campioni validi
    *sum = (sample_sum_t){0};

    VL53L4CD_ERROR_CHECK(vl53l4cd_start_ranging(device));

    uint8_t valid = 0;

    // Termina se più della metà dei campioni non è valida
    for (uint16_t i = 0; i < 2 * nb_samples && valid < nb_samples; i++)
    {
        VL53L4CD_ERROR_CHECK(wait_for_data_ready(device, SAMPLE_TIMEOUT_MS));

        vl53l4cd_result_t result;
        VL53L4CD_ERROR_CHECK(vl53l4cd_get_result(device, &result));

        VL53L4CD_ERROR_CHECK(vl53l4cd_clear_interrupt(device));

        // Scarta i campioni non validi
        if (result.range_status != VL53L4CD_RANGE_VALID)
            continue;

        sum->distance_mm += result.distance_mm;
        sum->signal_rate_kcps += result.signal_rate_kcps;
        sum->number_of_spad += result.number_of_spad;
        valid++;
    }

    return (valid == nb_samples) ? VL53L4CD_ERR_OK : VL53L4CD_ERR_FAIL;
}

/**
 * @brief Raccoglie i campioni di una calibrazione e ferma le misure, anche in caso di errore.
 *
 * @param[in]  device               Dispositivo VL53L4CD.
 * @param[in]  nb_samples           Numero di campioni validi da sommare.
 * @param[out] sum                  Somma dei campioni.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C o troppi campioni non validi.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
 */
static vl53l4cd_err_t measure_samples(
    vl53l4cd_t *device,
    const uint8_t nb_samples,
    sample_sum_t *sum
)
{
    // Verifica i parametri
    if (!device || !sum)
        return VL53L4CD_ERR_INVALID_ARG;

    // Salva la condizione di segnalazione da ripristinare
    uint8_t interrupt = 0;
    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_SYSTEM_INTERRUPT, &interrupt));

    // Sospende la callback: i campioni non vanno segnalati all'applicazione
    const vl53l4cd_isr_handler_t isr_handler = device->isr_handler;
    device->isr_handler                      = NULL;

    // Con le soglie attive alcuni campioni non arriverebbero
    vl53l4cd_err_t status = write_register_8(device, REG_SYSTEM_INTERRUPT, VL53L4CD_WINDOW_NONE);

    if (status == VL53L4CD_ERR_OK)
        status = collect_samples(device, nb_samples, sum);

    const vl53l4cd_err_t stop_status = vl53l4cd_stop_ranging(device);

    device->isr_handler = isr_handler;

    // Ripristina la condizione anche in caso di errore
    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_SYSTEM_INTERRUPT, interrupt));

    return (status != VL53L4CD_ERR_OK) ? status : stop_status;
}

vl53l4cd_err_t vl53l4cd_init_core(vl53l4cd_t *device)
{
    // Verifica i parametri
    if (!device || !device->context || !device->platform || !device->platform->i2c_read ||
        !device->platform->i2c_write || !device->platform->delay_ms)
        return VL53L4CD_ERR_INVALID_ARG;

    // Attende l'avvio del dispositivo
    VL53L4CD_ERROR_CHECK(wait_for_boot(device, STARTUP_TIMEOUT_MS));

    // Verifica che il dispositivo sia un VL53L4CD
    uint16_t device_id = 0;
    VL53L4CD_ERROR_CHECK(vl53l4cd_get_device_id(device, &device_id));

    if (device_id != DEVICE_ID)
        return VL53L4CD_ERR_FAIL;

    // Carica in burst la configurazione di default, divisa in blocchi
    for (uint16_t i = 0; i < sizeof(DEFAULT_CONFIG); i += VL53L4CD_I2C_MAX_WRITE_LENGTH)
    {
        size_t length = sizeof(DEFAULT_CONFIG) - i;

        if (length > VL53L4CD_I2C_MAX_WRITE_LENGTH)
            length = VL53L4CD_I2C_MAX_WRITE_LENGTH;

        VL53L4CD_ERROR_CHECK(
            write_register_burst(device, REG_DEFAULT_CONFIG + i, length, &DEFAULT_CONFIG[i])
        );
    }

    // Esegue la calibrazione VHV
    VL53L4CD_ERROR_CHECK(run_vhv_calibration(device));

    // Disabilita l'acquisizione dei dati
    VL53L4CD_ERROR_CHECK(vl53l4cd_stop_ranging(device));

    // Completa la configurazione
    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND, 0x09));

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_VHV_CONFIG_INIT, 0x00));

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_DSS_CONFIG_TARGET_RATE, 0x0500));

    VL53L4CD_ERROR_CHECK(vl53l4cd_set_range_timing(device, 50, 0));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_power_on(const vl53l4cd_t *device)
{
    // Verifica i parametri
    if (!device || !device->platform || !device->platform->xshut_set_level ||
        !device->platform->delay_ms)
        return VL53L4CD_ERR_INVALID_ARG;

    // Imposta il pin xshut su HIGH (abilita l'alimentazione)
    VL53L4CD_ERROR_CHECK(device->platform->xshut_set_level(device->context, 1));

    device->platform->delay_ms(10);

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_power_off(const vl53l4cd_t *device)
{
    // Verifica i parametri
    if (!device || !device->platform || !device->platform->xshut_set_level ||
        !device->platform->update_address || !device->platform->delay_ms)
        return VL53L4CD_ERR_INVALID_ARG;

    // Imposta il pin xshut su LOW (disabilita l'alimentazione)
    VL53L4CD_ERROR_CHECK(device->platform->xshut_set_level(device->context, 0));

    device->platform->delay_ms(10);

    // Da spento il dispositivo perde l'indirizzo I2C impostato
    VL53L4CD_ERROR_CHECK(
        device->platform->update_address(device->context, VL53L4CD_I2C_DEFAULT_ADDRESS)
    );

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_power_reset(const vl53l4cd_t *device)
{
    // Verifica i parametri
    if (!device || !device->platform || !device->platform->xshut_set_level ||
        !device->platform->update_address || !device->platform->delay_ms)
        return VL53L4CD_ERR_INVALID_ARG;

    // Imposta il pin xshut su LOW (disabilita l'alimentazione)
    VL53L4CD_ERROR_CHECK(vl53l4cd_power_off(device));

    // Imposta il pin xshut su HIGH (abilita l'alimentazione)
    VL53L4CD_ERROR_CHECK(vl53l4cd_power_on(device));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_boot_state(const vl53l4cd_t *device, uint8_t *state)
{
    // Verifica i parametri
    if (!device || !state)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_FIRMWARE_SYSTEM_STATUS, &temp));

    *state = temp;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_device_id(const vl53l4cd_t *device, uint16_t *value)
{
    // Verifica i parametri
    if (!device || !value)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_IDENTIFICATION_MODEL_ID, &temp));

    *value = temp;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_i2c_address(const vl53l4cd_t *device, const uint8_t address)
{
    // Verifica i parametri
    if (!device || !device->platform || !device->platform->update_address)
        return VL53L4CD_ERR_INVALID_ARG;

    if (address < VL53L4CD_I2C_MIN_ADDRESS || address > VL53L4CD_I2C_MAX_ADDRESS)
        return VL53L4CD_ERR_INVALID_ARG;

    // Attende il corretto avvio del dispositivo
    VL53L4CD_ERROR_CHECK(wait_for_boot(device, STARTUP_TIMEOUT_MS));

    // Cambia l'indirizzo I2C del dispositivo
    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_I2C_SLAVE_DEVICE_ADDRESS, address));

    // Chiama la funzione per aggiornare gli handle I2C
    VL53L4CD_ERROR_CHECK(device->platform->update_address(device->context, address));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_start_ranging(vl53l4cd_t *device)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    uint32_t inter_measurement = 0;
    VL53L4CD_ERROR_CHECK(read_register_32(device, REG_INTERMEASUREMENT_MS, &inter_measurement));

    uint8_t interrupt = 0;
    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_SYSTEM_INTERRUPT, &interrupt));

    // Con le soglie attive il dispositivo segnala solo i campioni che soddisfano la condizione
    const bool wait_first_sample = interrupt & VL53L4CD_WINDOW_NONE;

    // Sospende la callback: i campioni scartati non vanno segnalati all'applicazione
    const vl53l4cd_isr_handler_t isr_handler = device->isr_handler;
    device->isr_handler                      = NULL;

    vl53l4cd_err_t status = clear_pending_samples(device);

    if (!wait_first_sample)
        device->isr_handler = isr_handler;

    // Senza un inter-measurement le misure sono continue
    const uint8_t start = inter_measurement ? START_AUTONOMOUS : START_CONTINUOUS;

    if (status == VL53L4CD_ERR_OK)
        status = write_register_8(device, REG_SYSTEM_START, start);

    if (status == VL53L4CD_ERR_OK && wait_first_sample)
        status = wait_for_data_ready(device, SAMPLE_TIMEOUT_MS);

    device->isr_handler = isr_handler;

    // Scarta il primo campione
    if (status == VL53L4CD_ERR_OK)
        status = vl53l4cd_clear_interrupt(device);

    // In caso di errore ferma le misure
    if (status != VL53L4CD_ERR_OK)
        vl53l4cd_stop_ranging(device);

    return status;
}

vl53l4cd_err_t vl53l4cd_stop_ranging(const vl53l4cd_t *device)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_SYSTEM_START, START_STOP));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_result(const vl53l4cd_t *device, vl53l4cd_result_t *result)
{
    // Verifica i parametri
    if (!device || !result)
        return VL53L4CD_ERR_INVALID_ARG;

    // Legge in burst i registri [0x89, 0x97], i dati sono in formato big-endian:
    // [0]: stato, [3, 4]: SPAD, [5, 6]: segnale, [7, 8]: luce ambientale, [9, 10]: sigma,
    // [13, 14]: distanza
    uint8_t buffer[15];
    VL53L4CD_ERROR_CHECK(
        read_register_burst(device, REG_RESULT_RANGE_STATUS, sizeof(buffer), buffer)
    );

    // Il numero di SPAD è in formato 8.8: il byte LSB contiene la parte decimale
    const uint8_t number_of_spad = buffer[3];

    // Nessuno SPAD attivo: la comunicazione è riuscita ma la misura non è valida
    if (number_of_spad == 0)
    {
        *result = (vl53l4cd_result_t){.range_status = VL53L4CD_RANGE_OTHER};
        return VL53L4CD_ERR_OK;
    }

    // Gli stati fuori dalla tabella non sono documentati: la misura non è valida
    const uint8_t status = buffer[0] & 0x1FU;

    result->range_status = (status < sizeof(RANGE_STATUS))
        ? (vl53l4cd_range_status_t)RANGE_STATUS[status]
        : VL53L4CD_RANGE_OTHER;

    result->number_of_spad        = number_of_spad;
    result->distance_mm           = (uint16_t)(buffer[13] << 8 | buffer[14]);
    result->sigma_mm              = (uint16_t)(buffer[9] << 8 | buffer[10]) / 4U;
    result->signal_rate_kcps      = (uint32_t)(buffer[5] << 8 | buffer[6]) * 8U;
    result->signal_per_spad_kcps  = result->signal_rate_kcps / number_of_spad;
    result->ambient_rate_kcps     = (uint32_t)(buffer[7] << 8 | buffer[8]) * 8U;
    result->ambient_per_spad_kcps = result->ambient_rate_kcps / number_of_spad;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_range_timing(
    const vl53l4cd_t *device,
    uint32_t *timing_budget_ms,
    uint32_t *inter_measurement_ms
)
{
    // Verifica i parametri
    if (!device || !timing_budget_ms || !inter_measurement_ms)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t osc_frequency = 1, range_config_macrop_high = 0, clock_pll = 1;
    uint32_t temp = 0, ls_byte = 0, ms_byte = 0, macro_period_us = 0;

    // Ottiene l'inter-measurement
    VL53L4CD_ERROR_CHECK(read_register_32(device, REG_INTERMEASUREMENT_MS, &temp));

    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_RESULT_OSC_CALIBRATE_VAL, &clock_pll));

    clock_pll &= 0x03FF;

    // Il dispositivo in funzione non restituisce mai zero
    if (clock_pll == 0)
        return VL53L4CD_ERR_FAIL;

    *inter_measurement_ms =
        (uint32_t)((float)temp / (INTER_MEASUREMENT_FACTOR * (float)clock_pll) + 0.5f);

    // Ottiene il timing-budget
    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_OSC_FREQUENCY, &osc_frequency));

    if (osc_frequency == 0)
        return VL53L4CD_ERR_FAIL;

    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_RANGE_CONFIG_A, &range_config_macrop_high));

    macro_period_us = (2304 * (0x40000000 / osc_frequency)) >> 6;
    ls_byte         = range_config_macrop_high & 0x00FF;
    ms_byte         = (range_config_macrop_high & 0x0F00) >> 8;

    macro_period_us *= 16;

    // Il registro contiene la durata come mantissa (LSB) ed esponente (MSB)
    ls_byte = (ls_byte << ms_byte) + 1;

    *timing_budget_ms = ((ls_byte * (macro_period_us >> 6)) - ((macro_period_us >> 6) >> 1)) >> 12;

    // Modalità continua
    if (temp == 0)
    {
        *timing_budget_ms += 2500;
    }

    // Modalità autonoma
    else
    {
        *timing_budget_ms *= 2;
        *timing_budget_ms += 4300;
    }

    // Converte in ms, arrotondando al valore più vicino
    *timing_budget_ms = (*timing_budget_ms + 500) / 1000;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_range_timing(
    const vl53l4cd_t *device,
    const uint32_t timing_budget_ms,
    const uint32_t inter_measurement_ms
)
{
    // Verifica i parametri
    if (!device || timing_budget_ms < 10 || timing_budget_ms > 200 || inter_measurement_ms > 5000)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t clock_pll = 0, osc_frequency = 0, ms_byte = 0;
    uint32_t macro_period_us = 0, timing_budget_us = 0, ls_byte = 0, temp = 0;

    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_OSC_FREQUENCY, &osc_frequency));

    // Il dispositivo in funzione non restituisce mai zero
    if (osc_frequency == 0)
        return VL53L4CD_ERR_FAIL;

    timing_budget_us = timing_budget_ms * 1000;

    macro_period_us =
        (uint32_t)((uint32_t)2304 * ((uint32_t)0x40000000 / (uint32_t)osc_frequency)) >> 6;

    // Il dispositivo è in modalità continua
    if (inter_measurement_ms == 0)
    {
        VL53L4CD_ERROR_CHECK(write_register_32(device, REG_INTERMEASUREMENT_MS, 0x00));
        timing_budget_us -= 2500;
    }

    // Il dispositivo è in modalità autonoma con risparmio energetico
    else if (inter_measurement_ms > timing_budget_ms)
    {
        VL53L4CD_ERROR_CHECK(read_register_16(device, REG_RESULT_OSC_CALIBRATE_VAL, &clock_pll));

        clock_pll &= 0x3FF;

        if (clock_pll == 0)
            return VL53L4CD_ERR_FAIL;

        const float cycles =
            INTER_MEASUREMENT_FACTOR * (float)inter_measurement_ms * (float)clock_pll;

        VL53L4CD_ERROR_CHECK(write_register_32(device, REG_INTERMEASUREMENT_MS, (uint32_t)cycles));

        timing_budget_us -= 4300;
        timing_budget_us /= 2;
    } else
    {
        return VL53L4CD_ERR_INVALID_ARG;
    }

    ms_byte = 0;
    timing_budget_us <<= 12;
    temp    = macro_period_us * 16;
    ls_byte = ((timing_budget_us + ((temp >> 6) >> 1)) / (temp >> 6)) - 1;

    while ((ls_byte & 0xFFFFFF00U) > 0)
    {
        ls_byte >>= 1;
        ms_byte++;
    }
    ms_byte = (ms_byte << 8) + (ls_byte & 0xFF);

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_RANGE_CONFIG_A, ms_byte));

    ms_byte = 0;
    temp    = macro_period_us * 12;
    ls_byte = ((timing_budget_us + ((temp >> 6) >> 1)) / (temp >> 6)) - 1;

    while ((ls_byte & 0xFFFFFF00U) > 0)
    {
        ls_byte >>= 1;
        ms_byte++;
    }

    ms_byte = (ms_byte << 8) + (ls_byte & 0xFF);
    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_RANGE_CONFIG_B, ms_byte));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_offset(const vl53l4cd_t *device, int16_t *offset_mm)
{
    // Verifica i parametri
    if (!device || !offset_mm)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_RANGE_OFFSET_MM, &temp));

    // L'offset è nei bit [2-12] come numero con segno a 11 bit [-1024, 1023]
    temp <<= 3;
    temp >>= 5;
    *offset_mm = (int16_t)(temp);

    if (*offset_mm >= 1024)
        *offset_mm -= 2048;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_offset(const vl53l4cd_t *device, const int16_t offset_mm)
{
    // Verifica i parametri
    if (!device || offset_mm < -1024 || offset_mm > 1023)
        return VL53L4CD_ERR_INVALID_ARG;

    const uint16_t temp = (uint16_t)((uint16_t)offset_mm * 4);

    // Scrive in burst l'offset [0, 1] e azzera gli offset interno ed esterno [2, 5]
    const uint8_t buffer[6] = {(uint8_t)(temp >> 8), (uint8_t)temp};
    VL53L4CD_ERROR_CHECK(write_register_burst(device, REG_RANGE_OFFSET_MM, sizeof(buffer), buffer));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_xtalk(const vl53l4cd_t *device, uint32_t *xtalk_cps)
{
    // Verifica i parametri
    if (!device || !xtalk_cps)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_XTALK_PLANE_OFFSET_KCPS, &temp));

    // Il registro contiene i kcps moltiplicati per 512
    *xtalk_cps = ((uint32_t)temp * 1000 + 256) / 512;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_xtalk(const vl53l4cd_t *device, const uint32_t xtalk_cps)
{
    // Verifica i parametri
    if (!device || xtalk_cps > XTALK_MAX_CPS)
        return VL53L4CD_ERR_INVALID_ARG;

    // Il registro contiene i kcps moltiplicati per 512
    const uint16_t temp = (uint16_t)((xtalk_cps * 512 + 500) / 1000);

    // Scrive in burst l'xtalk [0, 1] e azzera i gradienti X e Y [2, 5]
    const uint8_t buffer[6] = {(uint8_t)(temp >> 8), (uint8_t)temp};
    VL53L4CD_ERROR_CHECK(
        write_register_burst(device, REG_XTALK_PLANE_OFFSET_KCPS, sizeof(buffer), buffer)
    );

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_detection_thresholds(
    const vl53l4cd_t *device,
    uint16_t *low_dist_mm,
    uint16_t *high_dist_mm,
    vl53l4cd_window_t *window
)
{
    // Verifica i parametri
    if (!device || !low_dist_mm || !high_dist_mm || !window)
        return VL53L4CD_ERR_INVALID_ARG;

    // Legge in burst le soglie: superiore nei bit [16-31], inferiore nei bit [0-15]
    uint32_t thresholds = 0;
    VL53L4CD_ERROR_CHECK(read_register_32(device, REG_THRESH_HIGH, &thresholds));

    uint8_t interrupt = 0;
    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_SYSTEM_INTERRUPT, &interrupt));

    *low_dist_mm  = (uint16_t)thresholds;
    *high_dist_mm = (uint16_t)(thresholds >> 16);

    // Bit 5 attivo: segnala ogni campione. Altrimenti la condizione è nei bit [1:0]
    if (interrupt & VL53L4CD_WINDOW_NONE)
        *window = VL53L4CD_WINDOW_NONE;
    else
        *window = (vl53l4cd_window_t)(interrupt & 0x03);

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_detection_thresholds(
    const vl53l4cd_t *device,
    const uint16_t low_dist_mm,
    const uint16_t high_dist_mm,
    const vl53l4cd_window_t window
)
{
    // Verifica i parametri
    if (!device || low_dist_mm > high_dist_mm ||
        (window > VL53L4CD_WINDOW_INSIDE && window != VL53L4CD_WINDOW_NONE))
        return VL53L4CD_ERR_INVALID_ARG;

    // Scrive in burst le soglie: superiore nei bit [16-31], inferiore nei bit [0-15]
    const uint32_t thresholds = ((uint32_t)high_dist_mm << 16) | low_dist_mm;
    VL53L4CD_ERROR_CHECK(write_register_32(device, REG_THRESH_HIGH, thresholds));

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_SYSTEM_INTERRUPT, (uint8_t)window));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_signal_threshold(const vl53l4cd_t *device, uint16_t *signal_kcps)
{
    // Verifica i parametri
    if (!device || !signal_kcps)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_MIN_COUNT_RATE_RTN_LIMIT_MCPS, &temp));

    *signal_kcps = temp << 3;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_signal_threshold(const vl53l4cd_t *device, const uint16_t signal_kcps)
{
    // Verifica i parametri
    if (!device || signal_kcps > 16383)
        return VL53L4CD_ERR_INVALID_ARG;

    // Il registro contiene i kcps divisi per 8
    const uint16_t temp = signal_kcps >> 3;

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_MIN_COUNT_RATE_RTN_LIMIT_MCPS, temp));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_sigma_threshold(const vl53l4cd_t *device, uint16_t *sigma_mm)
{
    // Verifica i parametri
    if (!device || !sigma_mm)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_RANGE_CONFIG_SIGMA_THRESH, &temp));

    *sigma_mm = temp >> 2;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_sigma_threshold(const vl53l4cd_t *device, const uint16_t sigma_mm)
{
    // Verifica i parametri
    if (!device || sigma_mm > 16383)
        return VL53L4CD_ERR_INVALID_ARG;

    // Il registro contiene i mm moltiplicati per 4
    const uint16_t temp = (uint16_t)(sigma_mm << 2);

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_RANGE_CONFIG_SIGMA_THRESH, temp));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_interrupt_polarity(
    const vl53l4cd_t *device,
    vl53l4cd_int_polarity_t *polarity
)
{
    // Verifica i parametri
    if (!device || !polarity)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_GPIO_HV_MUX_CTRL, &temp));

    if (temp & MASK_GPIO_HV_MUX_CTRL_POLARITY)
        *polarity = VL53L4CD_INT_ACTIVE_LOW;
    else
        *polarity = VL53L4CD_INT_ACTIVE_HIGH;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_interrupt_polarity(
    const vl53l4cd_t *device,
    const vl53l4cd_int_polarity_t polarity
)
{
    // Verifica i parametri
    if (!device || (polarity != VL53L4CD_INT_ACTIVE_LOW && polarity != VL53L4CD_INT_ACTIVE_HIGH))
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_GPIO_HV_MUX_CTRL, &temp));

    // Modifica il solo bit della polarità
    if (polarity == VL53L4CD_INT_ACTIVE_LOW)
        temp |= MASK_GPIO_HV_MUX_CTRL_POLARITY;
    else
        temp &= (uint8_t)~MASK_GPIO_HV_MUX_CTRL_POLARITY;

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_GPIO_HV_MUX_CTRL, temp));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_check_for_data_ready(const vl53l4cd_t *device, uint8_t *value)
{
    // Verifica i parametri
    if (!device || !value)
        return VL53L4CD_ERR_INVALID_ARG;

    // Legge in burst la polarità (GPIO_HV_MUX_CTRL) e il livello (GPIO_TIO_HV_STATUS) del pin
    uint16_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_GPIO_HV_MUX_CTRL, &temp));

    // Il campione è pronto quando il pin è al livello attivo
    const uint8_t active_level = ((temp >> 8) & MASK_GPIO_HV_MUX_CTRL_POLARITY) ? 0U : 1U;
    const uint8_t level        = temp & MASK_GPIO_TIO_HV_STATUS_LEVEL;

    *value = (level == active_level) ? 1U : 0U;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_clear_interrupt(const vl53l4cd_t *device)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_SYSTEM_INTERRUPT_CLEAR, 0x01));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_isr_handler(
    vl53l4cd_t *device,
    const vl53l4cd_isr_handler_t handler,
    void *context
)
{
    // Verifica i parametri
    if (!device || !handler)
        return VL53L4CD_ERR_INVALID_ARG;

    // Imposta prima il contesto: la ISR potrebbe essere già attiva
    device->isr_context = context;
    device->isr_handler = handler;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_calibrate_offset(
    vl53l4cd_t *device,
    const uint16_t target_dist_mm,
    const uint8_t nb_samples,
    int16_t *measured_offset_mm
)
{
    // Verifica i parametri
    if (!device || !measured_offset_mm || target_dist_mm < 50 || target_dist_mm > 1000 ||
        nb_samples < 5)
        return VL53L4CD_ERR_INVALID_ARG;

    // Salva i registri dell'offset [0x1E, 0x23]
    uint8_t backup[6];
    VL53L4CD_ERROR_CHECK(read_register_burst(device, REG_RANGE_OFFSET_MM, sizeof(backup), backup));

    // Misura la distanza senza correzione
    sample_sum_t sum      = {0};
    vl53l4cd_err_t status = vl53l4cd_set_offset(device, 0);

    if (status == VL53L4CD_ERR_OK)
        status = measure_samples(device, nb_samples, &sum);

    if (status == VL53L4CD_ERR_OK)
    {
        // Distanza media, arrotondata al valore più vicino
        const int32_t distance_mm = (int32_t)((sum.distance_mm + nb_samples / 2) / nb_samples);
        const int32_t offset_mm   = (int32_t)target_dist_mm - distance_mm;

        // Un offset fuori dal registro indica una misura errata
        if (offset_mm < -1024)
            status = VL53L4CD_ERR_FAIL;
        else
            status = vl53l4cd_set_offset(device, (int16_t)offset_mm);

        if (status == VL53L4CD_ERR_OK)
            *measured_offset_mm = (int16_t)offset_mm;
    }

    // In caso di errore ripristina l'offset precedente
    if (status != VL53L4CD_ERR_OK)
        write_register_burst(device, REG_RANGE_OFFSET_MM, sizeof(backup), backup);

    return status;
}

vl53l4cd_err_t vl53l4cd_calibrate_xtalk(
    vl53l4cd_t *device,
    const uint16_t target_dist_mm,
    const uint8_t nb_samples,
    uint32_t *measured_xtalk_cps
)
{
    // Verifica i parametri
    if (!device || !measured_xtalk_cps || target_dist_mm < 50 || target_dist_mm > 5000 ||
        nb_samples < 5)
        return VL53L4CD_ERR_INVALID_ARG;

    // Salva i registri dell'xtalk [0x16, 0x1B]
    uint8_t backup[6];
    VL53L4CD_ERROR_CHECK(
        read_register_burst(device, REG_XTALK_PLANE_OFFSET_KCPS, sizeof(backup), backup)
    );

    // Misura il segnale senza correzione
    sample_sum_t sum      = {0};
    vl53l4cd_err_t status = vl53l4cd_set_xtalk(device, 0);

    if (status == VL53L4CD_ERR_OK)
        status = measure_samples(device, nb_samples, &sum);

    if (status == VL53L4CD_ERR_OK)
    {
        const float distance_mm = (float)sum.distance_mm / (float)nb_samples;
        const float signal_cps  = 1000.0f * (float)sum.signal_rate_kcps / (float)sum.number_of_spad;

        // Il vetro riduce la distanza misurata: la parte mancante è il segnale che riflette
        const float xtalk_cps = signal_cps * (1.0f - distance_mm / (float)target_dist_mm);

        // Se la distanza non è ridotta non serve nessuna correzione
        const uint32_t value = (xtalk_cps > 0.0f) ? (uint32_t)(xtalk_cps + 0.5f) : 0;

        // Un valore fuori dal registro indica una misura errata
        if (value > XTALK_MAX_CPS)
            status = VL53L4CD_ERR_FAIL;
        else
            status = vl53l4cd_set_xtalk(device, value);

        if (status == VL53L4CD_ERR_OK)
            *measured_xtalk_cps = value;
    }

    // In caso di errore ripristina l'xtalk precedente
    if (status != VL53L4CD_ERR_OK)
        write_register_burst(device, REG_XTALK_PLANE_OFFSET_KCPS, sizeof(backup), backup);

    return status;
}

vl53l4cd_err_t vl53l4cd_start_temperature_update(vl53l4cd_t *device)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    // Salva la configurazione da ripristinare
    uint32_t inter_measurement = 0;
    VL53L4CD_ERROR_CHECK(read_register_32(device, REG_INTERMEASUREMENT_MS, &inter_measurement));

    uint8_t interrupt = 0;
    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_SYSTEM_INTERRUPT, &interrupt));

    // Dopo l'arresto il dispositivo conclude la misura in corso: ne attende la fine
    device->platform->delay_ms(MAX_TIMING_BUDGET_MS);

    // Con un inter-measurement nullo o con le soglie attive la calibrazione non terminerebbe
    vl53l4cd_err_t status =
        write_register_32(device, REG_INTERMEASUREMENT_MS, VHV_INTER_MEASUREMENT);

    if (status == VL53L4CD_ERR_OK)
        status = write_register_8(device, REG_SYSTEM_INTERRUPT, VL53L4CD_WINDOW_NONE);

    if (status == VL53L4CD_ERR_OK)
        status = write_register_8(device, REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND, 0x81);

    if (status == VL53L4CD_ERR_OK)
        status = write_register_8(device, REG_VHV_CONFIG_INIT, 0x92);

    if (status == VL53L4CD_ERR_OK)
        status = run_vhv_calibration(device);

    // Ferma il dispositivo e ripristina la configurazione, anche in caso di errore
    VL53L4CD_ERROR_CHECK(vl53l4cd_stop_ranging(device));

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND, 0x09));

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_VHV_CONFIG_INIT, 0x00));

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_SYSTEM_INTERRUPT, interrupt));

    VL53L4CD_ERROR_CHECK(write_register_32(device, REG_INTERMEASUREMENT_MS, inter_measurement));

    return status;
}
