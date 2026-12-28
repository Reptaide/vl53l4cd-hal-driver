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
 * @brief Macro per interrompere l'esecuzione in caso una funzione restituisca un errore.
 */
#define VL53L4CD_ERROR_CHECK(func)                                                                 \
    do                                                                                             \
    {                                                                                              \
        vl53l4cd_err_t __err = (func);                                                             \
        if (__err != VL53L4CD_ERR_OK)                                                              \
            return __err;                                                                          \
    } while (0)

/**
 * @brief Definizione dei registri.
 */
static const uint16_t REG_I2C_SLAVE_DEVICE_ADDRESS             = 0x0001;
static const uint16_t REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND = 0x0008;
static const uint16_t REG_XTALK_PLANE_OFFSET_KCPS              = 0x0016;
static const uint16_t REG_XTALK_X_PLANE_GRADIENT_KCPS          = 0x0018;
static const uint16_t REG_XTALK_Y_PLANE_GRADIENT_KCPS          = 0x001A;
static const uint16_t REG_RANGE_OFFSET_MM                      = 0x001E;
static const uint16_t REG_INNER_OFFSET_MM                      = 0x0020;
static const uint16_t REG_OUTER_OFFSET_MM                      = 0x0022;
static const uint16_t REG_GPIO_HV_MUX_CTRL                     = 0x0030;
static const uint16_t REG_GPIO_TIO_HV_STATUS                   = 0x0031;
static const uint16_t REG_SYSTEM_INTERRUPT                     = 0x0046;
static const uint16_t REG_RANGE_CONFIG_A                       = 0x005E;
static const uint16_t REG_RANGE_CONFIG_B                       = 0x0061;
static const uint16_t REG_RANGE_CONFIG_SIGMA_THRESH            = 0x0064;
static const uint16_t REG_MIN_COUNT_RATE_RTN_LIMIT_MCPS        = 0x0066;
static const uint16_t REG_INTERMEASUREMENT_MS                  = 0x006C;
static const uint16_t REG_THRESH_HIGH                          = 0x0072;
static const uint16_t REG_THRESH_LOW                           = 0x0074;
static const uint16_t REG_SYSTEM_INTERRUPT_CLEAR               = 0x0086;
static const uint16_t REG_SYSTEM_START                         = 0x0087;
static const uint16_t REG_RESULT_RANGE_STATUS                  = 0x0089;
static const uint16_t REG_RESULT_OSC_CALIBRATE_VAL             = 0x00DE;
static const uint16_t REG_FIRMWARE_SYSTEM_STATUS               = 0x00E5;
static const uint16_t REG_IDENTIFICATION_MODEL_ID              = 0x010F;

// Questo è l'indirizzo univoco per il sensore VL53L4CD
static const uint16_t VL53L4CD_SENSOR_ID = 0xEBAA;

// Converte l'inter-measurement da ms a cicli dell'oscillatore interno
static const float INTER_MEASUREMENT_FACTOR = 1.055f;

// Valore massimo di xtalk contenuto nel registro, in cps/SPAD
static const uint32_t XTALK_MAX_CPS = 127998;

// Intervallo tra due letture durante un'attesa, in ms
static const uint32_t WAIT_STEP_MS = 10;

// Tempo massimo di avvio e di calibrazione VHV, in ms
static const uint32_t STARTUP_TIMEOUT_MS = 1000;

// Tempo massimo di arrivo di un campione, in ms: inter-measurement massimo (5000) più un margine
static const uint32_t SAMPLE_TIMEOUT_MS = 6000;

// Durata massima di una misura (timing-budget), in ms
static const uint32_t MAX_TIMING_BUDGET_MS = 200;

// Inter-measurement usato durante la calibrazione VHV, in cicli dell'oscillatore interno
static const uint32_t VHV_INTER_MEASUREMENT = 0x00010000;

// Campioni scartati per preriscaldare il sensore prima di una calibrazione
static const uint8_t WARMUP_SAMPLES = 10;

/**
 * @brief Definisce la somma dei campioni raccolti durante una calibrazione.
 */
typedef struct {
    uint32_t distance_mm;      // Distanza in mm
    uint32_t signal_rate_kcps; // Segnale in kcps
    uint32_t number_of_spad;   // SPAD attivi
} sample_sum_t;

/**
 * @brief Valori di default dei registri durante lo stato power of reset.
 */
static const uint8_t REG_POR_CONFIG[] = {
    0x12, // 0x2D : Imposta i bit 2 e 5 a uno per la modalità fast plus (1MHz I2C), altrimenti non
          // toccare
    0x00, // 0x2E : Bit 0 = Impostalo a zero se I2C è pulled-up a 1.8V, oppure impostalo a uno
          // (pulled-up a AVDD)
    0x00, // 0x2F : Bit 0 = Impostalo a zero se è pulled-up a 1.8V, oppure impostalo a uno
          // (pulled-up a AVDD)
    0x11, // 0x30 : Imposta il bit 4 a zero per un interrupt active-high e uno per active-low (i bit
          // 3:0 devono essere 0x01)
    0x02, // 0x31 : Bit 1 = Interrupt a seconda della polarità
    0x00, // 0x32 : Non modificabile dall'utente
    0x02, // 0x33 : Non modificabile dall'utente
    0x08, // 0x34 : Non modificabile dall'utente
    0x00, // 0x35 : Non modificabile dall'utente
    0x08, // 0x36 : Non modificabile dall'utente
    0x10, // 0x37 : Non modificabile dall'utente
    0x01, // 0x38 : Non modificabile dall'utente
    0x01, // 0x39 : Non modificabile dall'utente
    0x00, // 0x3A : Non modificabile dall'utente
    0x00, // 0x3B : Non modificabile dall'utente
    0x00, // 0x3C : Non modificabile dall'utente
    0x00, // 0x3D : Non modificabile dall'utente
    0xFF, // 0x3E : Non modificabile dall'utente
    0x00, // 0x3F : Non modificabile dall'utente
    0x0F, // 0x40 : Non modificabile dall'utente
    0x00, // 0x41 : Non modificabile dall'utente
    0x00, // 0x42 : Non modificabile dall'utente
    0x00, // 0x43 : Non modificabile dall'utente
    0x00, // 0x44 : Non modificabile dall'utente
    0x00, // 0x45 : Non modificabile dall'utente
    0x20, // 0x46 : Configurazione interrrupt 0=level low, 1=level high, 2=fuori intervallo,
          // 3->dentro intervallo, 0x20=nuovo campione pronto
    0x0B, // 0x47 : Non modificabile dall'utente
    0x00, // 0x48 : Non modificabile dall'utente
    0x00, // 0x49 : Non modificabile dall'utente
    0x02, // 0x4A : Non modificabile dall'utente
    0x14, // 0x4B : Non modificabile dall'utente
    0x21, // 0x4C : Non modificabile dall'utente
    0x00, // 0x4D : Non modificabile dall'utente
    0x00, // 0x4E : Non modificabile dall'utente
    0x05, // 0x4F : Non modificabile dall'utente
    0x00, // 0x50 : Non modificabile dall'utente
    0x00, // 0x51 : Non modificabile dall'utente
    0x00, // 0x52 : Non modificabile dall'utente
    0x00, // 0x53 : Non modificabile dall'utente
    0xC8, // 0x54 : Non modificabile dall'utente
    0x00, // 0x55 : Non modificabile dall'utente
    0x00, // 0x56 : Non modificabile dall'utente
    0x38, // 0x57 : Non modificabile dall'utente
    0xFF, // 0x58 : Non modificabile dall'utente
    0x01, // 0x59 : Non modificabile dall'utente
    0x00, // 0x5A : Non modificabile dall'utente
    0x08, // 0x5B : Non modificabile dall'utente
    0x00, // 0x5C : Non modificabile dall'utente
    0x00, // 0x5D : Non modificabile dall'utente
    0x01, // 0x5E : Non modificabile dall'utente
    0xCC, // 0x5F : Non modificabile dall'utente
    0x07, // 0x60 : Non modificabile dall'utente
    0x01, // 0x61 : Non modificabile dall'utente
    0xF1, // 0x62 : Non modificabile dall'utente
    0x05, // 0x63 : Non modificabile dall'utente
    0x00, // 0x64 : Soglia sigma MSB
    0xA0, // 0x65 : Soglia sigma LSB
    0x00, // 0x66 : Conteggio minimo MSB
    0x80, // 0x67 : Conteggio minimo LSB
    0x08, // 0x68 : Non modificabile dall'utente
    0x38, // 0x69 : Non modificabile dall'utente
    0x00, // 0x6A : Non modificabile dall'utente
    0x00, // 0x6B : Non modificabile dall'utente
    0x00, // 0x6C : Periodo di intermisurazione MSB
    0x00, // 0x6D : Periodo di intermisurazione
    0x0F, // 0x6E : Periodo di intermisurazione
    0x89, // 0x6F : Periodo di intermisurazione LSB
    0x00, // 0x70 : Non modificabile dall'utente
    0x00, // 0x71 : Non modificabile dall'utente
    0x00, // 0x72 : Soglia alta distanza MSB
    0x00, // 0x73 : Soglia alta distanza LSB
    0x00, // 0x74 : Soglia bassa distanza MSB
    0x00, // 0x75 : Soglia bassa distanza LSB
    0x00, // 0x76 : Non modificabile dall'utente
    0x01, // 0x77 : Non modificabile dall'utente
    0x07, // 0x78 : Non modificabile dall'utente
    0x05, // 0x79 : Non modificabile dall'utente
    0x06, // 0x7A : Non modificabile dall'utente
    0x06, // 0x7B : Non modificabile dall'utente
    0x00, // 0x7C : Non modificabile dall'utente
    0x00, // 0x7D : Non modificabile dall'utente
    0x02, // 0x7E : Non modificabile dall'utente
    0xC7, // 0x7F : Non modificabile dall'utente
    0xFF, // 0x80 : Non modificabile dall'utente
    0x9B, // 0x81 : Non modificabile dall'utente
    0x00, // 0x82 : Non modificabile dall'utente
    0x00, // 0x83 : Non modificabile dall'utente
    0x00, // 0x84 : Non modificabile dall'utente
    0x01, // 0x85 : Non modificabile dall'utente
    0x00, // 0x86 : Elimina l'interrupt
    0x00  // 0x87 : Avvio della misurazione. Se si vuole un avvio automatico, dopo l'init, inserire
          // 0x40 nel registro 0x87
};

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
static vl53l4cd_err_t read_register_8(vl53l4cd_t *device, const uint16_t reg, uint8_t *data)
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
static vl53l4cd_err_t write_register_8(vl53l4cd_t *device, const uint16_t reg, uint8_t data)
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
static vl53l4cd_err_t read_register_16(vl53l4cd_t *device, const uint16_t reg, uint16_t *data)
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
static vl53l4cd_err_t write_register_16(vl53l4cd_t *device, const uint16_t reg, uint16_t data)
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
static vl53l4cd_err_t read_register_32(vl53l4cd_t *device, const uint16_t reg, uint32_t *data)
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
static vl53l4cd_err_t write_register_32(vl53l4cd_t *device, const uint16_t reg, uint32_t data)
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
 * @brief Attende l'avvio del dispositivo o lo scadere del timeout.
 *
 * @param[in] device                Dispositivo VL53L4CD.
 * @param[in] timeout_ms            Tempo massimo di attesa in ms.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
 */
static vl53l4cd_err_t wait_for_boot(vl53l4cd_t *device, const uint32_t timeout_ms)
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
        if (state == 0x03)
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
static vl53l4cd_err_t wait_for_data_ready(vl53l4cd_t *device, const uint32_t timeout_ms)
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
 * @brief Elimina i campioni in attesa di una misurazione precedente.
 *
 * @param[in] device                Dispositivo VL53L4CD.
 * @retval VL53L4CD_ERR_OK          Successo.
 * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
 * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
 * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
 */
static vl53l4cd_err_t clear_pending_samples(vl53l4cd_t *device)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    // Il sensore conserva fino a due campioni: ogni chiamata ne elimina uno
    VL53L4CD_ERROR_CHECK(vl53l4cd_clear_interrupt(device));

    VL53L4CD_ERROR_CHECK(vl53l4cd_clear_interrupt(device));

    return VL53L4CD_ERR_OK;
}

/**
 * @brief Esegue la calibrazione VHV (very high voltage) e ne attende la fine. Richiede un
 * inter-measurement diverso da zero e la segnalazione di ogni campione. Non ferma la misurazione.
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
        status = write_register_8(device, REG_SYSTEM_START, 0x40);

    if (status == VL53L4CD_ERR_OK)
        status = wait_for_data_ready(device, STARTUP_TIMEOUT_MS);

    device->isr_handler = isr_handler;

    if (status == VL53L4CD_ERR_OK)
        status = vl53l4cd_clear_interrupt(device);

    return status;
}

/**
 * @brief Preriscalda il sensore e somma i campioni validi. Non ferma la misurazione.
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

    // Preriscalda il sensore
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
        if (result.range_status != 0)
            continue;

        sum->distance_mm += result.distance_mm;
        sum->signal_rate_kcps += result.signal_rate_kcps;
        sum->number_of_spad += result.number_of_spad;
        valid++;
    }

    return (valid == nb_samples) ? VL53L4CD_ERR_OK : VL53L4CD_ERR_FAIL;
}

/**
 * @brief Raccoglie i campioni di una calibrazione e ferma la misurazione, anche in caso di errore.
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
    if (!device || !device->platform || !device->platform->i2c_read ||
        !device->platform->i2c_write || !device->platform->delay_ms)
        return VL53L4CD_ERR_INVALID_ARG;

    // Attende l'avvio del sensore
    VL53L4CD_ERROR_CHECK(wait_for_boot(device, STARTUP_TIMEOUT_MS));

    // Verifica che il dispositivo sia un VL53L4CD
    uint16_t sensor_id = 0;
    VL53L4CD_ERROR_CHECK(vl53l4cd_get_device_id(device, &sensor_id));

    if (sensor_id != VL53L4CD_SENSOR_ID)
        return VL53L4CD_ERR_FAIL;

    // Carica la configurazione di default
    uint8_t address = 0;
    for (address = 0x2D; address <= 0x87; address++)
        VL53L4CD_ERROR_CHECK(write_register_8(device, address, REG_POR_CONFIG[address - 0x2D]));

    // Esegue la calibrazione VHV
    VL53L4CD_ERROR_CHECK(run_vhv_calibration(device));

    // Disabilita l'acquisizione dei dati
    VL53L4CD_ERROR_CHECK(vl53l4cd_stop_ranging(device));

    // Completa la configurazione
    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND, 0x09));

    VL53L4CD_ERROR_CHECK(write_register_8(device, 0x0B, 0x00));

    VL53L4CD_ERROR_CHECK(write_register_16(device, 0x0024, 0x0500));

    VL53L4CD_ERROR_CHECK(vl53l4cd_set_range_timing(device, 50, 0));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_power_on(vl53l4cd_t *device)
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

vl53l4cd_err_t vl53l4cd_power_off(vl53l4cd_t *device)
{
    // Verifica i parametri
    if (!device || !device->platform || !device->platform->xshut_set_level ||
        !device->platform->delay_ms)
        return VL53L4CD_ERR_INVALID_ARG;

    // Imposta il pin xshut su LOW (disabilita l'alimentazione)
    VL53L4CD_ERROR_CHECK(device->platform->xshut_set_level(device->context, 0));

    device->platform->delay_ms(10);

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_power_reset(vl53l4cd_t *device)
{
    // Verifica i parametri
    if (!device || !device->platform || !device->platform->xshut_set_level ||
        !device->platform->delay_ms)
        return VL53L4CD_ERR_INVALID_ARG;

    // Imposta il pin xshut su LOW (disabilita l'alimentazione)
    VL53L4CD_ERROR_CHECK(vl53l4cd_power_off(device));

    // Imposta il pin xshut su HIGH (abilita l'alimentazione)
    VL53L4CD_ERROR_CHECK(vl53l4cd_power_on(device));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_boot_state(vl53l4cd_t *device, uint8_t *state)
{
    // Verifica i parametri
    if (!device || !state)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_FIRMWARE_SYSTEM_STATUS, &temp));

    *state = temp;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_device_id(vl53l4cd_t *device, uint16_t *value)
{
    // Verifica i parametri
    if (!device || !value)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_IDENTIFICATION_MODEL_ID, &temp));

    *value = temp;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_i2c_address(vl53l4cd_t *device, const uint8_t address)
{
    // Verifica i parametri
    if (!device || !device->platform || !device->platform->update_address)
        return VL53L4CD_ERR_INVALID_ARG;

    if (address < VL53L4CD_I2C_MIN_ADDRESS || address > VL53L4CD_I2C_MAX_ADDRESS)
        return VL53L4CD_ERR_INVALID_ARG;

    // Attende il corretto avvio del sensore
    VL53L4CD_ERROR_CHECK(wait_for_boot(device, STARTUP_TIMEOUT_MS));

    // Cambia l'indirizzo I2C del sensore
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

    // Con le soglie attive il sensore segnala solo i campioni che soddisfano la condizione
    const bool wait_first_sample = interrupt & VL53L4CD_WINDOW_NONE;

    // Sospende la callback: i campioni scartati non vanno segnalati all'applicazione
    const vl53l4cd_isr_handler_t isr_handler = device->isr_handler;
    device->isr_handler                      = NULL;

    vl53l4cd_err_t status = clear_pending_samples(device);

    if (!wait_first_sample)
        device->isr_handler = isr_handler;

    // Avvia il sensore in modalità continua (0x21) o autonoma (0x40)
    if (status == VL53L4CD_ERR_OK)
        status = write_register_8(device, REG_SYSTEM_START, inter_measurement ? 0x40 : 0x21);

    if (status == VL53L4CD_ERR_OK && wait_first_sample)
        status = wait_for_data_ready(device, SAMPLE_TIMEOUT_MS);

    device->isr_handler = isr_handler;

    // Scarta il primo campione
    if (status == VL53L4CD_ERR_OK)
        status = vl53l4cd_clear_interrupt(device);

    // In caso di errore non lascia la misurazione attiva
    if (status != VL53L4CD_ERR_OK)
        vl53l4cd_stop_ranging(device);

    return status;
}

vl53l4cd_err_t vl53l4cd_stop_ranging(vl53l4cd_t *device)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_SYSTEM_START, 0x00));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_result(vl53l4cd_t *device, vl53l4cd_result_t *result)
{
    // Verifica i parametri
    if (!device || !result)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t status_rtn[24] = {255, 255, 255, 5,   2,   4,   1,  7, 3,   0,   255, 255,
                              9,   13,  255, 255, 255, 255, 10, 6, 255, 255, 11,  12};

    // Legge tutti i byte in modo consecutivo (0x89=range_status, 0x97=distance_lsb)
    // Questo approccio è più veloce che leggere singolarmente i registri
    // 0x89 : Registro RANGE_STATUS buffer[0]
    // 0x8A : Riservato
    // 0x8B : Riservato
    // 0x8C : Registro SPAD_NB (MSB) buffer[3]
    // 0x8D : Registro SPAD_NB (LSB) buffer[4]
    // 0x8E : Registro SIGNAL_RATE (MSB) buffer[5]
    // 0x8F : Registro SIGNAL_RATE (LSB) buffer[6]
    // 0x90 : Registro AMBIENT_RATE (MSB) buffer[7]
    // 0x91 : Registro AMBIENT_RATE (LSB) buffer[8]
    // 0x92 : Registro SIGMA (MSB) buffer[9]
    // 0x93 : Registro SIGMA (LSB) buffer[10]
    // 0x94 : Riservato
    // 0x95 : Riservato
    // 0x96 : Registro DISTANCE (MSB) buffer[13]
    // 0x97 : Registro DISTANCE (LSB) buffer[14]

    uint8_t buffer[15];
    VL53L4CD_ERROR_CHECK(
        device->platform->i2c_read(device->context, REG_RESULT_RANGE_STATUS, 15, buffer)
    );

    // Anche se il campo "number_of_spad" è a 16 bit, questo viene poi
    // diviso per 256, il che equivale a uno shift a destra di 8 bit.
    // In altre parole, la parte LSB di questo campo non viene utilizzata.
    const uint8_t number_of_spad = buffer[3];

    // Nessuno SPAD attivo: la comunicazione è riuscita ma la misura non è valida
    if (number_of_spad == 0)
    {
        *result = (vl53l4cd_result_t){.range_status = 255};
        return VL53L4CD_ERR_OK;
    }

    // Gli stati fuori dalla tabella non sono documentati: la misura non è valida
    const uint8_t status = buffer[0] & 0x1F;

    result->range_status          = (status < 24) ? status_rtn[status] : 255;
    result->number_of_spad        = number_of_spad;
    result->signal_rate_kcps      = (uint32_t)((uint16_t)buffer[5] << 8 | (uint16_t)buffer[6]) * 8;
    result->ambient_rate_kcps     = (uint32_t)((uint16_t)buffer[7] << 8 | (uint16_t)buffer[8]) * 8;
    result->sigma_mm              = ((uint16_t)buffer[9] << 8 | (uint16_t)buffer[10]) / 4;
    result->distance_mm           = (uint16_t)buffer[13] << 8 | (uint16_t)buffer[14];
    result->signal_per_spad_kcps  = result->signal_rate_kcps / result->number_of_spad;
    result->ambient_per_spad_kcps = result->ambient_rate_kcps / result->number_of_spad;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_range_timing(
    vl53l4cd_t *device,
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

    // Il sensore in funzione non restituisce mai zero
    if (clock_pll == 0)
        return VL53L4CD_ERR_FAIL;

    *inter_measurement_ms =
        (uint32_t)((float)temp / (INTER_MEASUREMENT_FACTOR * (float)clock_pll) + 0.5f);

    // Ottiene il timing-budget
    VL53L4CD_ERROR_CHECK(read_register_16(device, 0x0006, &osc_frequency));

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
    vl53l4cd_t *device,
    const uint32_t timing_budget_ms,
    const uint32_t inter_measurement_ms
)
{
    // Verifica i parametri
    if (!device || timing_budget_ms < 10 || timing_budget_ms > 200 || inter_measurement_ms > 5000)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t clock_pll = 0, osc_frequency = 0, ms_byte = 0;
    uint32_t macro_period_us = 0, timing_budget_us = 0, ls_byte = 0, temp = 0;

    VL53L4CD_ERROR_CHECK(read_register_16(device, 0x0006, &osc_frequency));

    // Il sensore in funzione non restituisce mai zero
    if (osc_frequency == 0)
        return VL53L4CD_ERR_FAIL;

    timing_budget_us = timing_budget_ms * 1000;

    macro_period_us =
        (uint32_t)((uint32_t)2304 * ((uint32_t)0x40000000 / (uint32_t)osc_frequency)) >> 6;

    // Il sensore è in modalità continua
    if (inter_measurement_ms == 0)
    {
        VL53L4CD_ERROR_CHECK(write_register_32(device, REG_INTERMEASUREMENT_MS, 0x00));
        timing_budget_us -= 2500;
    }

    // Il sensore è in modalità autonoma con risparmio energetico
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

vl53l4cd_err_t vl53l4cd_get_offset(vl53l4cd_t *device, int16_t *offset_mm)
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

vl53l4cd_err_t vl53l4cd_set_offset(vl53l4cd_t *device, const int16_t offset_mm)
{
    // Verifica i parametri
    if (!device || offset_mm < -1024 || offset_mm > 1023)
        return VL53L4CD_ERR_INVALID_ARG;

    const uint16_t temp = (uint16_t)((uint16_t)offset_mm * 4);

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_RANGE_OFFSET_MM, temp));

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_INNER_OFFSET_MM, 0x0000));

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_OUTER_OFFSET_MM, 0x0000));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_xtalk(vl53l4cd_t *device, uint32_t *xtalk_cps)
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

vl53l4cd_err_t vl53l4cd_set_xtalk(vl53l4cd_t *device, const uint32_t xtalk_cps)
{
    // Verifica i parametri
    if (!device || xtalk_cps > XTALK_MAX_CPS)
        return VL53L4CD_ERR_INVALID_ARG;

    // Il registro contiene i kcps moltiplicati per 512
    const uint16_t temp = (uint16_t)((xtalk_cps * 512 + 500) / 1000);

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_XTALK_X_PLANE_GRADIENT_KCPS, 0x0000));

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_XTALK_Y_PLANE_GRADIENT_KCPS, 0x0000));

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_XTALK_PLANE_OFFSET_KCPS, temp));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_detection_thresholds(
    vl53l4cd_t *device,
    uint16_t *low_dist_mm,
    uint16_t *high_dist_mm,
    vl53l4cd_window_t *window
)
{
    // Verifica i parametri
    if (!device || !low_dist_mm || !high_dist_mm || !window)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t temp_8   = 0;
    uint16_t temp_16 = 0;

    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_THRESH_LOW, &temp_16));

    *low_dist_mm = temp_16;

    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_THRESH_HIGH, &temp_16));

    *high_dist_mm = temp_16;

    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_SYSTEM_INTERRUPT, &temp_8));

    // Bit 5 attivo: segnala ogni campione. Altrimenti la condizione è nei bit [1:0]
    if (temp_8 & VL53L4CD_WINDOW_NONE)
        *window = VL53L4CD_WINDOW_NONE;
    else
        *window = (vl53l4cd_window_t)(temp_8 & 0x03);

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_detection_thresholds(
    vl53l4cd_t *device,
    const uint16_t low_dist_mm,
    const uint16_t high_dist_mm,
    const vl53l4cd_window_t window
)
{
    // Verifica i parametri
    if (!device || low_dist_mm > high_dist_mm ||
        (window > VL53L4CD_WINDOW_INSIDE && window != VL53L4CD_WINDOW_NONE))
        return VL53L4CD_ERR_INVALID_ARG;

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_THRESH_LOW, low_dist_mm));

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_THRESH_HIGH, high_dist_mm));

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_SYSTEM_INTERRUPT, (uint8_t)window));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_signal_threshold(vl53l4cd_t *device, uint16_t *signal_kcps)
{
    // Verifica i parametri
    if (!device || !signal_kcps)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_MIN_COUNT_RATE_RTN_LIMIT_MCPS, &temp));

    *signal_kcps = temp << 3;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_signal_threshold(vl53l4cd_t *device, uint16_t signal_kcps)
{
    // Verifica i parametri
    if (!device || signal_kcps > 16383)
        return VL53L4CD_ERR_INVALID_ARG;

    signal_kcps >>= 3;

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_MIN_COUNT_RATE_RTN_LIMIT_MCPS, signal_kcps));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_sigma_threshold(vl53l4cd_t *device, uint16_t *sigma_mm)
{
    // Verifica i parametri
    if (!device || !sigma_mm)
        return VL53L4CD_ERR_INVALID_ARG;

    uint16_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_16(device, REG_RANGE_CONFIG_SIGMA_THRESH, &temp));

    *sigma_mm = temp >> 2;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_sigma_threshold(vl53l4cd_t *device, uint16_t sigma_mm)
{
    // Verifica i parametri
    if (!device || sigma_mm > 16383)
        return VL53L4CD_ERR_INVALID_ARG;

    sigma_mm <<= 2;

    VL53L4CD_ERROR_CHECK(write_register_16(device, REG_RANGE_CONFIG_SIGMA_THRESH, sigma_mm));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_get_interrupt_polarity(vl53l4cd_t *device, uint8_t *polarity)
{
    // Verifica i parametri
    if (!device || !polarity)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_GPIO_HV_MUX_CTRL, &temp));

    // Ottiene il solo valore del bit 4 (0x10 = 0b00010000)
    temp &= 0x10;

    *polarity = !(temp >> 4);

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_interrupt_polarity(vl53l4cd_t *device, const uint8_t polarity)
{
    // Verifica i parametri
    if (!device || polarity > 1)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t temp = 0;
    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_GPIO_HV_MUX_CTRL, &temp));

    // Imposta a zero il bit 4 (0xEF = 0b11101111)
    temp &= 0xEF;

    // Il seguente codice esegue:
    //  - Ottiene il solo valore del bit 0
    //  - Inverte uno con zero e viceversa
    //  - Sposta a sinistra di quattro posizioni il valore
    //  - Assegna il valore alla variabile temp
    temp |= (!(polarity & 0x01)) << 4;

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_GPIO_HV_MUX_CTRL, temp));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_check_for_data_ready(vl53l4cd_t *device, uint8_t *value)
{
    // Verifica i parametri
    if (!device || !value)
        return VL53L4CD_ERR_INVALID_ARG;

    uint8_t temp = 0, int_pol = 0;

    VL53L4CD_ERROR_CHECK(vl53l4cd_get_interrupt_polarity(device, &int_pol));

    VL53L4CD_ERROR_CHECK(read_register_8(device, REG_GPIO_TIO_HV_STATUS, &temp));

    *value = ((temp & 0x01) == int_pol) ? 1 : 0;

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_clear_interrupt(vl53l4cd_t *device)
{
    // Verifica il parametro
    if (!device)
        return VL53L4CD_ERR_INVALID_ARG;

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_SYSTEM_INTERRUPT_CLEAR, 0x01));

    return VL53L4CD_ERR_OK;
}

vl53l4cd_err_t vl53l4cd_set_isr_handler(
    vl53l4cd_t *device,
    vl53l4cd_isr_handler_t handler,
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
    const int16_t target_dist_mm,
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
    VL53L4CD_ERROR_CHECK(
        device->platform->i2c_read(device->context, REG_RANGE_OFFSET_MM, 6, backup)
    );

    // Misura la distanza senza correzione
    sample_sum_t sum      = {0};
    vl53l4cd_err_t status = vl53l4cd_set_offset(device, 0);

    if (status == VL53L4CD_ERR_OK)
        status = measure_samples(device, nb_samples, &sum);

    if (status == VL53L4CD_ERR_OK)
    {
        // Distanza media, arrotondata al valore più vicino
        const int32_t distance_mm = (int32_t)((sum.distance_mm + nb_samples / 2) / nb_samples);
        const int32_t offset_mm   = target_dist_mm - distance_mm;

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
        device->platform->i2c_write(device->context, REG_RANGE_OFFSET_MM, 6, backup);

    return status;
}

vl53l4cd_err_t vl53l4cd_calibrate_xtalk(
    vl53l4cd_t *device,
    const int16_t target_dist_mm,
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
        device->platform->i2c_read(device->context, REG_XTALK_PLANE_OFFSET_KCPS, 6, backup)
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
        device->platform->i2c_write(device->context, REG_XTALK_PLANE_OFFSET_KCPS, 6, backup);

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

    // Dopo l'arresto il sensore conclude la misura in corso: ne attende la fine
    device->platform->delay_ms(MAX_TIMING_BUDGET_MS);

    // Con un inter-measurement nullo o con le soglie attive la calibrazione non terminerebbe
    vl53l4cd_err_t status =
        write_register_32(device, REG_INTERMEASUREMENT_MS, VHV_INTER_MEASUREMENT);

    if (status == VL53L4CD_ERR_OK)
        status = write_register_8(device, REG_SYSTEM_INTERRUPT, VL53L4CD_WINDOW_NONE);

    if (status == VL53L4CD_ERR_OK)
        status = write_register_8(device, REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND, 0x81);

    if (status == VL53L4CD_ERR_OK)
        status = write_register_8(device, 0x0B, 0x92);

    if (status == VL53L4CD_ERR_OK)
        status = run_vhv_calibration(device);

    // Ferma il sensore e ripristina la configurazione, anche in caso di errore
    VL53L4CD_ERROR_CHECK(vl53l4cd_stop_ranging(device));

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND, 0x09));

    VL53L4CD_ERROR_CHECK(write_register_8(device, 0x0B, 0x00));

    VL53L4CD_ERROR_CHECK(write_register_8(device, REG_SYSTEM_INTERRUPT, interrupt));

    VL53L4CD_ERROR_CHECK(write_register_32(device, REG_INTERMEASUREMENT_MS, inter_measurement));

    return status;
}
