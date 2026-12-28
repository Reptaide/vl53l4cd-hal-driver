/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Copyright (c) 2026 Reptaide.
 *
 * Redistributed under the terms of the BSD 3-Clause License.
 * See LICENSE in the root of this repository for the full license text.
 */

#ifndef VL53L4CD_PLATFORM_H
#define VL53L4CD_PLATFORM_H

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "vl53l4cd_core.h"

#ifdef __cplusplus
extern "C" {
#endif

    /**
     * @brief Definisce la descrizione hardware del dispositivo sull'ESP32.
     *
     * Va dichiarata globale, static o nel main: il driver la usa per tutta l'esecuzione.
     */
    typedef struct {
        i2c_master_dev_handle_t i2c_device; // Handle del dispositivo I2C
        int i2c_timeout_ms;                 // Tempo massimo di una transazione I2C in ms
        gpio_num_t xshut_pin;               // Pin di alimentazione, GPIO_NUM_NC se non configurato
        gpio_num_t int_pin;                 // Pin di interrupt, GPIO_NUM_NC se non configurato
    } vl53l4cd_hal_t;

    /**
     * @brief Inizializza l'interfaccia hardware del dispositivo.
     *
     * Richiede i2c_new_master_bus.
     *
     * @param[out] device               Dispositivo VL53L4CD.
     * @param[out] hal                  Descrizione hardware del dispositivo.
     * @param[in]  i2c_bus              Bus I2C a cui è collegato il dispositivo.
     * @param[in]  i2c_address          Indirizzo I2C del dispositivo [0x08, 0x77].
     * @param[in]  i2c_scl_speed        Velocità del bus I2C in Hz [1, 400000].
     * @param[in]  i2c_timeout_ms       Tempo massimo di una transazione I2C in ms (> 0).
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore nella configurazione del dispositivo I2C.
     */
    vl53l4cd_err_t vl53l4cd_init_hal(
        vl53l4cd_t *device,
        vl53l4cd_hal_t *hal,
        const i2c_master_bus_handle_t i2c_bus,
        const uint8_t i2c_address,
        const uint32_t i2c_scl_speed,
        const int i2c_timeout_ms
    );

    /**
     * @brief Configura il pin di alimentazione (XSHUT) del dispositivo.
     *
     * Spegne il dispositivo, che torna all'indirizzo I2C 0x29: accenderlo con vl53l4cd_power_on.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] xshut_pin             Pin di alimentazione.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore nella configurazione del pin.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo di attesa del bus I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_hal_setup_xshut(vl53l4cd_t *device, const gpio_num_t xshut_pin);

    /**
     * @brief Configura il pin di interrupt e registra la ISR.
     *
     * Richiede gpio_install_isr_service. L'interrupt deve essere attivo basso (default).
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] int_pin               Pin di interrupt.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore nella configurazione dell'ISR o del pin.
     */
    vl53l4cd_err_t vl53l4cd_hal_setup_int(vl53l4cd_t *device, const gpio_num_t int_pin);

#ifdef __cplusplus
}
#endif

#endif // VL53L4CD_PLATFORM_H
