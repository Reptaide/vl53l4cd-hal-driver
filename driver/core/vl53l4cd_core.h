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

#ifndef VL53L4CD_CORE_H
#define VL53L4CD_CORE_H

#include <stddef.h>
#include <stdint.h>

#define VL53L4CD_I2C_DEFAULT_ADDRESS  0x29U   // Indirizzo I2C dopo ogni accensione
#define VL53L4CD_I2C_MIN_ADDRESS      0x08U   // Primo indirizzo I2C non riservato
#define VL53L4CD_I2C_MAX_ADDRESS      0x77U   // Ultimo indirizzo I2C non riservato
#define VL53L4CD_I2C_MAX_SCL_SPEED    400000U // Velocità massima del bus I2C in Hz
#define VL53L4CD_I2C_MAX_WRITE_LENGTH 32U     // Byte massimi scritti in una transazione I2C

#ifdef __cplusplus
extern "C" {
#endif

    typedef struct vl53l4cd_t vl53l4cd_t;

    /**
     * @brief Definisce i possibili errori restituiti dalle funzioni.
     */
    typedef enum {
        VL53L4CD_ERR_OK = 0,      // Successo
        VL53L4CD_ERR_INVALID_ARG, // Parametri non validi
        VL53L4CD_ERR_FAIL,        // Errore di comunicazione
        VL53L4CD_ERR_TIMEOUT,     // Tempo massimo scaduto
    } vl53l4cd_err_t;

    /**
     * @brief Definisce quando il dispositivo segnala un campione rispetto alle soglie di distanza.
     */
    typedef enum {
        VL53L4CD_WINDOW_BELOW   = 0x00, // Sotto la soglia inferiore
        VL53L4CD_WINDOW_ABOVE   = 0x01, // Sopra la soglia superiore
        VL53L4CD_WINDOW_OUTSIDE = 0x02, // Fuori dall'intervallo
        VL53L4CD_WINDOW_INSIDE  = 0x03, // Dentro l'intervallo
        VL53L4CD_WINDOW_NONE    = 0x20, // Ogni campione, soglie disattivate (default)
    } vl53l4cd_window_t;

    /**
     * @brief Definisce la validità di una misura.
     */
    typedef enum {
        VL53L4CD_RANGE_VALID           = 0,  // Misura valida
        VL53L4CD_RANGE_SIGMA_HIGH      = 1,  // Sigma sopra la soglia
        VL53L4CD_RANGE_SIGNAL_LOW      = 2,  // Segnale sotto la soglia
        VL53L4CD_RANGE_BELOW_MIN       = 3,  // Distanza sotto il minimo rilevabile
        VL53L4CD_RANGE_PHASE_INVALID   = 4,  // Fase fuori dai limiti
        VL53L4CD_RANGE_HARDWARE_FAIL   = 5,  // Errore hardware
        VL53L4CD_RANGE_NOT_CHECKED     = 6,  // Fase valida, ambiguità della distanza non verificata
        VL53L4CD_RANGE_WRAPPED         = 7,  // Target oltre la distanza massima, fase ambigua
        VL53L4CD_RANGE_PROCESSING_FAIL = 8,  // Errore di elaborazione
        VL53L4CD_RANGE_XTALK_FAIL      = 9,  // Errore del segnale di xtalk
        VL53L4CD_RANGE_INTERRUPT_FAIL  = 10, // Errore di interrupt
        VL53L4CD_RANGE_MERGED          = 11, // Più target sovrapposti
        VL53L4CD_RANGE_SIGNAL_TOO_LOW  = 12, // Segnale troppo debole
        VL53L4CD_RANGE_OTHER           = 255, // Altri errori
    } vl53l4cd_range_status_t;

    /**
     * @brief Definisce il livello del pin di interrupt quando un campione è pronto.
     */
    typedef enum {
        VL53L4CD_INT_ACTIVE_LOW  = 0, // Livello basso (default)
        VL53L4CD_INT_ACTIVE_HIGH = 1, // Livello alto
    } vl53l4cd_int_polarity_t;

    /**
     * @brief Definisce le firme delle funzioni che ogni platform deve implementare.
     */
    typedef vl53l4cd_err_t (*vl53l4cd_read_register_t)(
        void *context,
        const uint16_t reg,
        const size_t length,
        uint8_t *data
    );

    typedef vl53l4cd_err_t (*vl53l4cd_write_register_t)(
        void *context,
        const uint16_t reg,
        const size_t length,
        const uint8_t *data
    );

    typedef vl53l4cd_err_t (*vl53l4cd_update_address_t)(void *context, const uint8_t address);

    typedef vl53l4cd_err_t (*vl53l4cd_xshut_set_level_t)(void *context, const uint8_t level);

    typedef void (*vl53l4cd_delay_ms_t)(const uint32_t ms);

    /**
     * @brief Definisce la firma della funzione chiamata all'arrivo di un interrupt.
     */
    typedef void (*vl53l4cd_isr_handler_t)(vl53l4cd_t *device, void *context);

    /**
     * @brief Definisce le funzioni della platform usate dal core per comunicare con l'hardware.
     */
    typedef struct {
        vl53l4cd_read_register_t i2c_read;
        vl53l4cd_write_register_t i2c_write;
        vl53l4cd_update_address_t update_address;
        vl53l4cd_xshut_set_level_t xshut_set_level;
        vl53l4cd_delay_ms_t delay_ms;
    } vl53l4cd_platform_t;

    /**
     * @brief Definisce la struttura del dispositivo. Il core non conosce l'hardware: ogni platform
     * lo definisce nella propria struttura, a cui punta context.
     */
    struct vl53l4cd_t {
        void *context;                       // Puntatore ai dati della platform
        const vl53l4cd_platform_t *platform; // Puntatore alla struttura platform
        vl53l4cd_isr_handler_t isr_handler;  // Funzione chiamata all'arrivo di un interrupt
        void *isr_context;                   // Contesto passato a isr_handler
    };

    /**
     * @brief Definisce i dati di una misura.
     */
    typedef struct {
        vl53l4cd_range_status_t range_status; // Validità della misura
        uint8_t number_of_spad;               // Numero di SPAD attivi
        uint16_t distance_mm;                 // Distanza in mm
        uint16_t sigma_mm;                    // Deviazione standard stimata in mm
        uint32_t signal_rate_kcps;            // Segnale del target in kcps
        uint32_t signal_per_spad_kcps;        // Segnale del target in kcps/SPAD
        uint32_t ambient_rate_kcps;           // Luce ambientale in kcps
        uint32_t ambient_per_spad_kcps;       // Luce ambientale in kcps/SPAD
    } vl53l4cd_result_t;

    /**
     * @brief Inizializza il core del dispositivo VL53L4CD.
     *
     * Carica la configurazione di default: misure continue di 50 ms, interrupt attivo basso e
     * soglie di distanza disattivate. Va chiamata dopo ogni accensione, prima di iniziare a
     * misurare.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C o dispositivo sconosciuto.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_init_core(vl53l4cd_t *device);

    /**
     * @brief Accende il dispositivo tramite il pin XSHUT.
     *
     * Dopo ogni accensione il dispositivo ha l'indirizzo I2C 0x29 e va inizializzato con
     * vl53l4cd_init_core.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi o pin non configurato.
     * @retval VL53L4CD_ERR_FAIL        Errore di impostazione del pin di alimentazione.
     */
    vl53l4cd_err_t vl53l4cd_power_on(const vl53l4cd_t *device);

    /**
     * @brief Spegne il dispositivo tramite il pin XSHUT.
     *
     * La configurazione si perde e l'indirizzo I2C torna a 0x29, anche nel driver.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi o pin non configurato.
     * @retval VL53L4CD_ERR_FAIL        Errore di impostazione del pin o dell'indirizzo I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo di attesa del bus I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_power_off(const vl53l4cd_t *device);

    /**
     * @brief Spegne e riaccende il dispositivo tramite il pin XSHUT.
     *
     * La configurazione si perde e l'indirizzo I2C torna a 0x29, anche nel driver. Il dispositivo
     * va inizializzato con vl53l4cd_init_core.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi o pin non configurato.
     * @retval VL53L4CD_ERR_FAIL        Errore di impostazione del pin o dell'indirizzo I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo di attesa del bus I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_power_reset(const vl53l4cd_t *device);

    /**
     * @brief Ottiene lo stato di avvio del dispositivo.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] state                Stato di avvio (3: avviato).
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_get_boot_state(const vl53l4cd_t *device, uint8_t *state);

    /**
     * @brief Imposta un nuovo indirizzo I2C, per usare più dispositivi sullo stesso bus.
     *
     * Il dispositivo lo perde allo spegnimento. Durante il cambio, gli altri dispositivi con
     * l'indirizzo 0x29 devono essere spenti.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] address               Nuovo indirizzo I2C [0x08, 0x77].
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_set_i2c_address(const vl53l4cd_t *device, const uint8_t address);

    /**
     * @brief Ottiene l'ID del dispositivo.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] value                ID del dispositivo (0xEBAA).
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_get_device_id(const vl53l4cd_t *device, uint16_t *value);

    /**
     * @brief Avvia le misure.
     *
     * Attende il primo campione e lo scarta. Con le soglie di distanza attive non attende.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_start_ranging(vl53l4cd_t *device);

    /**
     * @brief Ferma le misure. Il dispositivo conclude comunque quella in corso.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_stop_ranging(const vl53l4cd_t *device);

    /**
     * @brief Ottiene la durata di una misura (timing-budget) e l'intervallo tra l'inizio di due
     * misure (inter-measurement).
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] timing_budget_ms     Durata di una misura in ms.
     * @param[out] inter_measurement_ms Intervallo tra due misure in ms (0: misure continue).
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_get_range_timing(
        const vl53l4cd_t *device,
        uint32_t *timing_budget_ms,
        uint32_t *inter_measurement_ms
    );

    /**
     * @brief Imposta la durata di una misura (timing-budget) e l'intervallo tra l'inizio di due
     * misure (inter-measurement).
     *
     * Con un intervallo diverso da zero il dispositivo riduce i consumi tra una misura e l'altra.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] timing_budget_ms      Durata di una misura in ms [10, 200], 50: default.
     * @param[in] inter_measurement_ms  Intervallo in ms (timing_budget_ms, 5000], 0: default.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_set_range_timing(
        const vl53l4cd_t *device,
        const uint32_t timing_budget_ms,
        const uint32_t inter_measurement_ms
    );

    /**
     * @brief Ottiene i dati dell'ultima misura.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] result               Dati della misura.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_get_result(const vl53l4cd_t *device, vl53l4cd_result_t *result);

    /**
     * @brief Ottiene l'offset, cioè la correzione sommata alla distanza misurata.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] offset_mm            Offset in mm [-1024, 1023].
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_get_offset(const vl53l4cd_t *device, int16_t *offset_mm);

    /**
     * @brief Imposta l'offset, cioè la correzione sommata alla distanza misurata.
     *
     * Allo spegnimento il dispositivo torna all'offset di fabbrica.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] offset_mm             Offset in mm [-1024, 1023].
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_set_offset(const vl53l4cd_t *device, const int16_t offset_mm);

    /**
     * @brief Ottiene l'xtalk, cioè la correzione del segnale riflesso da un vetro posto sul
     * dispositivo.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] xtalk_cps            Xtalk in cps/SPAD (0: nessuna correzione).
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_get_xtalk(const vl53l4cd_t *device, uint32_t *xtalk_cps);

    /**
     * @brief Imposta l'xtalk, cioè la correzione del segnale riflesso da un vetro posto sul
     * dispositivo.
     *
     * Il dispositivo lo perde allo spegnimento.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] xtalk_cps             Xtalk in cps/SPAD [0, 127998], 0: default.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_set_xtalk(const vl53l4cd_t *device, const uint32_t xtalk_cps);

    /**
     * @brief Ottiene le soglie di distanza e la condizione con cui il dispositivo segnala un
     * campione.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] low_dist_mm          Soglia inferiore in mm.
     * @param[out] high_dist_mm         Soglia superiore in mm.
     * @param[out] window               Condizione di segnalazione.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_get_detection_thresholds(
        const vl53l4cd_t *device,
        uint16_t *low_dist_mm,
        uint16_t *high_dist_mm,
        vl53l4cd_window_t *window
    );

    /**
     * @brief Imposta le soglie di distanza e la condizione con cui il dispositivo segnala un
     * campione.
     *
     * Vale sia per il pin di interrupt sia per vl53l4cd_check_for_data_ready. Con le soglie attive
     * si consiglia un inter-measurement diverso da zero.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] low_dist_mm           Soglia inferiore in mm (<= high_dist_mm).
     * @param[in] high_dist_mm          Soglia superiore in mm.
     * @param[in] window                Condizione di segnalazione.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_set_detection_thresholds(
        const vl53l4cd_t *device,
        const uint16_t low_dist_mm,
        const uint16_t high_dist_mm,
        const vl53l4cd_window_t window
    );

    /**
     * @brief Ottiene la soglia minima del segnale.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] signal_kcps          Soglia del segnale in kcps.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_get_signal_threshold(const vl53l4cd_t *device, uint16_t *signal_kcps);

    /**
     * @brief Imposta la soglia minima del segnale, con passi di 8 kcps.
     *
     * Sotto la soglia la misura ha lo stato VL53L4CD_RANGE_SIGNAL_LOW.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] signal_kcps           Soglia del segnale in kcps [0, 16383], 1024: default.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_set_signal_threshold(
        const vl53l4cd_t *device,
        const uint16_t signal_kcps
    );

    /**
     * @brief Ottiene la soglia massima di sigma, la deviazione standard stimata della misura.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] sigma_mm             Soglia di sigma in mm.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_get_sigma_threshold(const vl53l4cd_t *device, uint16_t *sigma_mm);

    /**
     * @brief Imposta la soglia massima di sigma, la deviazione standard stimata della misura.
     *
     * Sopra la soglia la misura ha lo stato VL53L4CD_RANGE_SIGMA_HIGH.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] sigma_mm              Soglia di sigma in mm [0, 16383], 40: default.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_set_sigma_threshold(const vl53l4cd_t *device, const uint16_t sigma_mm);

    /**
     * @brief Ottiene la polarità del pin di interrupt.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] polarity             Polarità del pin.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_get_interrupt_polarity(
        const vl53l4cd_t *device,
        vl53l4cd_int_polarity_t *polarity
    );

    /**
     * @brief Imposta la polarità del pin di interrupt.
     *
     * VL53L4CD_INT_ACTIVE_HIGH richiede un inter-measurement diverso da zero: con le misure
     * continue il dispositivo si ferma dopo il primo campione.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] polarity              Polarità del pin.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_set_interrupt_polarity(
        const vl53l4cd_t *device,
        const vl53l4cd_int_polarity_t polarity
    );

    /**
     * @brief Verifica se un campione è pronto.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[out] value                Stato del campione (0: non pronto, 1: pronto).
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_check_for_data_ready(const vl53l4cd_t *device, uint8_t *value);

    /**
     * @brief Cancella l'interrupt in attesa. Va chiamata dopo aver letto ogni campione.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo massimo della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_clear_interrupt(const vl53l4cd_t *device);

    /**
     * @brief Imposta la funzione chiamata all'arrivo di un interrupt.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @param[in] handler               Funzione chiamata dalla ISR.
     * @param[in] context               Contesto passato a handler, NULL se inutilizzato.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     */
    vl53l4cd_err_t vl53l4cd_set_isr_handler(
        vl53l4cd_t *device,
        const vl53l4cd_isr_handler_t handler,
        void *context
    );

    /**
     * @brief Misura l'offset con un target a distanza nota e lo imposta nel dispositivo.
     *
     * Va eseguita con il dispositivo fermo e prima della calibrazione dell'xtalk. Si consiglia un
     * target grigio (riflettanza del 17%) a 100 mm, al buio. In caso di errore resta impostato
     * l'offset precedente. Il valore ottenuto va reimpostato dopo ogni accensione.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[in]  target_dist_mm       Distanza reale del target in mm [50, 1000].
     * @param[in]  nb_samples           Numero di campioni validi [5, 255], 20: consigliato.
     * @param[out] measured_offset_mm   Offset ottenuto in mm.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C o misure non valide.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_calibrate_offset(
        vl53l4cd_t *device,
        const uint16_t target_dist_mm,
        const uint8_t nb_samples,
        int16_t *measured_offset_mm
    );

    /**
     * @brief Misura l'xtalk con un target a distanza nota e lo imposta nel dispositivo.
     *
     * Va eseguita con il dispositivo fermo e dopo la calibrazione dell'offset. Si consiglia un
     * target grigio (riflettanza del 17%), alla distanza massima misurata ancora correttamente. In
     * caso di errore resta impostato l'xtalk precedente. Il valore ottenuto va reimpostato dopo
     * ogni accensione.
     *
     * @param[in]  device               Dispositivo VL53L4CD.
     * @param[in]  target_dist_mm       Distanza reale del target in mm [50, 5000].
     * @param[in]  nb_samples           Numero di campioni validi [5, 255], 20: consigliato.
     * @param[out] measured_xtalk_cps   Xtalk ottenuto in cps/SPAD (0: nessuna correzione).
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C o misure non valide.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_calibrate_xtalk(
        vl53l4cd_t *device,
        const uint16_t target_dist_mm,
        const uint8_t nb_samples,
        uint32_t *measured_xtalk_cps
    );

    /**
     * @brief Adatta il dispositivo alla temperatura attuale.
     *
     * Va eseguita con il dispositivo fermo, quando la temperatura è cambiata di oltre 8 °C.
     *
     * @param[in] device                Dispositivo VL53L4CD.
     * @retval VL53L4CD_ERR_OK          Successo.
     * @retval VL53L4CD_ERR_INVALID_ARG Parametri non validi.
     * @retval VL53L4CD_ERR_FAIL        Errore di comunicazione I2C.
     * @retval VL53L4CD_ERR_TIMEOUT     Tempo di attesa o della transazione I2C scaduto.
     */
    vl53l4cd_err_t vl53l4cd_start_temperature_update(vl53l4cd_t *device);

#ifdef __cplusplus
}
#endif

#endif // VL53L4CD_CORE_H
