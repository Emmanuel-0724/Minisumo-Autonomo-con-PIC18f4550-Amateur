/* 
 * File:  QRD1114
 * Author: Luis Angel Millan Vasquez 
 * Comments:
 * Revision history: 
 */

#ifndef QRD1114_H
#define QRD1114_H

#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

/* ======================================================================== */
/*              CONFIGURACIÓN DE HARDWARE Y PARÁMETROS (EDITAR)             */
/* ======================================================================== */

/* ---- Canales ADC y pines de los fototransistores ------------------------ */
#define QRD_S0_CHANNEL        0                  /* AN0 (izquierdo) */
#define QRD_S0_TRIS           TRISAbits.TRISA0
#define QRD_S1_CHANNEL        1                  /* AN1 (derecho)   */
#define QRD_S1_TRIS           TRISAbits.TRISA1

/* ---- Configuración del ADC (PIC18F4550) ---------------------------------
 * PCFG<3:0> en ADCON1: 0b1101 -> solo AN0 y AN1 analógicos, resto digital.
 * ADCS<2:0> (reloj de conversión): 6 -> Fosc/64. A 48 MHz, Tad = 1.33 us
 *           (el mínimo permitido es 0.7 us). Otros valores: 0=Fosc/2,
 *           1=Fosc/8, 2=Fosc/32, 4=Fosc/4, 5=Fosc/16, 6=Fosc/64.
 * ACQT<2:0> (tiempo de adquisición): 7 -> 20 Tad = 26.7 us a 48 MHz,
 *           suficiente para una impedancia de fuente de hasta ~47 kohm.   */
#define QRD_ADCON1_PCFG       0x0D
#define QRD_ADCON2_ADCS       6
#define QRD_ADCON2_ACQT       7
#define QRD_FOSC_MHZ          48UL               /* Fosc en MHz (para delays) */
#define QRD_ADC_SETTLE_US     10U                /* Espera tras cambiar de canal */

/* ---- Polaridad de la lectura ---------------------------------------------
 * 1 -> circuito recomendado (R_C a +5V): más reflexión = voltaje MÁS BAJO.
 * 0 -> si el fototransistor está con resistencia a GND (voltaje sube).     */
#define QRD_ADC_INVERTED      1

/* ---- Control del LED IR por pin (cancelación de luz ambiente) ------------
 * 0 -> LED conectado directo a +5V con resistencia (siempre encendido).
 * 1 -> cada LED lo maneja un pin del PIC: la librería lee con LED apagado y
 *      encendido y resta ambas lecturas, eliminando el IR ambiental.
 *      Un pin del PIC18F4550 entrega máx. ~25 mA: usa un pin por sensor
 *      y R_LED de 150 a 220 ohm.                                           */
#define QRD_USE_LED_PIN       0
#define QRD_LED_SETTLE_US     100U               /* Espera tras conmutar el LED */

#define QRD_S0_LED_LAT        LATDbits.LATD3
#define QRD_S0_LED_TRIS       TRISDbits.TRISD3
#define QRD_S1_LED_LAT        LATDbits.LATD7
#define QRD_S1_LED_TRIS       TRISDbits.TRISD7

/* ---- Parámetros de lectura y calibración -------------------------------- */
#define QRD_ADC_MAX           1023U   /* ADC de 10 bits                       */
#define QRD_DEFAULT_SAMPLES   8U      /* Muestras promediadas por lectura     */
#define QRD_MAX_SAMPLES       64U     /* Límite de QRD_SetSamples()           */
#define QRD_CAL_SAMPLES       32U     /* Lecturas promediadas al calibrar     */
#define QRD_MIN_CONTRAST      40U     /* Contraste mínimo negro/blanco (de 1023) */
#define QRD_HYST_DIV          8U      /* Histéresis = contraste / 8           */

/* ---- Referencia informativa --------------------------------------------- */
#define QRD_NOMINAL_DISTANCE_MM   10U /* Altura de montaje prevista (solo doc) */

/* ---- Guardado de la calibración en la EEPROM interna -------------------- */
#define QRD_EEPROM_ADDR       0x00    /* Dirección inicial (usa 10 bytes)     */
#define QRD_EEPROM_MAGIC      0xA5    /* Marca de datos válidos               */

/* ======================================================================== */
/*                              TIPOS DE DATOS                              */
/* ======================================================================== */

/** @brief Identificador de cada sensor. */
typedef enum {
    QRD_SENSOR_LEFT  = 0,   /**< Sensor izquierdo (AN0) */
    QRD_SENSOR_RIGHT = 1,   /**< Sensor derecho   (AN1) */
    QRD_NUM_SENSORS  = 2    /**< Cantidad de sensores (no usar como ID) */
} qrd_sensor_t;

/** @brief Resultado de las funciones de calibración y EEPROM. */
typedef enum {
    QRD_OK = 0,             /**< Operación correcta                           */
    QRD_CAL_PENDING,        /**< Falta calibrar el piso o el borde            */
    QRD_CAL_LOW_CONTRAST,   /**< Contraste insuficiente: revisar hardware     */
    QRD_NO_SAVED_DATA,      /**< EEPROM sin datos válidos                     */
    QRD_BAD_PARAM           /**< Parámetro inválido                           */
} qrd_status_t;

/** Máscaras de bits devueltas por QRD_GetEdgeMask() */
#define QRD_EDGE_LEFT_MASK    0x01U
#define QRD_EDGE_RIGHT_MASK   0x02U

/* ======================================================================== */
/*                           FUNCIONES: INICIALIZACIÓN                      */
/* ======================================================================== */

/**
 * @brief Configura ADC, pines y valores por defecto.
 * @note  Llamar una vez al inicio, con el oscilador ya configurado.
 *        Los umbrales por defecto son solo provisionales: calibra o carga
 *        la calibración guardada antes de competir.
 */
void QRD_Init(void);

/**
 * @brief Define cuántas muestras del ADC se promedian por lectura (1 a 64).
 * @details Más muestras = menos ruido pero más tiempo (aprox. 53 us por muestra).
 */
void QRD_SetSamples(uint8_t samples);

/* ======================================================================== */
/*                           FUNCIONES: LECTURA                             */
/* ======================================================================== */

/**
 * @brief Lectura cruda del ADC (0 a 1023), promediada, con el LED encendido.
 * @return Valor del ADC, o 0 si el sensor es inválido. Útil para dimensionar
 *         R_C y depurar el circuito.
 */
uint16_t QRD_ReadRaw(qrd_sensor_t sensor);

/**
 * @brief Lectura de reflectancia (0 a 1023): mayor valor = más reflexión.
 * @details Aplica la polaridad (QRD_ADC_INVERTED) y, si QRD_USE_LED_PIN = 1,
 *          resta la luz ambiente (lectura con LED encendido - apagado).
 */
uint16_t QRD_ReadReflectance(qrd_sensor_t sensor);

/* ======================================================================== */
/*                           FUNCIONES: CALIBRACIÓN                         */
/* ======================================================================== */

/**
 * @brief Calibra la superficie del PISO (dohyo negro) para un sensor.
 * @details Colocar el sensor a la altura real de montaje (1 cm) sobre el
 *          dohyo. Si el borde ya fue calibrado, calcula los umbrales.
 * @return QRD_OK (umbrales calculados), QRD_CAL_PENDING (falta el borde) o
 *         QRD_CAL_LOW_CONTRAST.
 */
qrd_status_t QRD_CalibrateFloor(qrd_sensor_t sensor);

/**
 * @brief Calibra la superficie del BORDE (línea blanca) para un sensor.
 * @return QRD_OK, QRD_CAL_PENDING (falta el piso) o QRD_CAL_LOW_CONTRAST.
 */
qrd_status_t QRD_CalibrateEdge(qrd_sensor_t sensor);

/** @brief Calibra el piso en AMBOS sensores a la vez. */
qrd_status_t QRD_CalibrateFloorAll(void);

/** @brief Calibra el borde en AMBOS sensores a la vez. */
qrd_status_t QRD_CalibrateEdgeAll(void);

/**
 * @brief Fija los umbrales manualmente (sin calibrar).
 * @param low          Umbral inferior (reflectancia).
 * @param high         Umbral superior (debe ser mayor que low).
 * @param edgeIsHigher true si el borde refleja MÁS que el piso (borde blanco
 *                     sobre dohyo negro).
 * @return QRD_OK o QRD_BAD_PARAM.
 */
qrd_status_t QRD_SetThresholds(qrd_sensor_t sensor, uint16_t low, uint16_t high,
                               bool edgeIsHigher);

/** @brief Obtiene los umbrales actuales (low y high) de un sensor. */
qrd_status_t QRD_GetThresholds(qrd_sensor_t sensor, uint16_t *low, uint16_t *high);

/** @brief Obtiene las reflectancias calibradas del piso y del borde. */
qrd_status_t QRD_GetCalibration(qrd_sensor_t sensor, uint16_t *floorValue,
                                uint16_t *edgeValue);

/** @brief Indica si el sensor tiene umbrales válidos (calibrados o manuales). */
bool QRD_IsCalibrated(qrd_sensor_t sensor);

/* ======================================================================== */
/*                        FUNCIONES: DETECCIÓN DE BORDE                     */
/* ======================================================================== */

/**
 * @brief Indica si el sensor está sobre el borde (con histéresis).
 * @details Realiza una lectura nueva. Conserva el estado entre llamadas, así
 *          que debe llamarse periódicamente.
 */
bool QRD_IsEdge(qrd_sensor_t sensor);

/**
 * @brief Lee ambos sensores y devuelve una máscara de bits.
 * @return Combinación de QRD_EDGE_LEFT_MASK y QRD_EDGE_RIGHT_MASK
 *         (0 = ningún sensor sobre el borde).
 */
uint8_t QRD_GetEdgeMask(void);

/** @brief true si cualquiera de los 2 sensores detecta el borde. */
bool QRD_AnyEdge(void);

/* ======================================================================== */
/*                       FUNCIONES: EEPROM (PERSISTENCIA)                   */
/* ======================================================================== */

/**
 * @brief Guarda la calibración (piso y borde de ambos sensores) en la EEPROM.
 * @return QRD_OK, o QRD_CAL_PENDING si falta calibrar algo.
 */
qrd_status_t QRD_SaveCalibration(void);

/**
 * @brief Carga la calibración guardada y recalcula los umbrales.
 * @return QRD_OK, QRD_NO_SAVED_DATA (vacía o corrupta) o QRD_CAL_LOW_CONTRAST.
 */
qrd_status_t QRD_LoadCalibration(void);

#endif /* QRD1114_H */
