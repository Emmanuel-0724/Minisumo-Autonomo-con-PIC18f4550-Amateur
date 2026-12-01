/* 
 * File:  HC-SR04.h
 * Author:  Emmanuel Lopez Gonzalez 
 * Comments:
 * Revision history: 
 */
#ifndef HC-SR04_H
#define HC-SR04_H

#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

/* ======================================================================== */
/*              CONFIGURACIÓN DE HARDWARE Y PARÁMETROS (EDITAR)             */
/* ======================================================================== */

/* ---- Pines del sensor 0: IZQUIERDO -------------------------------------- */
#define HCSR04_S0_TRIG_LAT    LATDbits.LATD0     /* Salida TRIG */
#define HCSR04_S0_TRIG_TRIS   TRISDbits.TRISD0
#define HCSR04_S0_ECHO_PORT   PORTDbits.RD4      /* Entrada ECHO */
#define HCSR04_S0_ECHO_TRIS   TRISDbits.TRISD4

/* ---- Pines del sensor 1: CENTRO ----------------------------------------- */
#define HCSR04_S1_TRIG_LAT    LATDbits.LATD1
#define HCSR04_S1_TRIG_TRIS   TRISDbits.TRISD1
#define HCSR04_S1_ECHO_PORT   PORTDbits.RD5
#define HCSR04_S1_ECHO_TRIS   TRISDbits.TRISD5

/* ---- Pines del sensor 2: DERECHO ---------------------------------------- */
#define HCSR04_S2_TRIG_LAT    LATDbits.LATD2
#define HCSR04_S2_TRIG_TRIS   TRISDbits.TRISD2
#define HCSR04_S2_ECHO_PORT   PORTDbits.RD6
#define HCSR04_S2_ECHO_TRIS   TRISDbits.TRISD6

/* ---- Reloj del sistema --------------------------------------------------
 * Frecuencia de oscilador Fosc en MHz (número entero).
 * Ejemplos: 48 (PLL), 20, 8, 4.                                            */
#define HCSR04_FOSC_MHZ       48UL

/* ---- Prescaler de Timer1 (bits T1CKPS<1:0>) -----------------------------
 * 0 -> 1:1 | 1 -> 1:2 | 2 -> 1:4 | 3 -> 1:8
 * Tick de Timer1 = 4 * Prescaler / Fosc.
 * Con 48 MHz y 1:8 -> tick = 0.667 us (desborda a los 43.7 ms).
 * Si cambias Fosc, elige el prescaler para que el timeout de Echo quepa en
 * 16 bits (hay un #error de verificación más abajo).                       */
#define HCSR04_T1CKPS         3
#define HCSR04_T1_PRESCALER   (1UL << HCSR04_T1CKPS)

/* ---- Parámetros de medición --------------------------------------------- */
#define HCSR04_MAX_DISTANCE_CM    80U    /* Alcance máximo útil (dohyo = 77 cm) */
#define HCSR04_TRIG_PULSE_US      12U    /* Ancho del pulso TRIG (mín. 10 us)   */
#define HCSR04_RISE_TIMEOUT_US    2000UL /* Espera máx. a que ECHO suba         */
#define HCSR04_SENSOR_GAP_MS      3U     /* Pausa entre sensores (anti-crosstalk) */
#define HCSR04_SAMPLE_GAP_MS      10U    /* Pausa entre muestras del mismo sensor */

/* Timeout de ECHO = tiempo de ida y vuelta al alcance máximo + margen 200 us */
#define HCSR04_ECHO_TIMEOUT_US    ((HCSR04_MAX_DISTANCE_CM * 58UL) + 200UL)

/* Conversión de microsegundos a ticks de Timer1 */
#define HCSR04_US_TO_TICKS(us) \
    (((us) * HCSR04_FOSC_MHZ) / (4UL * HCSR04_T1_PRESCALER))

#define HCSR04_ECHO_TIMEOUT_TICKS  HCSR04_US_TO_TICKS(HCSR04_ECHO_TIMEOUT_US)
#define HCSR04_RISE_TIMEOUT_TICKS  HCSR04_US_TO_TICKS(HCSR04_RISE_TIMEOUT_US)

/* Verificación en compilación: los timeouts deben caber en los 16 bits */
#if (HCSR04_ECHO_TIMEOUT_TICKS > 65535UL) || (HCSR04_RISE_TIMEOUT_TICKS > 65535UL)
#error "Timer1 desborda: aumenta HCSR04_T1CKPS o reduce HCSR04_MAX_DISTANCE_CM."
#endif

/* ======================================================================== */
/*                              TIPOS DE DATOS                              */
/* ======================================================================== */

/** @brief Identificador de cada sensor (posición en el robot). */
typedef enum {
    HCSR04_SENSOR_LEFT   = 0,   /**< Sensor lateral izquierdo */
    HCSR04_SENSOR_CENTER = 1,   /**< Sensor frontal (centro)  */
    HCSR04_SENSOR_RIGHT  = 2,   /**< Sensor lateral derecho   */
    HCSR04_NUM_SENSORS   = 3    /**< Cantidad de sensores (no usar como ID)  */
} hcsr04_sensor_t;

/** @brief Resultado de una medición. */
typedef enum {
    HCSR04_OK = 0,          /**< Medición válida dentro del alcance           */
    HCSR04_OUT_OF_RANGE,    /**< No hay objeto dentro del alcance máximo      */
    HCSR04_NO_ECHO,         /**< El sensor no respondió (desconectado/falla)  */
    HCSR04_BUSY,            /**< ECHO seguía en alto del ciclo anterior       */
    HCSR04_BAD_PARAM        /**< Parámetro inválido (sensor o puntero)        */
} hcsr04_status_t;

/** Valores especiales devueltos por las funciones GetDistance* */
#define HCSR04_DIST_OUT_OF_RANGE  0xFFFFU   /**< Nada dentro del alcance      */
#define HCSR04_DIST_ERROR         0xFFFEU   /**< Error / sensor sin respuesta */

/* ======================================================================== */
/*                           FUNCIONES: INICIALIZACIÓN                      */
/* ======================================================================== */

/**
 * @brief Configura los pines (TRIG salida, ECHO entrada) y Timer1.
 * @note  Llamar una vez al inicio, con el oscilador ya configurado y los
 *        pines digitales (PORTD no tiene entradas analógicas en el 18F4550).
 */
void HCSR04_Init(void);

/**
 * @brief Ajusta la velocidad del sonido según la temperatura ambiente.
 * @details v [m/s] = 331 + 0.6 * T[C]. Por defecto se asumen 20 C (343 m/s).
 * @param celsius Temperatura en grados Celsius (entero).
 */
void HCSR04_SetTemperature(int8_t celsius);

/* ======================================================================== */
/*                         FUNCIONES: MEDICIÓN INDIVIDUAL                   */
/* ======================================================================== */

/**
 * @brief Mide el ancho del pulso ECHO (tiempo de ida y vuelta) en us.
 * @param sensor   Sensor a medir.
 * @param echo_us  Puntero donde se guarda el tiempo en microsegundos
 *                 (solo es válido si el retorno es HCSR04_OK).
 * @return Estado de la medición.
 */
hcsr04_status_t HCSR04_MeasureEchoUs(hcsr04_sensor_t sensor, uint16_t *echo_us);

/**
 * @brief Mide la distancia en milímetros con estado detallado.
 * @param sensor       Sensor a medir.
 * @param distance_mm  Puntero donde se guarda la distancia (válida si OK).
 * @return Estado de la medición.
 */
hcsr04_status_t HCSR04_Measure(hcsr04_sensor_t sensor, uint16_t *distance_mm);

/**
 * @brief Distancia en mm (versión simple).
 * @return Distancia en mm, o HCSR04_DIST_OUT_OF_RANGE / HCSR04_DIST_ERROR.
 */
uint16_t HCSR04_GetDistanceMm(hcsr04_sensor_t sensor);

/**
 * @brief Distancia en cm (versión simple, redondeada).
 * @return Distancia en cm, o HCSR04_DIST_OUT_OF_RANGE / HCSR04_DIST_ERROR.
 */
uint16_t HCSR04_GetDistanceCm(hcsr04_sensor_t sensor);

/**
 * @brief Distancia en cm promediando varias muestras del mismo sensor.
 * @details Solo se promedian las lecturas válidas. Cada muestra adicional
 *          agrega HCSR04_SAMPLE_GAP_MS de pausa (bloqueante).
 * @param samples Número de muestras (1 a 255).
 * @return Promedio en cm, o HCSR04_DIST_OUT_OF_RANGE / HCSR04_DIST_ERROR si
 *         ninguna lectura fue válida.
 */
uint16_t HCSR04_GetDistanceAvgCm(hcsr04_sensor_t sensor, uint8_t samples);

/** @brief Devuelve la última distancia (cm) medida de ese sensor (sin medir). */
uint16_t HCSR04_GetLastCm(hcsr04_sensor_t sensor);

/* ======================================================================== */
/*                     FUNCIONES: NIVEL ROBOT (3 SENSORES)                  */
/* ======================================================================== */

/**
 * @brief Mide los 3 sensores en secuencia (izq, centro, der).
 * @param distances_cm Arreglo de HCSR04_NUM_SENSORS elementos; se indexa con
 *                     hcsr04_sensor_t. Cada valor queda en cm o en un valor
 *                     especial (HCSR04_DIST_OUT_OF_RANGE / HCSR04_DIST_ERROR).
 */
void HCSR04_ReadAll(uint16_t distances_cm[]);

/**
 * @brief Indica si hay un objeto a menos de 'threshold_cm' en ese sensor.
 * @details Realiza una medición nueva.
 */
bool HCSR04_IsObjectDetected(hcsr04_sensor_t sensor, uint16_t threshold_cm);

/**
 * @brief Encuentra el sensor con el objeto más cercano en un arreglo de
 *        distancias (obtenido con HCSR04_ReadAll).
 * @return El sensor más cercano, o HCSR04_NUM_SENSORS si ningún sensor
 *         tiene una lectura válida.
 */
hcsr04_sensor_t HCSR04_GetClosestSensor(const uint16_t distances_cm[]);

#endif /* HCSR04_H */
