/*
 * File:   HC-SR04.c
 * Author: Emmanuel Lopez Gonzalez 
 *
 * Created on 25 de noviembre de 2026, 10:49 PM
 */

#include <stddef.h>
#include "HC-SR04.h"

/* __delay_us() / __delay_ms() necesitan _XTAL_FREQ (en Hz).
 * Si ya lo defines en otro lugar del proyecto, este bloque no estorba. */
#ifndef _XTAL_FREQ
#define _XTAL_FREQ (HCSR04_FOSC_MHZ * 1000000UL)
#endif

/* ======================================================================== */
/*                         VARIABLES PRIVADAS (static)                      */
/* ======================================================================== */

/** Última distancia medida por sensor, en mm (o valor especial). */
static uint16_t g_lastMm[HCSR04_NUM_SENSORS];

/** Velocidad del sonido en m/s (343 m/s a 20 C por defecto). */
static uint16_t g_soundSpeed = 343U;

/* ======================================================================== */
/*                         FUNCIONES PRIVADAS (static)                      */
/* ======================================================================== */

/**
 * @brief Pone TRIG del sensor en el nivel indicado.
 */
static void trigWrite(hcsr04_sensor_t sensor, uint8_t level)
{
    switch (sensor) {
        case HCSR04_SENSOR_LEFT:   HCSR04_S0_TRIG_LAT = level; break;
        case HCSR04_SENSOR_CENTER: HCSR04_S1_TRIG_LAT = level; break;
        case HCSR04_SENSOR_RIGHT:  HCSR04_S2_TRIG_LAT = level; break;
        default: break;
    }
}

/**
 * @brief Lee el nivel actual del pin ECHO del sensor (0 o 1).
 */
static uint8_t echoRead(hcsr04_sensor_t sensor)
{
    switch (sensor) {
        case HCSR04_SENSOR_LEFT:   return (uint8_t)HCSR04_S0_ECHO_PORT;
        case HCSR04_SENSOR_CENTER: return (uint8_t)HCSR04_S1_ECHO_PORT;
        case HCSR04_SENSOR_RIGHT:  return (uint8_t)HCSR04_S2_ECHO_PORT;
        default:                   return 0;
    }
}

/**
 * @brief Pone Timer1 en cero.
 * @details Con RD16 = 1 hay que escribir primero TMR1H (buffer) y luego
 *          TMR1L, que transfiere ambos bytes al contador a la vez.
 */
static void timerClear(void)
{
    TMR1H = 0;
    TMR1L = 0;
}

/**
 * @brief Lee Timer1 de forma atómica (16 bits).
 * @details Con RD16 = 1 hay que leer primero TMR1L: esa lectura copia el
 *          byte alto al buffer TMR1H, evitando lecturas inconsistentes.
 */
static uint16_t timerRead(void)
{
    uint8_t lo = TMR1L;     /* Primero el byte bajo */
    uint8_t hi = TMR1H;     /* Luego el alto (ya latcheado) */
    return (uint16_t)(((uint16_t)hi << 8) | lo);
}

/**
 * @brief Convierte el tiempo de eco (us) a distancia (mm).
 * @details mm = t[us] * v[m/s] / 2000
 *          Deducción: d = t*v/2 -> (t*1e-6 s * v m/s / 2) * 1000 mm/m
 *                              = t * v / 2000.
 *          Ejemplo: t = 1166 us, v = 343 -> 1166*343/2000 = 199.97 mm.
 *          Se usa aritmética de 32 bits para evitar desbordamiento.
 */
static uint16_t usToMm(uint16_t us)
{
    return (uint16_t)(((uint32_t)us * g_soundSpeed) / 2000UL);
}

/**
 * @brief Convierte mm a cm con redondeo, respetando los valores especiales.
 */
static uint16_t mmToCm(uint16_t mm)
{
    if (mm >= HCSR04_DIST_ERROR) {
        return mm;                      /* 0xFFFE / 0xFFFF se conservan */
    }
    return (uint16_t)((mm + 5U) / 10U);
}

/* ======================================================================== */
/*                              INICIALIZACIÓN                              */
/* ======================================================================== */

void HCSR04_Init(void)
{
    uint8_t i;

    /* TRIG como salida (0) y en bajo; ECHO como entrada (1) */
    HCSR04_S0_TRIG_TRIS = 0;  HCSR04_S0_ECHO_TRIS = 1;
    HCSR04_S1_TRIG_TRIS = 0;  HCSR04_S1_ECHO_TRIS = 1;
    HCSR04_S2_TRIG_TRIS = 0;  HCSR04_S2_ECHO_TRIS = 1;

    HCSR04_S0_TRIG_LAT = 0;
    HCSR04_S1_TRIG_LAT = 0;
    HCSR04_S2_TRIG_LAT = 0;

    /* Timer1 (PIC18F4550):
     *   bit7 RD16   = 1 -> lectura/escritura de 16 bits
     *   bit6 T1RUN  = 0
     *   bit5:4 T1CKPS = prescaler (HCSR04_T1CKPS)
     *   bit3 T1OSCEN = 0 -> oscilador Timer1 apagado (RC0/RC1 quedan libres)
     *   bit2 T1SYNC  = 0
     *   bit1 TMR1CS  = 0 -> reloj interno (Fosc/4)
     *   bit0 TMR1ON  = 1 -> Timer1 encendido                               */
    T1CON = (uint8_t)(0x81U | ((uint8_t)HCSR04_T1CKPS << 4));
    timerClear();

    /* Sin mediciones previas */
    for (i = 0; i < (uint8_t)HCSR04_NUM_SENSORS; i++) {
        g_lastMm[i] = HCSR04_DIST_ERROR;
    }
}

void HCSR04_SetTemperature(int8_t celsius)
{
    /* v = 331 + 0.6*T  ->  331 + (6*T)/10 (aritmética entera con signo) */
    int16_t v = (int16_t)331 + (int16_t)(((int16_t)6 * celsius) / 10);
    g_soundSpeed = (uint16_t)v;
}

/* ======================================================================== */
/*                           MEDICIÓN INDIVIDUAL                            */
/* ======================================================================== */

hcsr04_status_t HCSR04_MeasureEchoUs(hcsr04_sensor_t sensor, uint16_t *echo_us)
{
    uint16_t ticks;
    uint32_t us;

    if ((sensor >= HCSR04_NUM_SENSORS) || (echo_us == NULL)) {
        return HCSR04_BAD_PARAM;
    }

    /* Si ECHO sigue en alto es porque el ciclo anterior no terminó (el módulo
     * mantiene ECHO hasta ~38 ms cuando no hay objeto). No se dispara. */
    if (echoRead(sensor)) {
        return HCSR04_BUSY;
    }

    /* 1) Pulso de disparo en TRIG (>= 10 us) */
    trigWrite(sensor, 1);
    __delay_us(HCSR04_TRIG_PULSE_US);
    trigWrite(sensor, 0);

    /* 2) Espera a que ECHO suba (el módulo tarda ~0.5 ms por las ráfagas) */
    timerClear();
    while (!echoRead(sensor)) {
        if (timerRead() >= HCSR04_RISE_TIMEOUT_TICKS) {
            return HCSR04_NO_ECHO;          /* Sensor sin respuesta */
        }
    }

    /* 3) Mide el tiempo que ECHO permanece en alto */
    timerClear();
    while (echoRead(sensor)) {
        if (timerRead() >= HCSR04_ECHO_TIMEOUT_TICKS) {
            return HCSR04_OUT_OF_RANGE;     /* Nada dentro del alcance */
        }
    }
    ticks = timerRead();

    /* 4) Ticks -> microsegundos: us = ticks * 4 * Prescaler / Fosc[MHz] */
    us = ((uint32_t)ticks * 4UL * HCSR04_T1_PRESCALER) / HCSR04_FOSC_MHZ;

    *echo_us = (uint16_t)us;
    return HCSR04_OK;
}

hcsr04_status_t HCSR04_Measure(hcsr04_sensor_t sensor, uint16_t *distance_mm)
{
    uint16_t us = 0;
    uint16_t mm;
    hcsr04_status_t st;

    if (distance_mm == NULL) {
        return HCSR04_BAD_PARAM;
    }

    st = HCSR04_MeasureEchoUs(sensor, &us);
    if (st != HCSR04_OK) {
        return st;
    }

    mm = usToMm(us);

    /* El eco puede llegar un poco después del alcance configurado
     * (por el margen del timeout): se descarta como fuera de rango. */
    if (mm > ((uint16_t)HCSR04_MAX_DISTANCE_CM * 10U)) {
        return HCSR04_OUT_OF_RANGE;
    }

    *distance_mm = mm;
    return HCSR04_OK;
}

uint16_t HCSR04_GetDistanceMm(hcsr04_sensor_t sensor)
{
    uint16_t mm = 0;
    uint16_t result;
    hcsr04_status_t st = HCSR04_Measure(sensor, &mm);

    switch (st) {
        case HCSR04_OK:
            result = mm;
            break;
        case HCSR04_OUT_OF_RANGE:
        case HCSR04_BUSY:                   /* BUSY = ciclo previo sin objeto */
            result = HCSR04_DIST_OUT_OF_RANGE;
            break;
        default:                            /* NO_ECHO o BAD_PARAM */
            result = HCSR04_DIST_ERROR;
            break;
    }

    if (sensor < HCSR04_NUM_SENSORS) {
        g_lastMm[sensor] = result;          /* Guarda la última lectura */
    }
    return result;
}

uint16_t HCSR04_GetDistanceCm(hcsr04_sensor_t sensor)
{
    return mmToCm(HCSR04_GetDistanceMm(sensor));
}

uint16_t HCSR04_GetDistanceAvgCm(hcsr04_sensor_t sensor, uint8_t samples)
{
    uint32_t sum = 0;
    uint8_t  valid = 0;
    uint8_t  outOfRange = 0;
    uint8_t  i;
    uint16_t mm;

    if (samples == 0) {
        samples = 1;
    }

    for (i = 0; i < samples; i++) {
        mm = HCSR04_GetDistanceMm(sensor);

        if (mm == HCSR04_DIST_OUT_OF_RANGE) {
            outOfRange++;
        } else if (mm != HCSR04_DIST_ERROR) {
            sum += mm;                      /* Solo se promedian lecturas válidas */
            valid++;
        }

        if (i < (uint8_t)(samples - 1)) {
            __delay_ms(HCSR04_SAMPLE_GAP_MS);   /* Pausa entre muestras */
        }
    }

    if (valid > 0) {
        return mmToCm((uint16_t)(sum / valid));
    }
    return (outOfRange > 0) ? HCSR04_DIST_OUT_OF_RANGE : HCSR04_DIST_ERROR;
}

uint16_t HCSR04_GetLastCm(hcsr04_sensor_t sensor)
{
    if (sensor >= HCSR04_NUM_SENSORS) {
        return HCSR04_DIST_ERROR;
    }
    return mmToCm(g_lastMm[sensor]);
}

/* ======================================================================== */
/*                       NIVEL ROBOT (3 SENSORES)                           */
/* ======================================================================== */

void HCSR04_ReadAll(uint16_t distances_cm[])
{
    uint8_t i;

    if (distances_cm == NULL) {
        return;
    }

    for (i = 0; i < (uint8_t)HCSR04_NUM_SENSORS; i++) {
        distances_cm[i] = HCSR04_GetDistanceCm((hcsr04_sensor_t)i);

        /* Pausa entre sensores para que el eco de uno no afecte al siguiente */
        if (i < (uint8_t)(HCSR04_NUM_SENSORS - 1)) {
            __delay_ms(HCSR04_SENSOR_GAP_MS);
        }
    }
}

bool HCSR04_IsObjectDetected(hcsr04_sensor_t sensor, uint16_t threshold_cm)
{
    uint16_t cm = HCSR04_GetDistanceCm(sensor);

    /* Los valores especiales (OUT_OF_RANGE / ERROR) nunca cuentan como objeto */
    if ((cm == HCSR04_DIST_OUT_OF_RANGE) || (cm == HCSR04_DIST_ERROR)) {
        return false;
    }
    return (cm <= threshold_cm);
}

hcsr04_sensor_t HCSR04_GetClosestSensor(const uint16_t distances_cm[])
{
    hcsr04_sensor_t closest = HCSR04_NUM_SENSORS;   /* NUM_SENSORS = ninguno */
    uint16_t minDist = HCSR04_DIST_ERROR;           /* Mayor que cualquier válido */
    uint8_t i;

    if (distances_cm == NULL) {
        return HCSR04_NUM_SENSORS;
    }

    for (i = 0; i < (uint8_t)HCSR04_NUM_SENSORS; i++) {
        /* Los valores especiales (>= 0xFFFE) no son menores que minDist */
        if (distances_cm[i] < minDist) {
            minDist = distances_cm[i];
            closest = (hcsr04_sensor_t)i;
        }
    }
    return closest;
}
