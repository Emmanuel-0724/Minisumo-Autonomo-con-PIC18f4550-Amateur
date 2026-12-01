/*
 * File:   QRD1114.c
 * Author: Luis Angel Millan Vasquez
 *
 * Created on 25 de noviembre de 2026, 10:53 PM
 */


#include <stddef.h>
#include "QRD1114.h"

/* __delay_us() necesita _XTAL_FREQ (en Hz). */
#ifndef _XTAL_FREQ
#define _XTAL_FREQ (QRD_FOSC_MHZ * 1000000UL)
#endif

/* Tamaño del bloque guardado en EEPROM:
 * [magic] + (floor_lo, floor_hi, edge_lo, edge_hi) por sensor + [checksum] */
#define EE_SIZE   (2U + (4U * (uint8_t)QRD_NUM_SENSORS))

/* ======================================================================== */
/*                         VARIABLES PRIVADAS (static)                      */
/* ======================================================================== */

static uint8_t  g_samples = QRD_DEFAULT_SAMPLES;    /* Muestras por lectura   */

static uint16_t g_floor[QRD_NUM_SENSORS];           /* Reflectancia del piso  */
static uint16_t g_edge[QRD_NUM_SENSORS];            /* Reflectancia del borde */
static bool     g_hasFloor[QRD_NUM_SENSORS];        /* Piso ya calibrado      */
static bool     g_hasEdge[QRD_NUM_SENSORS];         /* Borde ya calibrado     */
static bool     g_calibrated[QRD_NUM_SENSORS];      /* Umbrales válidos       */

static uint16_t g_thLow[QRD_NUM_SENSORS];           /* Umbral inferior        */
static uint16_t g_thHigh[QRD_NUM_SENSORS];          /* Umbral superior        */
static bool     g_edgeHigher[QRD_NUM_SENSORS];      /* Borde refleja más      */
static bool     g_edgeActive[QRD_NUM_SENSORS];      /* Estado con histéresis  */

/* ======================================================================== */
/*                         FUNCIONES PRIVADAS (static)                      */
/* ======================================================================== */

/**
 * @brief Devuelve el canal ADC asociado a un sensor.
 */
static uint8_t getChannel(qrd_sensor_t sensor)
{
    return (sensor == QRD_SENSOR_LEFT) ? (uint8_t)QRD_S0_CHANNEL
                                       : (uint8_t)QRD_S1_CHANNEL;
}

/**
 * @brief Enciende (1) o apaga (0) el LED IR del sensor (si se controla por pin).
 */
static void ledWrite(qrd_sensor_t sensor, uint8_t level)
{
#if QRD_USE_LED_PIN
    if (sensor == QRD_SENSOR_LEFT) {
        QRD_S0_LED_LAT = level;
    } else {
        QRD_S1_LED_LAT = level;
    }
#else
    (void)sensor;       /* LED siempre encendido por hardware */
    (void)level;
#endif
}

/**
 * @brief Realiza UNA conversión ADC en el canal indicado (0 a 1023).
 * @details ADCON0: CHS<3:0> en bits 5:2, GO/DONE en bit 1, ADON en bit 0.
 *          La adquisición automática (ACQT) se encarga de cargar el capacitor
 *          de muestreo antes de convertir.
 */
static uint16_t adcReadChannel(uint8_t channel)
{
    ADCON0 = (uint8_t)((uint8_t)(channel << 2) | 0x01U);    /* Canal + ADON */
    __delay_us(QRD_ADC_SETTLE_US);                          /* Estabiliza el mux */

    ADCON0bits.GO_nDONE = 1;                                /* Inicia conversión */
    while (ADCON0bits.GO_nDONE) {
        /* Espera a que termine (aprox. 12 Tad) */
    }
    return (uint16_t)(((uint16_t)ADRESH << 8) | ADRESL);    /* Resultado justificado a la derecha */
}

/**
 * @brief Promedia 'g_samples' conversiones del sensor (lectura cruda).
 */
static uint16_t adcAverage(qrd_sensor_t sensor)
{
    uint32_t sum = 0;
    uint8_t  i;
    uint8_t  ch = getChannel(sensor);

    for (i = 0; i < g_samples; i++) {
        sum += adcReadChannel(ch);
    }
    return (uint16_t)(sum / g_samples);
}

/**
 * @brief Convierte lectura cruda a reflectancia (mayor = más reflexión).
 */
static uint16_t rawToReflectance(uint16_t raw)
{
#if QRD_ADC_INVERTED
    return (uint16_t)(QRD_ADC_MAX - raw);
#else
    return raw;
#endif
}

/**
 * @brief Promedio de QRD_CAL_SAMPLES lecturas de reflectancia (para calibrar).
 */
static uint16_t calMeasure(qrd_sensor_t sensor)
{
    uint32_t sum = 0;
    uint8_t  i;

    for (i = 0; i < QRD_CAL_SAMPLES; i++) {
        sum += QRD_ReadReflectance(sensor);
    }
    return (uint16_t)(sum / QRD_CAL_SAMPLES);
}

/**
 * @brief Calcula umbrales a partir del piso y el borde calibrados.
 * @details contraste = |borde - piso|
 *          mid  = (piso + borde) / 2
 *          hyst = contraste / QRD_HYST_DIV
 *          low  = mid - hyst ; high = mid + hyst
 *          La dirección (borde más reflectivo o menos) se deduce comparando
 *          ambas calibraciones, así funciona con cualquier combinación de
 *          colores.
 */
static qrd_status_t updateThresholds(qrd_sensor_t sensor)
{
    uint16_t fl = g_floor[sensor];
    uint16_t ed = g_edge[sensor];
    uint16_t contrast;
    uint16_t mid;
    uint16_t hyst;
    bool     higher;

    if (!(g_hasFloor[sensor] && g_hasEdge[sensor])) {
        return QRD_CAL_PENDING;             /* Falta una de las dos superficies */
    }

    higher   = (ed > fl);
    contrast = higher ? (uint16_t)(ed - fl) : (uint16_t)(fl - ed);

    if (contrast < QRD_MIN_CONTRAST) {
        g_calibrated[sensor] = false;       /* Señal insuficiente a esta altura */
        return QRD_CAL_LOW_CONTRAST;
    }

    mid  = (uint16_t)(((uint32_t)fl + ed) / 2U);
    hyst = (uint16_t)(contrast / QRD_HYST_DIV);

    g_thLow[sensor]      = (uint16_t)(mid - hyst);
    g_thHigh[sensor]     = (uint16_t)(mid + hyst);
    g_edgeHigher[sensor] = higher;
    g_edgeActive[sensor] = false;
    g_calibrated[sensor] = true;
    return QRD_OK;
}

/**
 * @brief Lee un byte de la EEPROM de datos del PIC18F4550.
 */
static uint8_t eepromReadByte(uint8_t addr)
{
    EEADR = addr;
    EECON1bits.EEPGD = 0;       /* Accede a EEPROM de datos (no a flash) */
    EECON1bits.CFGS  = 0;       /* No a registros de configuración       */
    EECON1bits.RD    = 1;       /* Inicia la lectura                     */
    return EEDATA;
}

/**
 * @brief Escribe un byte en la EEPROM (solo si el valor es distinto).
 * @details Secuencia obligatoria: 0x55 -> 0xAA -> WR, con interrupciones
 *          globales deshabilitadas durante esos 3 pasos.
 */
static void eepromWriteByte(uint8_t addr, uint8_t data)
{
    uint8_t gie;

    if (eepromReadByte(addr) == data) {
        return;                 /* Evita desgaste innecesario de la EEPROM */
    }

    EEADR  = addr;
    EEDATA = data;
    EECON1bits.EEPGD = 0;
    EECON1bits.CFGS  = 0;
    EECON1bits.WREN  = 1;       /* Habilita escritura */

    gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;         /* Sin interrupciones en la secuencia */
    EECON2 = 0x55;
    EECON2 = 0xAA;
    EECON1bits.WR = 1;          /* Inicia la escritura (~4 ms) */
    INTCONbits.GIE = gie;       /* Restaura el estado previo */

    while (EECON1bits.WR) {
        /* Espera a que termine la escritura */
    }
    PIR2bits.EEIF = 0;          /* Limpia la bandera de fin de escritura */
    EECON1bits.WREN = 0;        /* Protege contra escrituras accidentales */
}

/* ======================================================================== */
/*                              INICIALIZACIÓN                              */
/* ======================================================================== */

void QRD_Init(void)
{
    uint8_t i;

    CMCON = 0x07;                               /* Comparadores apagados (RA0..RA3 libres) */

    /* Pines de los fototransistores como entradas */
    QRD_S0_TRIS = 1;
    QRD_S1_TRIS = 1;

#if QRD_USE_LED_PIN
    QRD_S0_LED_TRIS = 0;  QRD_S0_LED_LAT = 0;   /* LEDs IR como salidas, apagados */
    QRD_S1_LED_TRIS = 0;  QRD_S1_LED_LAT = 0;
#endif

    /* ADC: AN0 y AN1 analógicos, referencias VDD/VSS (VCFG = 00) */
    ADCON1 = (uint8_t)(QRD_ADCON1_PCFG & 0x0FU);

    /* ADCON2: bit7 ADFM = 1 (justificado a la derecha), ACQT<5:3>, ADCS<2:0> */
    ADCON2 = (uint8_t)(0x80U
                       | (uint8_t)((uint8_t)QRD_ADCON2_ACQT << 3)
                       | (uint8_t)QRD_ADCON2_ADCS);

    ADCON0 = 0x01U;                             /* ADC encendido, canal 0 */

    /* Estado inicial y umbrales PROVISIONALES (borde blanco = más reflexión) */
    g_samples = QRD_DEFAULT_SAMPLES;
    for (i = 0; i < (uint8_t)QRD_NUM_SENSORS; i++) {
        g_floor[i]      = 0;
        g_edge[i]       = 0;
        g_hasFloor[i]   = false;
        g_hasEdge[i]    = false;
        g_calibrated[i] = false;
        g_thLow[i]      = 300;
        g_thHigh[i]     = 600;
        g_edgeHigher[i] = true;
        g_edgeActive[i] = false;
    }
}

void QRD_SetSamples(uint8_t samples)
{
    if (samples == 0) {
        samples = 1;
    }
    if (samples > QRD_MAX_SAMPLES) {
        samples = (uint8_t)QRD_MAX_SAMPLES;
    }
    g_samples = samples;
}

/* ======================================================================== */
/*                                LECTURA                                   */
/* ======================================================================== */

uint16_t QRD_ReadRaw(qrd_sensor_t sensor)
{
    uint16_t raw;

    if (sensor >= QRD_NUM_SENSORS) {
        return 0;
    }

    ledWrite(sensor, 1);
#if QRD_USE_LED_PIN
    __delay_us(QRD_LED_SETTLE_US);
#endif
    raw = adcAverage(sensor);
#if QRD_USE_LED_PIN
    ledWrite(sensor, 0);                        /* Apaga el LED para ahorrar corriente */
#endif
    return raw;
}

uint16_t QRD_ReadReflectance(qrd_sensor_t sensor)
{
#if QRD_USE_LED_PIN
    uint16_t ambient;
    uint16_t active;
#endif

    if (sensor >= QRD_NUM_SENSORS) {
        return 0;
    }

#if QRD_USE_LED_PIN
    /* 1) Lectura con LED APAGADO: solo luz ambiente */
    ledWrite(sensor, 0);
    __delay_us(QRD_LED_SETTLE_US);
    ambient = rawToReflectance(adcAverage(sensor));

    /* 2) Lectura con LED ENCENDIDO: ambiente + luz reflejada */
    ledWrite(sensor, 1);
    __delay_us(QRD_LED_SETTLE_US);
    active = rawToReflectance(adcAverage(sensor));
    ledWrite(sensor, 0);

    /* 3) La diferencia es solo la reflexión del LED (nunca negativa) */
    return (active > ambient) ? (uint16_t)(active - ambient) : 0U;
#else
    return rawToReflectance(adcAverage(sensor));
#endif
}

/* ======================================================================== */
/*                              CALIBRACIÓN                                 */
/* ======================================================================== */

qrd_status_t QRD_CalibrateFloor(qrd_sensor_t sensor)
{
    if (sensor >= QRD_NUM_SENSORS) {
        return QRD_BAD_PARAM;
    }
    g_floor[sensor]    = calMeasure(sensor);
    g_hasFloor[sensor] = true;
    return updateThresholds(sensor);
}

qrd_status_t QRD_CalibrateEdge(qrd_sensor_t sensor)
{
    if (sensor >= QRD_NUM_SENSORS) {
        return QRD_BAD_PARAM;
    }
    g_edge[sensor]    = calMeasure(sensor);
    g_hasEdge[sensor] = true;
    return updateThresholds(sensor);
}

qrd_status_t QRD_CalibrateFloorAll(void)
{
    qrd_status_t worst = QRD_OK;
    qrd_status_t st;
    uint8_t i;

    for (i = 0; i < (uint8_t)QRD_NUM_SENSORS; i++) {
        st = QRD_CalibrateFloor((qrd_sensor_t)i);
        if (st == QRD_CAL_LOW_CONTRAST) {
            worst = st;                         /* El error de contraste tiene prioridad */
        } else if ((st == QRD_CAL_PENDING) && (worst == QRD_OK)) {
            worst = st;
        }
    }
    return worst;
}

qrd_status_t QRD_CalibrateEdgeAll(void)
{
    qrd_status_t worst = QRD_OK;
    qrd_status_t st;
    uint8_t i;

    for (i = 0; i < (uint8_t)QRD_NUM_SENSORS; i++) {
        st = QRD_CalibrateEdge((qrd_sensor_t)i);
        if (st == QRD_CAL_LOW_CONTRAST) {
            worst = st;
        } else if ((st == QRD_CAL_PENDING) && (worst == QRD_OK)) {
            worst = st;
        }
    }
    return worst;
}

qrd_status_t QRD_SetThresholds(qrd_sensor_t sensor, uint16_t low, uint16_t high,
                               bool edgeIsHigher)
{
    if ((sensor >= QRD_NUM_SENSORS) || (low >= high) || (high > QRD_ADC_MAX)) {
        return QRD_BAD_PARAM;
    }
    g_thLow[sensor]      = low;
    g_thHigh[sensor]     = high;
    g_edgeHigher[sensor] = edgeIsHigher;
    g_edgeActive[sensor] = false;
    g_calibrated[sensor] = true;
    return QRD_OK;
}

qrd_status_t QRD_GetThresholds(qrd_sensor_t sensor, uint16_t *low, uint16_t *high)
{
    if ((sensor >= QRD_NUM_SENSORS) || (low == NULL) || (high == NULL)) {
        return QRD_BAD_PARAM;
    }
    *low  = g_thLow[sensor];
    *high = g_thHigh[sensor];
    return QRD_OK;
}

qrd_status_t QRD_GetCalibration(qrd_sensor_t sensor, uint16_t *floorValue,
                                uint16_t *edgeValue)
{
    if ((sensor >= QRD_NUM_SENSORS) || (floorValue == NULL) || (edgeValue == NULL)) {
        return QRD_BAD_PARAM;
    }
    if (!(g_hasFloor[sensor] && g_hasEdge[sensor])) {
        return QRD_CAL_PENDING;
    }
    *floorValue = g_floor[sensor];
    *edgeValue  = g_edge[sensor];
    return QRD_OK;
}

bool QRD_IsCalibrated(qrd_sensor_t sensor)
{
    if (sensor >= QRD_NUM_SENSORS) {
        return false;
    }
    return g_calibrated[sensor];
}

/* ======================================================================== */
/*                          DETECCIÓN DE BORDE                              */
/* ======================================================================== */

bool QRD_IsEdge(qrd_sensor_t sensor)
{
    uint16_t r;

    if (sensor >= QRD_NUM_SENSORS) {
        return false;
    }

    r = QRD_ReadReflectance(sensor);

    if (g_edgeHigher[sensor]) {
        /* Borde = MÁS reflexión (línea blanca sobre dohyo negro) */
        if (!g_edgeActive[sensor]) {
            if (r >= g_thHigh[sensor]) { g_edgeActive[sensor] = true; }     /* Entra al borde */
        } else {
            if (r <= g_thLow[sensor])  { g_edgeActive[sensor] = false; }    /* Sale del borde */
        }
    } else {
        /* Borde = MENOS reflexión (caso inverso) */
        if (!g_edgeActive[sensor]) {
            if (r <= g_thLow[sensor])  { g_edgeActive[sensor] = true; }
        } else {
            if (r >= g_thHigh[sensor]) { g_edgeActive[sensor] = false; }
        }
    }
    return g_edgeActive[sensor];
}

uint8_t QRD_GetEdgeMask(void)
{
    uint8_t mask = 0;

    if (QRD_IsEdge(QRD_SENSOR_LEFT))  { mask |= QRD_EDGE_LEFT_MASK; }
    if (QRD_IsEdge(QRD_SENSOR_RIGHT)) { mask |= QRD_EDGE_RIGHT_MASK; }
    return mask;
}

bool QRD_AnyEdge(void)
{
    return (QRD_GetEdgeMask() != 0U);
}

/* ======================================================================== */
/*                           EEPROM (PERSISTENCIA)                          */
/* ======================================================================== */

qrd_status_t QRD_SaveCalibration(void)
{
    uint8_t buf[EE_SIZE];
    uint8_t sum;
    uint8_t i;
    uint8_t k = 0;

    /* Solo se guarda si ambos sensores tienen piso, borde y umbrales válidos */
    for (i = 0; i < (uint8_t)QRD_NUM_SENSORS; i++) {
        if (!(g_hasFloor[i] && g_hasEdge[i] && g_calibrated[i])) {
            return QRD_CAL_PENDING;
        }
    }

    /* Arma el bloque: magic + (floor, edge) por sensor + checksum */
    buf[k++] = QRD_EEPROM_MAGIC;
    for (i = 0; i < (uint8_t)QRD_NUM_SENSORS; i++) {
        buf[k++] = (uint8_t)(g_floor[i] & 0xFFU);
        buf[k++] = (uint8_t)(g_floor[i] >> 8);
        buf[k++] = (uint8_t)(g_edge[i] & 0xFFU);
        buf[k++] = (uint8_t)(g_edge[i] >> 8);
    }

    /* Checksum: la suma de TODOS los bytes (incluido él) debe dar 0 */
    sum = 0;
    for (i = 0; i < (uint8_t)(EE_SIZE - 1U); i++) {
        sum = (uint8_t)(sum + buf[i]);
    }
    buf[EE_SIZE - 1U] = (uint8_t)(0U - sum);

    for (i = 0; i < (uint8_t)EE_SIZE; i++) {
        eepromWriteByte((uint8_t)(QRD_EEPROM_ADDR + i), buf[i]);
    }
    return QRD_OK;
}

qrd_status_t QRD_LoadCalibration(void)
{
    uint8_t buf[EE_SIZE];
    uint8_t sum = 0;
    uint8_t i;
    uint8_t k;
    qrd_status_t st;
    qrd_status_t result = QRD_OK;

    for (i = 0; i < (uint8_t)EE_SIZE; i++) {
        buf[i] = eepromReadByte((uint8_t)(QRD_EEPROM_ADDR + i));
        sum = (uint8_t)(sum + buf[i]);
    }

    /* Valida la marca y el checksum (la suma total debe ser 0) */
    if ((buf[0] != QRD_EEPROM_MAGIC) || (sum != 0U)) {
        return QRD_NO_SAVED_DATA;
    }

    k = 1;
    for (i = 0; i < (uint8_t)QRD_NUM_SENSORS; i++) {
        g_floor[i] = (uint16_t)((uint16_t)buf[k] | ((uint16_t)buf[k + 1U] << 8));
        g_edge[i]  = (uint16_t)((uint16_t)buf[k + 2U] | ((uint16_t)buf[k + 3U] << 8));
        k += 4U;

        g_hasFloor[i] = true;
        g_hasEdge[i]  = true;

        st = updateThresholds((qrd_sensor_t)i);     /* Recalcula umbrales */
        if (st != QRD_OK) {
            result = st;
        }
    }
    return result;
}
