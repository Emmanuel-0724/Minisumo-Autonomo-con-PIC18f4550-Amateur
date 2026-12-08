/*
 * File:   QRD1114.c
 * Author: Luis Angel Millan Vasquez
 *
 * Created on 25 de noviembre de 2026, 10:53 PM
 *
 * Driver del sensor reflectivo QRD1114 para PIC18F4550 (detecci�n de borde
 * de dohyo/pista con hist�resis, calibraci�n y persistencia en EEPROM).
 *
 * Ejemplo de uso:
 *     QRD_Init();
 *     if (QRD_LoadCalibration() != QRD_OK) {      // Sin datos v�lidos:
 *         QRD_CalibrateFloorAll();                //  1) sensores sobre el piso
 *         QRD_CalibrateEdgeAll();                 //  2) sensores sobre el borde
 *         QRD_SaveCalibration();                  //  3) guarda en EEPROM
 *     }
 *     while (1) {
 *         uint8_t mask = QRD_GetEdgeMask();       // QRD_EDGE_LEFT/RIGHT_MASK
 *         ...
 *     }
 */


#include <stddef.h>
#include "QRD1114.h"

/* __delay_us() necesita _XTAL_FREQ (en Hz). */
#ifndef _XTAL_FREQ
#define _XTAL_FREQ (QRD_FOSC_MHZ * 1000000UL)
#endif

/* Umbrales PROVISIONALES (antes de calibrar). Se pueden redefinir desde el
 * header o desde las opciones del compilador. Asumen ADC de 10 bits. */
#ifndef QRD_PROV_TH_LOW
#define QRD_PROV_TH_LOW   300U
#endif
#ifndef QRD_PROV_TH_HIGH
#define QRD_PROV_TH_HIGH  600U
#endif

/* M�ximo de iteraciones esperando el fin de una conversi�n ADC. Evita que
 * el programa se cuelgue si el ADC no responde (mal configurado o sin reloj). */
#ifndef QRD_ADC_TIMEOUT
#define QRD_ADC_TIMEOUT   2000U
#endif

/* 1 = QRD_IsEdge() devuelve false mientras el sensor no est� calibrado (m�s
 * seguro). 0 = usa los umbrales provisionales (comportamiento original). */
#ifndef QRD_REQUIRE_CALIBRATION
#define QRD_REQUIRE_CALIBRATION  0
#endif

/* Tama�o del bloque guardado en EEPROM:
 * [magic] + (floor_lo, floor_hi, edge_lo, edge_hi) por sensor + [checksum] */
#define EE_SIZE   (2U + (4U * (uint8_t)QRD_NUM_SENSORS))

/* Valida el �ndice de sensor recibido por las funciones p�blicas. */
#define SENSOR_VALID(s)   ((s) < QRD_NUM_SENSORS)

/* ------------------------------------------------------------------------ */
/* Comprobaciones en tiempo de compilaci�n (falla con "tama�o de arreglo    */
/* negativo" si no se cumplen).                                             */
/* ------------------------------------------------------------------------ */
/* El bloque de calibraci�n debe caber en los 256 bytes de EEPROM del PIC18F4550. */
typedef char qrd_assert_ee_range[(((unsigned)QRD_EEPROM_ADDR + EE_SIZE) <= 256U) ? 1 : -1];
/* getChannel() y ledWrite() solo contemplan 2 sensores (izquierdo/derecho). */
typedef char qrd_assert_two_sensors[(QRD_NUM_SENSORS == 2) ? 1 : -1];
/* Con QRD_HYST_DIV < 2 la hist�resis supera la mitad del contraste y los
 * umbrales (mid -/+ hyst) se salen del rango entre piso y borde. */
typedef char qrd_assert_hyst_div[(QRD_HYST_DIV >= 2) ? 1 : -1];

/* ======================================================================== */
/*                         VARIABLES PRIVADAS (static)                      */
/* ======================================================================== */

static uint8_t  g_samples = QRD_DEFAULT_SAMPLES;    /* Muestras por lectura   */

static uint16_t g_floor[QRD_NUM_SENSORS];           /* Reflectancia del piso  */
static uint16_t g_edge[QRD_NUM_SENSORS];            /* Reflectancia del borde */
static bool     g_hasFloor[QRD_NUM_SENSORS];        /* Piso ya calibrado      */
static bool     g_hasEdge[QRD_NUM_SENSORS];         /* Borde ya calibrado     */
static bool     g_calibrated[QRD_NUM_SENSORS];      /* Umbrales v�lidos       */

static uint16_t g_thLow[QRD_NUM_SENSORS];           /* Umbral inferior        */
static uint16_t g_thHigh[QRD_NUM_SENSORS];          /* Umbral superior        */
static bool     g_edgeHigher[QRD_NUM_SENSORS];      /* Borde refleja m�s      */
static bool     g_edgeActive[QRD_NUM_SENSORS];      /* Estado con hist�resis  */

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
 * @brief Espera a que el LED IR / fototransistor se estabilicen tras un
 *        cambio de estado del LED. No hace nada si el LED no se controla.
 */
static void ledSettle(void)
{
#if QRD_USE_LED_PIN
    __delay_us(QRD_LED_SETTLE_US);
#endif
}

/**
 * @brief Selecciona el canal ADC y espera a que el multiplexor se estabilice.
 * @details ADCON0: CHS<3:0> en bits 5:2, GO/DONE en bit 1, ADON en bit 0.
 */
static void adcSelect(uint8_t channel)
{
    ADCON0 = (uint8_t)((uint8_t)(channel << 2) | 0x01U);    /* Canal + ADON */
    __delay_us(QRD_ADC_SETTLE_US);                          /* Estabiliza el mux */
}

/**
 * @brief Realiza UNA conversi�n ADC en el canal ya seleccionado (0 a 1023).
 * @details La adquisici�n autom�tica (ACQT) se encarga de cargar el capacitor
 *          de muestreo antes de convertir. Si la conversi�n no termina dentro
 *          de QRD_ADC_TIMEOUT iteraciones se aborta y se devuelve el �ltimo
 *          resultado disponible.
 */
static uint16_t adcConvert(void)
{
    uint16_t guard = QRD_ADC_TIMEOUT;

    ADCON0bits.GO_nDONE = 1;                                /* Inicia conversi�n */
    while (ADCON0bits.GO_nDONE) {                           /* Aprox. 12 Tad */
        if (--guard == 0U) {
            ADCON0bits.GO_nDONE = 0;                        /* Aborta */
            break;
        }
    }
    return (uint16_t)(((uint16_t)ADRESH << 8) | ADRESL);    /* Resultado justificado a la derecha */
}

/**
 * @brief Promedia 'g_samples' conversiones del sensor (lectura cruda).
 * @details El canal se selecciona una sola vez (no por muestra), lo que
 *          acelera cada lectura. Redondea al entero m�s cercano.
 */
static uint16_t adcAverage(qrd_sensor_t sensor)
{
    uint32_t sum = 0;
    uint8_t  i;

    adcSelect(getChannel(sensor));
    for (i = 0; i < g_samples; i++) {
        sum += adcConvert();
    }
    return (uint16_t)((sum + (uint32_t)(g_samples >> 1)) / g_samples);
}

/**
 * @brief Convierte lectura cruda a reflectancia (mayor = m�s reflexi�n).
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
    return (uint16_t)((sum + (uint32_t)(QRD_CAL_SAMPLES / 2U)) / QRD_CAL_SAMPLES);
}

/**
 * @brief Calcula umbrales a partir del piso y el borde calibrados.
 * @details contraste = |borde - piso|
 *          mid  = (piso + borde) / 2
 *          hyst = contraste / QRD_HYST_DIV
 *          low  = mid - hyst ; high = mid + hyst
 *          La direcci�n (borde m�s reflectivo o menos) se deduce comparando
 *          ambas calibraciones, as� funciona con cualquier combinaci�n de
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
        g_calibrated[sensor] = false;       /* Se�al insuficiente a esta altura */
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
 * @brief Mide y guarda la reflectancia de una superficie (piso o borde).
 * @param isEdge false = piso, true = borde.
 */
static qrd_status_t calibrateSurface(qrd_sensor_t sensor, bool isEdge)
{
    uint16_t value;

    if (!SENSOR_VALID(sensor)) {
        return QRD_BAD_PARAM;
    }

    value = calMeasure(sensor);
    if (isEdge) {
        g_edge[sensor]    = value;
        g_hasEdge[sensor] = true;
    } else {
        g_floor[sensor]    = value;
        g_hasFloor[sensor] = true;
    }
    return updateThresholds(sensor);
}

/**
 * @brief Calibra una superficie en TODOS los sensores y devuelve el peor estado.
 * @details Prioridad: QRD_CAL_LOW_CONTRAST > QRD_CAL_PENDING > QRD_OK.
 */
static qrd_status_t calibrateAll(bool isEdge)
{
    qrd_status_t worst = QRD_OK;
    qrd_status_t st;
    uint8_t i;

    for (i = 0; i < (uint8_t)QRD_NUM_SENSORS; i++) {
        st = calibrateSurface((qrd_sensor_t)i, isEdge);
        if (st == QRD_CAL_LOW_CONTRAST) {
            worst = st;                         /* El error de contraste tiene prioridad */
        } else if ((st == QRD_CAL_PENDING) && (worst == QRD_OK)) {
            worst = st;
        }
    }
    return worst;
}

/**
 * @brief Lee un byte de la EEPROM de datos del PIC18F4550.
 */
static uint8_t eepromReadByte(uint8_t addr)
{
    EEADR = addr;
    EECON1bits.EEPGD = 0;       /* Accede a EEPROM de datos (no a flash) */
    EECON1bits.CFGS  = 0;       /* No a registros de configuraci�n       */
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

    while (EECON1bits.WR) {
        /* Espera a que termine cualquier escritura previa en curso */
    }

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

/**
 * @brief Suma (m�dulo 256) de 'len' bytes. Sirve para generar y validar el checksum.
 */
static uint8_t eeSum(const uint8_t *buf, uint8_t len)
{
    uint8_t sum = 0;
    uint8_t i;

    for (i = 0; i < len; i++) {
        sum = (uint8_t)(sum + buf[i]);
    }
    return sum;
}

/* ======================================================================== */
/*                              INICIALIZACI�N                              */
/* ======================================================================== */

void QRD_Init(void)
{
    uint8_t i;

    CMCON = 0x07;                               /* Comparadores apagados (RA0..RA3 libres) */

    /* Pines de los fototransistores como entradas */
    QRD_S0_TRIS = 1;
    QRD_S1_TRIS = 1;

#if QRD_USE_LED_PIN
    /* Primero el nivel (LAT) y despu�s la direcci�n (TRIS), para que el LED
     * IR no se encienda un instante al configurarse como salida. */
    QRD_S0_LED_LAT = 0;  QRD_S0_LED_TRIS = 0;   /* LEDs IR como salidas, apagados */
    QRD_S1_LED_LAT = 0;  QRD_S1_LED_TRIS = 0;
#endif

    /* ADC: AN0 y AN1 anal�gicos, referencias VDD/VSS (VCFG = 00) */
    ADCON1 = (uint8_t)(QRD_ADCON1_PCFG & 0x0FU);

    /* ADCON2: bit7 ADFM = 1 (justificado a la derecha), ACQT<5:3>, ADCS<2:0> */
    ADCON2 = (uint8_t)(0x80U
                       | (uint8_t)((uint8_t)QRD_ADCON2_ACQT << 3)
                       | (uint8_t)QRD_ADCON2_ADCS);

    ADCON0 = 0x01U;                             /* ADC encendido, canal 0 */

    /* Estado inicial y umbrales PROVISIONALES (borde blanco = m�s reflexi�n) */
    g_samples = QRD_DEFAULT_SAMPLES;
    for (i = 0; i < (uint8_t)QRD_NUM_SENSORS; i++) {
        g_floor[i]      = 0;
        g_edge[i]       = 0;
        g_hasFloor[i]   = false;
        g_hasEdge[i]    = false;
        g_calibrated[i] = false;
        g_thLow[i]      = QRD_PROV_TH_LOW;
        g_thHigh[i]     = QRD_PROV_TH_HIGH;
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

    if (!SENSOR_VALID(sensor)) {
        return 0;
    }

    ledWrite(sensor, 1);
    ledSettle();
    raw = adcAverage(sensor);
    ledWrite(sensor, 0);                        /* Apaga el LED para ahorrar corriente */
    return raw;
}

uint16_t QRD_ReadReflectance(qrd_sensor_t sensor)
{
#if QRD_USE_LED_PIN
    uint16_t ambient;
    uint16_t active;
#endif

    if (!SENSOR_VALID(sensor)) {
        return 0;
    }

#if QRD_USE_LED_PIN
    /* 1) Lectura con LED APAGADO: solo luz ambiente */
    ledWrite(sensor, 0);
    ledSettle();
    ambient = rawToReflectance(adcAverage(sensor));

    /* 2) Lectura con LED ENCENDIDO: ambiente + luz reflejada */
    ledWrite(sensor, 1);
    ledSettle();
    active = rawToReflectance(adcAverage(sensor));
    ledWrite(sensor, 0);

    /* 3) La diferencia es solo la reflexi�n del LED (nunca negativa) */
    return (active > ambient) ? (uint16_t)(active - ambient) : 0U;
#else
    return rawToReflectance(adcAverage(sensor));
#endif
}

/* ======================================================================== */
/*                              CALIBRACI�N                                 */
/* ======================================================================== */

qrd_status_t QRD_CalibrateFloor(qrd_sensor_t sensor)
{
    return calibrateSurface(sensor, false);
}

qrd_status_t QRD_CalibrateEdge(qrd_sensor_t sensor)
{
    return calibrateSurface(sensor, true);
}

qrd_status_t QRD_CalibrateFloorAll(void)
{
    return calibrateAll(false);
}

qrd_status_t QRD_CalibrateEdgeAll(void)
{
    return calibrateAll(true);
}

qrd_status_t QRD_SetThresholds(qrd_sensor_t sensor, uint16_t low, uint16_t high,
                               bool edgeIsHigher)
{
    if (!SENSOR_VALID(sensor) || (low >= high) || (high > QRD_ADC_MAX)) {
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
    if (!SENSOR_VALID(sensor) || (low == NULL) || (high == NULL)) {
        return QRD_BAD_PARAM;
    }
    *low  = g_thLow[sensor];
    *high = g_thHigh[sensor];
    return QRD_OK;
}

qrd_status_t QRD_GetCalibration(qrd_sensor_t sensor, uint16_t *floorValue,
                                uint16_t *edgeValue)
{
    if (!SENSOR_VALID(sensor) || (floorValue == NULL) || (edgeValue == NULL)) {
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
    if (!SENSOR_VALID(sensor)) {
        return false;
    }
    return g_calibrated[sensor];
}

/* ======================================================================== */
/*                          DETECCI�N DE BORDE                              */
/* ======================================================================== */

/* Nota: con QRD_REQUIRE_CALIBRATION = 0 (por defecto), un sensor sin calibrar
 * usa los umbrales provisionales de QRD_Init(); conviene comprobar
 * QRD_IsCalibrated(). Con 1, devuelve false hasta que est� calibrado. */
bool QRD_IsEdge(qrd_sensor_t sensor)
{
    uint16_t r;

    if (!SENSOR_VALID(sensor)) {
        return false;
    }

#if QRD_REQUIRE_CALIBRATION
    if (!g_calibrated[sensor]) {
        return false;
    }
#endif

    r = QRD_ReadReflectance(sensor);

    if (g_edgeHigher[sensor]) {
        /* Borde = M�S reflexi�n (l�nea blanca sobre dohyo negro) */
        if (!g_edgeActive[sensor]) {
            if (r >= g_thHigh[sensor]) { g_edgeActive[sensor] = true; }     /* Entra al borde */
        } else {
            if (r <= g_thLow[sensor])  { g_edgeActive[sensor] = false; }    /* Sale del borde */
        }
    } else {
        /* Borde = MENOS reflexi�n (caso inverso) */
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

/* Solo se guardan piso y borde; los umbrales se recalculan al cargar.
 * Los umbrales fijados con QRD_SetThresholds() NO se persisten. */
qrd_status_t QRD_SaveCalibration(void)
{
    uint8_t buf[EE_SIZE];
    uint8_t i;
    uint8_t k = 0;

    /* Solo se guarda si ambos sensores tienen piso, borde y umbrales v�lidos */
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

    /* Checksum: la suma de TODOS los bytes (incluido �l) debe dar 0 */
    buf[EE_SIZE - 1U] = (uint8_t)(0U - eeSum(buf, (uint8_t)(EE_SIZE - 1U)));

    for (i = 0; i < (uint8_t)EE_SIZE; i++) {
        eepromWriteByte((uint8_t)(QRD_EEPROM_ADDR + i), buf[i]);
    }
    return QRD_OK;
}

qrd_status_t QRD_LoadCalibration(void)
{
    uint8_t buf[EE_SIZE];
    uint8_t i;
    uint8_t k;
    qrd_status_t st;
    qrd_status_t result = QRD_OK;

    for (i = 0; i < (uint8_t)EE_SIZE; i++) {
        buf[i] = eepromReadByte((uint8_t)(QRD_EEPROM_ADDR + i));
    }

    /* Valida la marca y el checksum (la suma total debe ser 0) */
    if ((buf[0] != QRD_EEPROM_MAGIC) || (eeSum(buf, (uint8_t)EE_SIZE) != 0U)) {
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
