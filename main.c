/*
 * File:   main.c
 * Author: Emmanuel Gonzalez Jimenez 
 *
 * Created on 25 de noviembre de 2026, 10:50 PM
 */


#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

#include "TB6612FNG.h"
#include "HC-SR04.h"
#include "QRD1114.h"

/* ======================================================================== */
/*          BITS DE CONFIGURACIÓN (cristal 20 MHz -> CPU a 48 MHz)          */
/* ======================================================================== */
/* Si tu cristal es distinto, cámbialos (MPLAB X: Window > Target Memory
 * Views > Configuration Bits) y actualiza HCSR04_FOSC_MHZ / QRD_FOSC_MHZ. */
#pragma config PLLDIV = 5           /* 20 MHz / 5 = 4 MHz hacia el PLL      */
#pragma config CPUDIV = OSC1_PLL2   /* PLL 96 MHz / 2 = 48 MHz de CPU       */
#pragma config USBDIV = 2           /* Reloj USB desde el PLL (no se usa)   */
#pragma config FOSC = HSPLL_HS      /* Cristal HS con PLL                   */
#pragma config FCMEN = OFF
#pragma config IESO = OFF
#pragma config PWRT = OFF
#pragma config BOR = OFF
#pragma config BORV = 3
#pragma config VREGEN = OFF
#pragma config WDT = OFF            /* Sin watchdog                         */
#pragma config WDTPS = 32768
#pragma config MCLRE = ON
#pragma config LPT1OSC = OFF
#pragma config PBADEN = OFF         /* PORTB<4:0> digitales al reset (TB6612) */
#pragma config CCP2MX = ON          /* CCP2 en RC1 (PWMB)                   */
#pragma config STVREN = ON
#pragma config LVP = OFF            /* Sin programación en bajo voltaje     */
#pragma config XINST = OFF
#pragma config DEBUG = OFF

/* ======================================================================== */
/*                    PARÁMETROS DE LA RUTINA (AFINAR)                      */
/* ======================================================================== */

/* ---- Módulo juez --------------------------------------------------------- */
#define JUDGE_READY_PIN       PORTEbits.RE0
#define JUDGE_READY_TRIS      TRISEbits.TRISE0
#define JUDGE_GO_PIN          PORTEbits.RE1
#define JUDGE_GO_TRIS         TRISEbits.TRISE1
#define JUDGE_READY_ACTIVE    1         /* Nivel lógico con READY activo     */
#define JUDGE_GO_ACTIVE       1         /* Nivel lógico con GO activo        */
#define JUDGE_DEBOUNCE_MS     20UL      /* Antifiltro de las señales del juez */

/* ---- Detección de rival ------------------------------------------------- */
#define ATTACK_DIST_CM        40U       /* Distancia para considerar al rival */
#define T_LOST_MS             100UL     /* Tiempo que "recuerda" al rival tras perderlo de vista */

/* ---- Velocidades (0 a 100 %) -------------------------------------------- */
#define MIN_MOTOR_SPEED       20U       /* Duty mínimo para vencer la fricción */
#define SPEED_SEARCH          45U       /* Giro de búsqueda                  */
#define SPEED_ADVANCE         60U       /* Avance de la rutina               */
#define SPEED_AIM             50U       /* Giro para apuntar al rival        */
#define SPEED_ATTACK          100U      /* Embestida                         */
#define SPEED_EVADE           90U       /* Escape del borde                  */

/* ---- Tiempos de la rutina (ms) ------------------------------------------ */
#define T_SEARCH_MS           450UL     /* Cuánto gira buscando              */
#define T_ADVANCE_MS          350UL     /* Cuánto avanza                     */
#define T_EVADE_BACK_MS       200UL     /* Retroceso al detectar borde       */
#define T_EVADE_TURN_MS       180UL     /* Giro de escape                    */

/* ---- Calibración de los QRD1114 ------------------------------------------
 * Si no hay calibración guardada en EEPROM (o FORCE_CALIBRATION = 1), al
 * encender se ejecuta una calibración guiada por tiempo:
 *   1) CAL_WAIT_MS para colocar el robot sobre el dohyo NEGRO -> mide el piso.
 *   2) CAL_WAIT_MS para colocar AMBOS sensores sobre la línea BLANCA -> mide
 *      el borde y guarda en EEPROM.
 * Pon FORCE_CALIBRATION = 1, programa, calibra, y vuelve a ponerlo en 0.   */
#define FORCE_CALIBRATION     0
#define CAL_WAIT_MS           5000U

/* ---- Reloj de 1 ms con Timer0 --------------------------------------------
 * Fcy = 48 MHz / 4 = 12 MHz; prescaler 1:8 -> 1.5 MHz; 1 ms = 1500 cuentas.
 * Precarga = 65536 - 1500 = 64036 = 0xFA24.                                */
#define TMR0_RELOAD_H         0xFA
#define TMR0_RELOAD_L         0x24

/* ======================================================================== */
/*                              TIPOS DE DATOS                              */
/* ======================================================================== */

/** Estados generales del combate (controlados por el juez). */
typedef enum {
    MATCH_IDLE = 0,     /**< Esperando READY                          */
    MATCH_ARMED,        /**< READY activo, sensores activos, sin moverse */
    MATCH_FIGHT         /**< GO recibido: combate                     */
} match_state_t;

/** Acción actual del robot durante el combate. */
typedef enum {
    ACT_SEARCH = 0,     /**< Gira buscando al rival            */
    ACT_ADVANCE,        /**< Avanza                            */
    ACT_AIM,            /**< Gira hacia el rival lateral       */
    ACT_ATTACK,         /**< Embiste                           */
    ACT_EVADE_BACK,     /**< Retrocede (borde detectado)       */
    ACT_EVADE_TURN      /**< Gira alejándose del borde         */
} action_t;

/** Antifiltro por tiempo para una señal digital. */
typedef struct {
    bool     stable;    /**< Valor estable actual              */
    bool     lastRaw;   /**< Última lectura cruda              */
    uint32_t tChange;   /**< Instante del último cambio crudo  */
} debounce_t;

/* ======================================================================== */
/*                         VARIABLES GLOBALES (static)                      */
/* ======================================================================== */

static volatile uint32_t g_ms = 0;              /* Milisegundos desde el arranque */

static match_state_t g_state = MATCH_IDLE;      /* Estado del combate             */
static action_t      g_action = ACT_SEARCH;     /* Acción actual                  */
static uint32_t      g_actionStart = 0;         /* Instante en que inició la acción */
static uint32_t      g_lastSeen = 0;            /* Última vez que se vio al rival */
static bool          g_spinRight = true;        /* Sentido del giro de búsqueda   */
static bool          g_turnRight = true;        /* Sentido del giro de escape     */
static bool          g_goWasLow = false;        /* GO se vio inactivo estando ARMED */

static uint16_t      g_dist[HCSR04_NUM_SENSORS];/* Últimas distancias (cm)        */
static uint8_t       g_usIndex = 0;             /* Siguiente ultrasónico a medir  */

static debounce_t    g_ready = { false, false, 0 };
static debounce_t    g_go    = { false, false, 0 };

/* ======================================================================== */
/*                        INTERRUPCIÓN Y RELOJ DE 1 ms                      */
/* ======================================================================== */

/**
 * @brief ISR: Timer0 desborda cada 1 ms. Recarga el timer y cuenta.
 */
void __interrupt(high_priority) ISR(void)
{
    if (INTCONbits.TMR0IE && INTCONbits.TMR0IF) {
        TMR0H = TMR0_RELOAD_H;      /* En modo 16 bits: primero el byte alto */
        TMR0L = TMR0_RELOAD_L;
        INTCONbits.TMR0IF = 0;
        g_ms++;
    }
}

/**
 * @brief Configura Timer0 como base de tiempo de 1 ms y habilita interrupciones.
 */
static void timerInit(void)
{
    /* T0CON: TMR0ON=1, T08BIT=0 (16 bits), T0CS=0 (reloj interno),
     *        PSA=0 (prescaler activo), T0PS=010 (1:8)  ->  0b10000010 */
    T0CON = 0x82;
    TMR0H = TMR0_RELOAD_H;
    TMR0L = TMR0_RELOAD_L;
    INTCONbits.TMR0IF = 0;
    INTCONbits.TMR0IE = 1;
    INTCONbits.GIE    = 1;
}

/**
 * @brief Devuelve los milisegundos transcurridos (lectura atómica de 32 bits).
 * @details Se apaga TMR0IE un instante; si el timer desborda en ese lapso, la
 *          bandera queda pendiente y la ISR corre al reactivarla (no se pierde
 *          ningún milisegundo).
 */
static uint32_t millis(void)
{
    uint32_t t;

    INTCONbits.TMR0IE = 0;
    t = g_ms;
    INTCONbits.TMR0IE = 1;
    return t;
}

/** @brief Espera bloqueante (solo para la calibración inicial). */
static void waitMs(uint16_t ms)
{
    uint32_t t0 = millis();

    while ((millis() - t0) < ms) {
        /* Espera */
    }
}

/* ======================================================================== */
/*                            MÓDULO JUEZ (READY / GO)                      */
/* ======================================================================== */

/** @brief Configura los pines del juez como entradas. */
static void judgeInit(void)
{
    JUDGE_READY_TRIS = 1;
    JUDGE_GO_TRIS    = 1;
}

/**
 * @brief Antifiltro: la lectura cruda debe mantenerse igual JUDGE_DEBOUNCE_MS
 *        para que el valor estable cambie. Evita salidas en falso por ruido.
 */
static bool debounceUpdate(debounce_t *d, bool raw)
{
    uint32_t now = millis();

    if (raw != d->lastRaw) {
        d->lastRaw = raw;
        d->tChange = now;                       /* Cambió: reinicia el conteo */
    } else if ((now - d->tChange) >= JUDGE_DEBOUNCE_MS) {
        d->stable = raw;                        /* Se mantuvo: es válido */
    }
    return d->stable;
}

/* ======================================================================== */
/*                               SENSORES                                   */
/* ======================================================================== */

/** @brief Marca las 3 distancias como "sin rival". */
static void resetDistances(void)
{
    uint8_t i;

    for (i = 0; i < (uint8_t)HCSR04_NUM_SENSORS; i++) {
        g_dist[i] = HCSR04_DIST_OUT_OF_RANGE;
    }
    g_usIndex = 0;
}

/**
 * @brief Mide UN solo ultrasónico por llamada (round-robin: izq, centro, der).
 * @details Así el lazo principal sigue revisando los QRD cada pocos ms.
 */
static void updateUltrasonic(void)
{
    g_dist[g_usIndex] = HCSR04_GetDistanceCm((hcsr04_sensor_t)g_usIndex);

    g_usIndex++;
    if (g_usIndex >= (uint8_t)HCSR04_NUM_SENSORS) {
        g_usIndex = 0;
    }
}

/**
 * @brief true si el sensor ve algo a menos de ATTACK_DIST_CM.
 * @note  Los valores especiales (0xFFFE / 0xFFFF) son mayores que el umbral,
 *        así que nunca cuentan como rival.
 */
static bool rivalSeen(hcsr04_sensor_t sensor)
{
    return (g_dist[(uint8_t)sensor] <= ATTACK_DIST_CM);
}

/** @brief true si ambos QRD tienen umbrales válidos (calibrados). */
static bool lineSensorsCalibrated(void)
{
    return (QRD_IsCalibrated(QRD_SENSOR_LEFT) && QRD_IsCalibrated(QRD_SENSOR_RIGHT));
}

/** @brief Calibración guiada por tiempo de los QRD1114 (ver parámetros). */
static void calibrateLineSensors(void)
{
    waitMs(CAL_WAIT_MS);                        /* Robot sobre dohyo NEGRO */
    (void)QRD_CalibrateFloorAll();

    waitMs(CAL_WAIT_MS);                        /* Ambos sensores sobre línea BLANCA */
    if (QRD_CalibrateEdgeAll() == QRD_OK) {
        (void)QRD_SaveCalibration();            /* Persiste en EEPROM */
    }
    /* Si falló (QRD_CAL_LOW_CONTRAST) el robot NO se armará: revisa R_C,
     * la altura de los sensores (1 cm) y la luz ambiente. */
}

/* ======================================================================== */
/*                            ACCIONES DEL ROBOT                            */
/* ======================================================================== */

/** @brief Giro sobre su eje hacia la derecha (true) o izquierda (false). */
static void spin(bool right, uint8_t speed)
{
    if (right) {
        TB6612_RobotSpinRight(speed);
    } else {
        TB6612_RobotSpinLeft(speed);
    }
}

/**
 * @brief Cambia la acción actual, registra el instante y manda el comando a
 *        los motores (una sola vez por cambio).
 */
static void setAction(action_t action)
{
    g_action      = action;
    g_actionStart = millis();

    switch (action) {
        case ACT_SEARCH:      spin(g_spinRight, SPEED_SEARCH);     break;
        case ACT_ADVANCE:     TB6612_RobotForward(SPEED_ADVANCE);  break;
        case ACT_AIM:         spin(g_spinRight, SPEED_AIM);        break;
        case ACT_ATTACK:      TB6612_RobotForward(SPEED_ATTACK);   break;
        case ACT_EVADE_BACK:  TB6612_RobotBackward(SPEED_EVADE);   break;
        case ACT_EVADE_TURN:  spin(g_turnRight, SPEED_EVADE);      break;
        default:              TB6612_RobotBrake();                 break;
    }
}

/** @brief Gira hacia el rival lateral (solo reenvía el comando si cambia). */
static void aimAt(bool right)
{
    if ((g_action != ACT_AIM) || (g_spinRight != right)) {
        g_spinRight = right;
        setAction(ACT_AIM);
    }
}

/* ======================================================================== */
/*                          CAMBIOS DE ESTADO GENERAL                       */
/* ======================================================================== */

/** @brief Detiene todo y deshabilita el driver (STBY = 0). */
static void enterIdle(void)
{
    TB6612_RobotStop();
    TB6612_Disable();
    g_state = MATCH_IDLE;
}

/** @brief READY recibido: activa los sensores (motores siguen deshabilitados). */
static void enterArmed(void)
{
    resetDistances();
    g_goWasLow = false;             /* Exige ver GO inactivo antes de arrancar */
    g_state = MATCH_ARMED;
}

/** @brief GO recibido: habilita el driver e inicia la rutina. */
static void startFight(void)
{
    TB6612_Enable();
    g_lastSeen  = 0;
    g_spinRight = true;
    g_state     = MATCH_FIGHT;
    setAction(ACT_SEARCH);
}

/* ======================================================================== */
/*                        RUTINA DE COMBATE (UN PASO)                       */
/* ======================================================================== */

/**
 * @brief Ejecuta un paso de la rutina; se llama continuamente en FIGHT.
 */
static void fightStep(void)
{
    uint8_t  edge;
    uint32_t elapsed;

    /* ---- 1) PRIORIDAD ABSOLUTA: bordes del dohyo (QRD1114) -------------- */
    edge = QRD_GetEdgeMask();
    if (edge != 0U) {
        if (g_action != ACT_EVADE_BACK) {
            /* Borde a la izquierda -> gira a la derecha, y viceversa.
             * Si lo ven los dos, gira a la derecha. */
            g_turnRight = ((edge & QRD_EDGE_LEFT_MASK) != 0U);
            setAction(ACT_EVADE_BACK);
        }
        return;                     /* Mientras haya borde: sigue retrocediendo */
    }

    elapsed = millis() - g_actionStart;

    /* ---- 2) Maniobras de escape en curso -------------------------------- */
    if (g_action == ACT_EVADE_BACK) {
        if (elapsed >= T_EVADE_BACK_MS) {
            setAction(ACT_EVADE_TURN);
        }
        return;
    }
    if (g_action == ACT_EVADE_TURN) {
        if (elapsed >= T_EVADE_TURN_MS) {
            setAction(ACT_SEARCH);
        }
        return;
    }

    /* ---- 3) Sensores de distancia (uno por vuelta) ----------------------- */
    updateUltrasonic();

    if (rivalSeen(HCSR04_SENSOR_CENTER)) {
        g_lastSeen = millis();
        if (g_action != ACT_ATTACK) {
            setAction(ACT_ATTACK);              /* Rival al frente: ¡embestir! */
        }
    } else if (rivalSeen(HCSR04_SENSOR_LEFT)) {
        g_lastSeen = millis();
        aimAt(false);                           /* Rival a la izquierda: gira a la izquierda */
    } else if (rivalSeen(HCSR04_SENSOR_RIGHT)) {
        g_lastSeen = millis();
        aimAt(true);                            /* Rival a la derecha: gira a la derecha */
    } else {
        /* ---- 4) Sin rival: rutina BUSCAR -> AVANZAR -> BUSCAR ... ------- */
        switch (g_action) {
            case ACT_SEARCH:
                if (elapsed >= T_SEARCH_MS) {
                    setAction(ACT_ADVANCE);
                }
                break;

            case ACT_ADVANCE:
                if (elapsed >= T_ADVANCE_MS) {
                    g_spinRight = !g_spinRight; /* Alterna el sentido de búsqueda */
                    setAction(ACT_SEARCH);
                }
                break;

            default:                            /* ATTACK o AIM: rival fuera de vista */
                /* Conserva la acción T_LOST_MS por si fue una lectura perdida;
                 * pasado ese tiempo vuelve a buscar. */
                if ((millis() - g_lastSeen) >= T_LOST_MS) {
                    setAction(ACT_SEARCH);
                }
                break;
        }
    }
}

/* ======================================================================== */
/*                                  MAIN                                    */
/* ======================================================================== */

void main(void)
{
    bool ready;
    bool go;

    /* ---- Inicialización de librerías y periféricos ---------------------- */
    TB6612_Init();                      /* Pines, PWM (Timer2/CCP) y STBY */
    TB6612_SetMinSpeed(MIN_MOTOR_SPEED);
    HCSR04_Init();                      /* Pines y Timer1                 */
    QRD_Init();                         /* ADC (ADCON1 = AN0 y AN1 analógicos) */
    judgeInit();
    resetDistances();
    timerInit();                        /* Reloj de 1 ms (Timer0 + GIE)   */

    enterIdle();                        /* Arranque seguro: motores deshabilitados */

    /* ---- Calibración de los sensores de borde --------------------------- */
    if ((FORCE_CALIBRATION != 0) || (QRD_LoadCalibration() != QRD_OK)) {
        calibrateLineSensors();
    }

    /* ---- Lazo principal: máquina de estados del juez -------------------- */
    while (1) {
        ready = debounceUpdate(&g_ready, (JUDGE_READY_PIN == JUDGE_READY_ACTIVE));
        go    = debounceUpdate(&g_go,    (JUDGE_GO_PIN    == JUDGE_GO_ACTIVE));

        switch (g_state) {

            case MATCH_IDLE:
                /* Solo se arma si los sensores de borde están calibrados */
                if (ready && lineSensorsCalibrated()) {
                    enterArmed();
                }
                break;

            case MATCH_ARMED:
                if (!ready) {
                    enterIdle();
                    break;
                }

                /* Sensores ACTIVOS: se leen continuamente para tener datos
                 * frescos al recibir GO. Los motores siguen deshabilitados. */
                (void)QRD_GetEdgeMask();
                updateUltrasonic();

                /* Arranca solo con un flanco: GO debe verse inactivo primero */
                if (!go) {
                    g_goWasLow = true;
                } else if (g_goWasLow) {
                    startFight();
                }
                break;

            case MATCH_FIGHT:
                if (!ready) {
                    enterIdle();        /* READY se cayó: paro inmediato */
                    break;
                }
                fightStep();
                break;

            default:
                enterIdle();
                break;
        }
    }
}