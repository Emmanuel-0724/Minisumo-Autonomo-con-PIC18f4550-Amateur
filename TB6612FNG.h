/*
 * File:   TB6612FNG.h
 * Author: Luis Angel Millan Vasquez
 * Comments:
 * Revision history: 
 */
#ifndef TB6612FNG_H
#define TB6612FNG_H

#include <xc.h>
#include <stdint.h>
#include <stdbool.h>

/* ======================================================================== */
/*                    CONFIGURACIÓN DE HARDWARE (EDITAR)                    */
/* ======================================================================== */

/* ---- Pines de dirección del Motor A (izquierdo) ------------------------ */
#define TB6612_AIN1_LAT     LATBbits.LATB0      /* Salida AIN1 */
#define TB6612_AIN1_TRIS    TRISBbits.TRISB0    /* Dirección AIN1 */
#define TB6612_AIN2_LAT     LATBbits.LATB1      /* Salida AIN2 */
#define TB6612_AIN2_TRIS    TRISBbits.TRISB1

/* ---- Pines de dirección del Motor B (derecho) -------------------------- */
#define TB6612_BIN1_LAT     LATBbits.LATB2      /* Salida BIN1 */
#define TB6612_BIN1_TRIS    TRISBbits.TRISB2
#define TB6612_BIN2_LAT     LATBbits.LATB3      /* Salida BIN2 */
#define TB6612_BIN2_TRIS    TRISBbits.TRISB3

/* ---- Pin de standby ---------------------------------------------------- */
#define TB6612_STBY_LAT     LATBbits.LATB4
#define TB6612_STBY_TRIS    TRISBbits.TRISB4

/* ---- Pines PWM (deben coincidir con los pines de los módulos CCP) ------- */
/* PIC18F4550: CCP1 -> RC2 (PWMA), CCP2 -> RC1 (PWMB) por defecto           */
#define TB6612_PWMA_TRIS    TRISCbits.TRISC2
#define TB6612_PWMB_TRIS    TRISCbits.TRISC1

/* ---- Resolución del PWM -------------------------------------------------
 * PWM de 10 bits => duty de 0 a 1023.
 * Frecuencia PWM = Fosc / (4 * (PR2 + 1) * Prescaler_TMR2)
 * Ejemplo: Fosc = 8 MHz, PR2 = 255, prescaler 1:1 -> 7.8 kHz.
 * (El TB6612FNG admite hasta 100 kHz.)                                     */
#define TB6612_PWM_MAX      1023U

/* ---- Inicialización del módulo PWM (Timer2 + CCP1 + CCP2) --------------- */
#define TB6612_PWM_HW_INIT()            \
    do {                                \
        PR2 = 255;                      \
        T2CONbits.T2CKPS = 0b00;        /* Prescaler 1:1 */ \
        CCP1CONbits.CCP1M = 0b1100;     /* CCP1 en modo PWM */ \
        CCP2CONbits.CCP2M = 0b1100;     /* CCP2 en modo PWM */ \
        CCPR1L = 0; CCP1CONbits.DC1B = 0; \
        CCPR2L = 0; CCP2CONbits.DC2B = 0; \
        T2CONbits.TMR2ON = 1;           /* Arranca Timer2 */ \
    } while (0)

/* ---- Escritura del duty (10 bits) para PWMA y PWMB ---------------------- */
#define TB6612_PWMA_WRITE(d)            \
    do {                                \
        CCPR1L = (uint8_t)((d) >> 2);   \
        CCP1CONbits.DC1B = (uint8_t)((d) & 0x03); \
    } while (0)

#define TB6612_PWMB_WRITE(d)            \
    do {                                \
        CCPR2L = (uint8_t)((d) >> 2);   \
        CCP2CONbits.DC2B = (uint8_t)((d) & 0x03); \
    } while (0)

/* ======================================================================== */
/*                              TIPOS DE DATOS                              */
/* ======================================================================== */

/** @brief Identificador del motor. */
typedef enum {
    TB6612_MOTOR_A = 0,     /**< Motor A (izquierdo) */
    TB6612_MOTOR_B = 1      /**< Motor B (derecho)   */
} tb6612_motor_t;

/** @brief Estado actual de un motor. */
typedef enum {
    TB6612_STATE_STOP = 0,  /**< Rueda libre (IN1=0, IN2=0) */
    TB6612_STATE_FORWARD,   /**< Avanzando                  */
    TB6612_STATE_BACKWARD,  /**< Retrocediendo              */
    TB6612_STATE_BRAKE      /**< Freno corto (IN1=1, IN2=1) */
} tb6612_state_t;

/* ======================================================================== */
/*                     FUNCIONES: INICIALIZACIÓN Y STBY                     */
/* ======================================================================== */

/**
 * @brief Inicializa pines, PWM y deja el driver en estado seguro
 *        (motores en stop y STBY habilitado).
 * @note  Llamar una sola vez al inicio, después de configurar el oscilador
 *        y de poner los pines analógicos como digitales (ADCON1/ANSEL).
 */
void TB6612_Init(void);

/** @brief Saca el driver de standby (STBY = 1). Los motores pueden operar. */
void TB6612_Enable(void);

/** @brief Pone el driver en standby (STBY = 0). Salidas en alta impedancia. */
void TB6612_Disable(void);

/* ======================================================================== */
/*                       FUNCIONES: CONTROL POR MOTOR                       */
/* ======================================================================== */

/**
 * @brief Mueve un motor con velocidad con signo.
 * @param motor  TB6612_MOTOR_A o TB6612_MOTOR_B.
 * @param speed  -100 a +100 (%). Positivo = adelante, negativo = atrás,
 *               0 = freno corto. Valores fuera de rango se saturan.
 */
void TB6612_SetMotor(tb6612_motor_t motor, int8_t speed);

/** @brief Motor hacia adelante con velocidad 0-100 %. */
void TB6612_Forward(tb6612_motor_t motor, uint8_t speed);

/** @brief Motor hacia atrás con velocidad 0-100 %. */
void TB6612_Backward(tb6612_motor_t motor, uint8_t speed);

/** @brief Freno corto del motor (IN1=1, IN2=1). Detiene el motor rápido. */
void TB6612_Brake(tb6612_motor_t motor);

/** @brief Stop en rueda libre (IN1=0, IN2=0). El motor se detiene por inercia. */
void TB6612_Stop(tb6612_motor_t motor);

/**
 * @brief Invierte por software el sentido de un motor.
 * @param inverted true = invierte; útil si el motor quedó cableado al revés.
 */
void TB6612_SetInverted(tb6612_motor_t motor, bool inverted);

/**
 * @brief Define el duty mínimo (%) que se aplica cuando speed != 0.
 * @details Compensa la zona muerta: con duty muy bajo el motor no arranca
 *          por la fricción estática. El rango 1-100 de speed se reescala a
 *          [minSpeed, 100].
 * @param minSpeed 0 a 100 (%). Por defecto 0.
 */
void TB6612_SetMinSpeed(uint8_t minSpeed);

/** @brief Devuelve el estado actual del motor. */
tb6612_state_t TB6612_GetState(tb6612_motor_t motor);

/** @brief Devuelve la última velocidad con signo aplicada (-100..100). */
int8_t TB6612_GetSpeed(tb6612_motor_t motor);

/* ======================================================================== */
/*                  FUNCIONES: NIVEL ROBOT (DIFERENCIAL)                    */
/* ======================================================================== */

/**
 * @brief Mueve ambos motores a la vez.
 * @param left   Velocidad motor izquierdo (A), -100..100.
 * @param right  Velocidad motor derecho (B),  -100..100.
 */
void TB6612_Move(int8_t left, int8_t right);

/** @brief Robot hacia adelante (0-100 %). */
void TB6612_RobotForward(uint8_t speed);

/** @brief Robot hacia atrás (0-100 %). */
void TB6612_RobotBackward(uint8_t speed);

/** @brief Giro suave a la izquierda: motor izquierdo frenado, derecho avanza. */
void TB6612_RobotTurnLeft(uint8_t speed);

/** @brief Giro suave a la derecha: motor derecho frenado, izquierdo avanza. */
void TB6612_RobotTurnRight(uint8_t speed);

/** @brief Giro sobre su propio eje a la izquierda (motores en sentido contrario). */
void TB6612_RobotSpinLeft(uint8_t speed);

/** @brief Giro sobre su propio eje a la derecha (motores en sentido contrario). */
void TB6612_RobotSpinRight(uint8_t speed);

/** @brief Freno corto en ambos motores (útil para no salirse del dohyo). */
void TB6612_RobotBrake(void);

/** @brief Stop en rueda libre en ambos motores. */
void TB6612_RobotStop(void);

#endif /* TB6612FNG_H */