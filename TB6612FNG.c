/*
 * File:   TB6612FNG.c
 * Author: Luis Angel Millan Vasquez
 *
 * Created on 25 de noviembre de 2026, 10:48 PM
 */
#include "tb6612fng.h"

/* ======================================================================== */
/*                         VARIABLES PRIVADAS (static)                      */
/* ======================================================================== */

/** Estado actual de cada motor. */
static tb6612_state_t g_state[2] = { TB6612_STATE_STOP, TB6612_STATE_STOP };

/** Última velocidad con signo aplicada a cada motor (-100..100). */
static int8_t g_speed[2] = { 0, 0 };

/** Bandera de inversión de sentido por software para cada motor. */
static bool g_inverted[2] = { false, false };

/** Duty mínimo (%) para vencer la fricción estática. */
static uint8_t g_minSpeed = 0;

/* ======================================================================== */
/*                         FUNCIONES PRIVADAS (static)                      */
/* ======================================================================== */

/**
 * @brief Escribe los niveles de IN1 e IN2 del motor indicado.
 */
static void setDirPins(tb6612_motor_t motor, uint8_t in1, uint8_t in2)
{
    if (motor == TB6612_MOTOR_A) {
        TB6612_AIN1_LAT = in1;
        TB6612_AIN2_LAT = in2;
    } else {
        TB6612_BIN1_LAT = in1;
        TB6612_BIN2_LAT = in2;
    }
}

/**
 * @brief Escribe el duty (0..TB6612_PWM_MAX) en el PWM del motor indicado.
 */
static void setPwm(tb6612_motor_t motor, uint16_t duty)
{
    if (duty > TB6612_PWM_MAX) {
        duty = TB6612_PWM_MAX;              /* Saturación de seguridad */
    }
    if (motor == TB6612_MOTOR_A) {
        TB6612_PWMA_WRITE(duty);
    } else {
        TB6612_PWMB_WRITE(duty);
    }
}

/**
 * @brief Convierte una velocidad en % (0-100) a duty del PWM,
 *        aplicando el duty mínimo configurado.
 * @details Si speed = 0 -> duty = 0. Si speed >= 1, se reescala:
 *          pct = min + (100 - min) * speed / 100
 *          duty = pct * PWM_MAX / 100
 *          Se usa aritmética de 32 bits para evitar desbordamiento
 *          (100 * 1023 = 102300 > 65535).
 */
static uint16_t speedToDuty(uint8_t speed)
{
    uint32_t pct;

    if (speed == 0) {
        return 0;
    }
    if (speed > 100) {
        speed = 100;
    }

    pct = (uint32_t)g_minSpeed + (((uint32_t)(100U - g_minSpeed) * speed) / 100U);
    return (uint16_t)((pct * TB6612_PWM_MAX) / 100U);
}

/* ======================================================================== */
/*                     INICIALIZACIÓN Y STANDBY                             */
/* ======================================================================== */

void TB6612_Init(void)
{
    /* Pines de dirección, STBY y PWM como salidas */
    TB6612_AIN1_TRIS = 0;
    TB6612_AIN2_TRIS = 0;
    TB6612_BIN1_TRIS = 0;
    TB6612_BIN2_TRIS = 0;
    TB6612_STBY_TRIS = 0;
    TB6612_PWMA_TRIS = 0;
    TB6612_PWMB_TRIS = 0;

    /* Estado seguro inicial: driver en standby y motores libres */
    TB6612_STBY_LAT = 0;
    setDirPins(TB6612_MOTOR_A, 0, 0);
    setDirPins(TB6612_MOTOR_B, 0, 0);

    /* Configura el hardware PWM (Timer2 + CCP) y duty = 0 */
    TB6612_PWM_HW_INIT();
    setPwm(TB6612_MOTOR_A, 0);
    setPwm(TB6612_MOTOR_B, 0);

    /* Variables de estado */
    g_state[0] = g_state[1] = TB6612_STATE_STOP;
    g_speed[0] = g_speed[1] = 0;

    /* Habilita el driver */
    TB6612_STBY_LAT = 1;
}

void TB6612_Enable(void)
{
    TB6612_STBY_LAT = 1;
}

void TB6612_Disable(void)
{
    TB6612_STBY_LAT = 0;
}

/* ======================================================================== */
/*                          CONTROL POR MOTOR                               */
/* ======================================================================== */

void TB6612_SetMotor(tb6612_motor_t motor, int8_t speed)
{
    uint8_t idx = (uint8_t)motor;
    uint8_t mag;
    bool forward;

    /* Saturación del rango de entrada: -100..100 */
    if (speed > 100)  { speed = 100; }
    if (speed < -100) { speed = -100; }

    /* Velocidad 0 -> freno corto (frena activamente, útil en sumo) */
    if (speed == 0) {
        TB6612_Brake(motor);
        return;
    }

    /* Separa sentido y magnitud */
    forward = (speed > 0);
    mag = (uint8_t)(forward ? speed : -speed);

    /* Aplica la inversión por software si corresponde */
    if (g_inverted[idx]) {
        forward = !forward;
    }

    /* Primero la dirección, luego el duty */
    if (forward) {
        setDirPins(motor, 1, 0);        /* CW  */
    } else {
        setDirPins(motor, 0, 1);        /* CCW */
    }
    setPwm(motor, speedToDuty(mag));

    /* Actualiza el estado reportado (según el sentido pedido por el usuario) */
    g_speed[idx] = speed;
    g_state[idx] = (speed > 0) ? TB6612_STATE_FORWARD : TB6612_STATE_BACKWARD;
}

void TB6612_Forward(tb6612_motor_t motor, uint8_t speed)
{
    if (speed > 100) { speed = 100; }
    TB6612_SetMotor(motor, (int8_t)speed);
}

void TB6612_Backward(tb6612_motor_t motor, uint8_t speed)
{
    if (speed > 100) { speed = 100; }
    TB6612_SetMotor(motor, (int8_t)(-(int8_t)speed));
}

void TB6612_Brake(tb6612_motor_t motor)
{
    uint8_t idx = (uint8_t)motor;

    setDirPins(motor, 1, 1);            /* IN1=1, IN2=1 -> freno corto */
    setPwm(motor, TB6612_PWM_MAX);      /* PWM en alto (el freno no depende de él) */

    g_speed[idx] = 0;
    g_state[idx] = TB6612_STATE_BRAKE;
}

void TB6612_Stop(tb6612_motor_t motor)
{
    uint8_t idx = (uint8_t)motor;

    setDirPins(motor, 0, 0);            /* IN1=0, IN2=0 -> alta impedancia */
    setPwm(motor, 0);

    g_speed[idx] = 0;
    g_state[idx] = TB6612_STATE_STOP;
}

void TB6612_SetInverted(tb6612_motor_t motor, bool inverted)
{
    g_inverted[(uint8_t)motor] = inverted;
}

void TB6612_SetMinSpeed(uint8_t minSpeed)
{
    if (minSpeed > 100) {
        minSpeed = 100;
    }
    g_minSpeed = minSpeed;
}

tb6612_state_t TB6612_GetState(tb6612_motor_t motor)
{
    return g_state[(uint8_t)motor];
}

int8_t TB6612_GetSpeed(tb6612_motor_t motor)
{
    return g_speed[(uint8_t)motor];
}

/* ======================================================================== */
/*                        NIVEL ROBOT (DIFERENCIAL)                         */
/* ======================================================================== */

void TB6612_Move(int8_t left, int8_t right)
{
    TB6612_SetMotor(TB6612_MOTOR_A, left);
    TB6612_SetMotor(TB6612_MOTOR_B, right);
}

void TB6612_RobotForward(uint8_t speed)
{
    TB6612_Forward(TB6612_MOTOR_A, speed);
    TB6612_Forward(TB6612_MOTOR_B, speed);
}

void TB6612_RobotBackward(uint8_t speed)
{
    TB6612_Backward(TB6612_MOTOR_A, speed);
    TB6612_Backward(TB6612_MOTOR_B, speed);
}

void TB6612_RobotTurnLeft(uint8_t speed)
{
    TB6612_Brake(TB6612_MOTOR_A);               /* Izquierdo frenado (pivote) */
    TB6612_Forward(TB6612_MOTOR_B, speed);      /* Derecho avanza */
}

void TB6612_RobotTurnRight(uint8_t speed)
{
    TB6612_Forward(TB6612_MOTOR_A, speed);      /* Izquierdo avanza */
    TB6612_Brake(TB6612_MOTOR_B);               /* Derecho frenado (pivote) */
}

void TB6612_RobotSpinLeft(uint8_t speed)
{
    TB6612_Backward(TB6612_MOTOR_A, speed);     /* Izquierdo hacia atrás */
    TB6612_Forward(TB6612_MOTOR_B, speed);      /* Derecho hacia adelante */
}

void TB6612_RobotSpinRight(uint8_t speed)
{
    TB6612_Forward(TB6612_MOTOR_A, speed);      /* Izquierdo hacia adelante */
    TB6612_Backward(TB6612_MOTOR_B, speed);     /* Derecho hacia atrás */
}

void TB6612_RobotBrake(void)
{
    TB6612_Brake(TB6612_MOTOR_A);
    TB6612_Brake(TB6612_MOTOR_B);
}

void TB6612_RobotStop(void)
{
    TB6612_Stop(TB6612_MOTOR_A);
    TB6612_Stop(TB6612_MOTOR_B);
}

