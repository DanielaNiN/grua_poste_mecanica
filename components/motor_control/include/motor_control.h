#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdint.h>

// Inicializar el control de motores
void motor_init(void);

// ========== MOTOR DC 1: MOVIMIENTO HORIZONTAL ==========
// Motor derecho (IN1, IN2)
void motor_right_forward(uint8_t speed);
void motor_right_backward(uint8_t speed);
void motor_right_stop(void);

// Motor izquierdo (IN3, IN4)
void motor_left_forward(uint8_t speed);
void motor_left_backward(uint8_t speed);
void motor_left_stop(void);

// ========== MOTOR DC 2: MOVIMIENTO VERTICAL ==========
// Ambos motores simultáneos
void motor_forward(uint8_t speed);
void motor_backward(uint8_t speed);
void motor_stop(void);

#endif // MOTOR_CONTROL_H