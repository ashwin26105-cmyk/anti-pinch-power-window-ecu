#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

#define MOTOR_UP     (+1)
#define MOTOR_DOWN   (-1)
#define MOTOR_OFF    (0)

void motor_init(void);

/* dir: MOTOR_UP / MOTOR_DOWN / MOTOR_OFF, duty in % */
void motor_drive(int dir, uint32_t duty);

#endif
