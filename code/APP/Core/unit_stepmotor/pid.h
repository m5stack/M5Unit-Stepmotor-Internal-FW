#ifndef __PID_H_
#define __PID_H_

#include "main.h"

typedef struct {
    int8_t *kp;
    int8_t *ki;
    int8_t *kd;

    int32_t ek;
    int32_t ek1;
    int32_t ek2;
} PID_IncType_t;

typedef struct {
    int8_t *kp;
    int8_t *ki;
    int8_t *kd;

    int32_t ek1;
    int32_t i_sum;
    int32_t i_max;
    int32_t i_min;
} pid_pos_t;

typedef struct {
    float kp;
    float ki;
    float kd;

    float ek1;
    float i_sum;
    float i_max;
    float i_min;
    uint8_t initialized;
} pid_pos_float_t;

extern int32_t PIDInc(PID_IncType_t *pid, int32_t aims, int32_t input);
extern int32_t PIDPos(pid_pos_t *pid, int32_t aims, int32_t input);
extern float PIDPosFloat(pid_pos_float_t *pid, float aims, float input, float dt_sec);
extern float PIDPosFloatError(pid_pos_float_t *pid, float error, float dt_sec);
extern void PIDPosFloatReset(pid_pos_float_t *pid);

#define MAX(in, max)            (((in) > (max)) ? (in) : (max))
#define MIN(in, min)            (((in) < (min)) ? (in) : (min))
#define CONSTRAIN(in, min, max) MAX(min, MIN(in, max))
#define INTEGRAL_TIME           10

#endif
