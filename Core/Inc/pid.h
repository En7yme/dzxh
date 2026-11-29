#ifndef __PID_H
#define __PID_H
#include <stdint.h>

typedef struct {
    float kp, ki, kd;
    float err, fdb, fdb_last;
    float integral;
    float out, out_min, out_max;
    float i_max;
    uint8_t inited;
} PID_t;

void  PID_Init(PID_t *p, float kp, float ki, float kd, float out_min, float out_max);
void  PID_Preset(PID_t *p, float out);      /* 无扰切换：让积分项直接等于当前输出 */
void  PID_Reset(PID_t *p);
float PID_Calc(PID_t *p, float set, float fdb, float dt);
#endif