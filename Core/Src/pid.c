/* ============ pid.c ============ */
#include "pid.h"
#include <math.h>
#define PID_DB  0.05f      /* 误差死区：±0.05 rps 内不再积分 */

void PID_Init(PID_t *p, float kp, float ki, float kd, float out_min, float out_max)
{
    p->kp = kp; p->ki = ki; p->kd = kd;
    p->out_min = out_min;//限位 控制电机的函数只接受0~1000的duty
    p->out_max = out_max;
    p->i_max = (ki > 0.001f) ? (out_max / ki) : 0.0f;   /* 积分限幅 = 满输出/ki   ki>0.00f是防除零机制*/
    PID_Reset(p);//初始化后清空运动状态
}

void PID_Reset(PID_t *p)
{
    p->err = p->fdb = p->fdb_last = 0.0f;
    p->integral = 0.0f;
    p->out = 0.0f;
    p->inited = 0;
}

void PID_Preset(PID_t *p, float out)
{
    if (out < p->out_min) out = p->out_min;
    if (out > p->out_max) out = p->out_max;
    p->integral = (p->ki > 0.001f) ? (out / p->ki) : 0.0f;
    p->out      = out;
    p->inited   = 0;
}

float PID_Calc(PID_t *p, float set, float fdb, float dt)
{
    float d;

    if (!p->inited) { p->fdb_last = fdb; p->inited = 1; }
    p->fdb = fdb;
    p->err = set - fdb;

    /* ① 比例 */
    p->out = p->kp * p->err;

    /* ② 积分：输出已饱和且误差还在往饱和方向推时不累积（抗积分饱和） */
    if (p->ki > 0.001f) {
        /* 误差在死区内说明已经"够准了"，只是量化噪声，别让积分跟着乱跑 */
        if (fabsf(p->err) > PID_DB) {
            if (!((p->out >= p->out_max && p->err > 0.0f) ||
                  (p->out <= p->out_min && p->err < 0.0f))) {
                p->integral += p->err * dt;
            }
        }
        if (p->integral >  p->i_max) p->integral =  p->i_max;
        if (p->integral < -p->i_max) p->integral = -p->i_max;
        p->out += p->ki * p->integral;
    }

    /* ③ 微分：对「测量值」求导，设定值阶跃时不会产生冲击 */
    d = (fdb - p->fdb_last) / dt;
    p->out -= p->kd * d;
    p->fdb_last = fdb;

    /* ④ 输出限幅 */
    if (p->out > p->out_max) p->out = p->out_max;
    if (p->out < p->out_min) p->out = p->out_min;

    return p->out;
}