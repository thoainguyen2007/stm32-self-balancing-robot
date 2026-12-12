#include "pid.h"

static float PID_Clamp(float value, float lo, float hi)
{
    if (value < lo) return lo;
    if (value > hi) return hi;
    return value;
}

/* Lõi tính toán chung: error và d_error đã được tính sẵn */
static float PID_Step(PID_t *pid, float error, float d_error, float dt)
{
    float p = pid->kp * error;
    float d = pid->kd * d_error;

    /* Lớp 1: kẹp khâu I */
    float i_next = PID_Clamp(pid->i_term + pid->ki * error * dt,
                             -pid->i_limit, pid->i_limit);

    float out = p + i_next + d;

    /* Lớp 2: đang bão hòa mà sai số còn đẩy tiếp -> không tích thêm */
    if (out > pid->out_max)
    {
        out = pid->out_max;
        if (error > 0.0f)
            i_next = pid->i_term;
    }
    else if (out < pid->out_min)
    {
        out = pid->out_min;
        if (error < 0.0f)
            i_next = pid->i_term;
    }

    pid->i_term   = i_next;
    pid->last_out = out;

    return out;
}

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max, float i_limit)
{
    if (pid == NULL)
        return;

    if (out_min > out_max)
    {
        float tmp = out_min;
        out_min = out_max;
        out_max = tmp;
    }

    if (i_limit < 0.0f)
        i_limit = -i_limit;

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->i_limit = i_limit;

    PID_Reset(pid);
}

void PID_SetTunings(PID_t *pid, float kp, float ki, float kd)
{
    if (pid == NULL)
        return;

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    if (ki == 0.0f)
        pid->i_term = 0.0f;
}

float PID_Compute(PID_t *pid, float setpoint, float measured, float dt)
{
    if (pid == NULL)
        return 0.0f;

    if (dt <= 0.0f)
        return pid->last_out;

    float error = setpoint - measured;
    float d_error = 0.0f;

    if (pid->has_prev)
        d_error = -(measured - pid->prev_measured) / dt;

    pid->prev_measured = measured;
    pid->has_prev = 1;

    return PID_Step(pid, error, d_error, dt);
}

float PID_ComputeWithRate(PID_t *pid, float setpoint, float measured,
                          float error_rate, float dt)
{
    if (pid == NULL)
        return 0.0f;

    if (dt <= 0.0f)
        return pid->last_out;

    return PID_Step(pid, setpoint - measured, error_rate, dt);
}

void PID_Reset(PID_t *pid)
{
    if (pid == NULL)
        return;

    pid->i_term = 0.0f;
    pid->prev_measured = 0.0f;
    pid->last_out = 0.0f;
    pid->has_prev = 0;
}
