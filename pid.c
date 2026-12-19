#include "common.h"

static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void pid_task(vehicle_t *v)
{
    float dt = (float)TICK_S;

    if (v->state == ST_STOPPED) {
        v->duty_pct = DUTY_MIN;
        v->pid_integral = 0.0f;
        v->pid_prev_err = 0.0f;
        v->speed_kmh = 0.0f;
        return;
    }

    if (v->state == ST_BRAKE) {
        float prev_speed = v->speed_kmh;
        float next_speed = prev_speed - BRAKE_DECEL_KMH;
        if (next_speed < 0.0f) next_speed = 0.0f;

        v->duty_pct = DUTY_MIN;
        v->pid_integral = 0.0f;
        v->pid_prev_err = 0.0f;
        v->speed_kmh = next_speed;

        if (prev_speed > next_speed) {
            battery_regen(v, prev_speed - next_speed);
        }
        logf_t(v, "BRAKE active: speed %.1f -> %.1f km/h, soc=%.2f%%",
               prev_speed, v->speed_kmh, v->soc_pct);
        return;
    }

    float err = v->target_kmh - v->speed_kmh;
    v->pid_integral = clampf(v->pid_integral + err * dt, -100.0f, 100.0f);
    float deriv = (err - v->pid_prev_err) / dt;
    v->pid_prev_err = err;

    float raw_duty = PID_KP * err + PID_KI * v->pid_integral + PID_KD * deriv;
    v->duty_pct = clampf(raw_duty, DUTY_MIN, DUTY_MAX);

    float dv = K_ACCEL * v->duty_pct - K_DRAG * v->speed_kmh;
    v->speed_kmh += dv * dt;
    if (v->speed_kmh < 0.0f) v->speed_kmh = 0.0f;
}
