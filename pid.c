#include "common.h"

#ifndef PID_KP
#define PID_KP 2.0f
#endif
#ifndef PID_KI
#define PID_KI 0.3f
#endif
#ifndef PID_KD
#define PID_KD 0.5f
#endif

#define PID_INT_MAX        40.0f
#define K_ACCEL_MAX_KMH    8.0f
#define BRAKE_DECEL_KMH    20.0f
#define LOW_BATT_CAP_KMH   30.0f
#define LOW_BATT_BRAKE_KMH 10.0f

void pid_task(vehicle_t *v)
{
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
        if (next_speed <= 0.0f) {
            next_speed = 0.0f;
            v->state = ST_STOPPED;
        }
        v->duty_pct = DUTY_MIN;
        v->pid_integral = 0.0f;
        v->pid_prev_err = 0.0f;
        v->speed_kmh = next_speed;
        if (prev_speed > next_speed) {
            battery_regen(v, prev_speed - next_speed);
        }
        return;
    }

    bool low_batt = (v->reason == REASON_LOW_BATT) || ((v->warnings & W_LOW_BATT) != 0U);
    float target = low_batt ? LOW_BATT_CAP_KMH : v->target_kmh;

    if (low_batt && v->speed_kmh > target + 1.0f) {
        float prev_speed = v->speed_kmh;
        float next_speed = prev_speed - LOW_BATT_BRAKE_KMH;
        if (next_speed < target) {
            next_speed = target;
        }
        v->duty_pct = DUTY_MIN;
        v->pid_integral = 0.0f;
        v->pid_prev_err = 0.0f;
        v->speed_kmh = next_speed;
        if (prev_speed > next_speed) {
            battery_regen(v, prev_speed - next_speed);
        }
    } else {
        float err = target - v->speed_kmh;
        if ((err > 0.0f && v->pid_integral < 0.0f) || (err < 0.0f && v->pid_integral > 0.0f)) {
            v->pid_integral *= 0.5f;
        }
        v->pid_integral += err;
        if (v->pid_integral > PID_INT_MAX) v->pid_integral = PID_INT_MAX;
        if (v->pid_integral < -PID_INT_MAX) v->pid_integral = -PID_INT_MAX;

        float deriv = err - v->pid_prev_err;
        v->pid_prev_err = err;

        float out = PID_KP * err + PID_KI * v->pid_integral + PID_KD * deriv;
        if (out < DUTY_MIN) out = DUTY_MIN;
        if (out > 100.0f) out = 100.0f;
        v->duty_pct = out;

        float delta = err * 0.12f;
        if (delta > K_ACCEL_MAX_KMH) delta = K_ACCEL_MAX_KMH;
        if (delta < -BRAKE_DECEL_KMH) delta = -BRAKE_DECEL_KMH;

        v->speed_kmh += delta;
        if (v->speed_kmh < 0.0f) v->speed_kmh = 0.0f;
        if (low_batt && v->speed_kmh > LOW_BATT_CAP_KMH) {
            v->speed_kmh = LOW_BATT_CAP_KMH;
        }
    }

    if (v->speed_kmh > 80.0f) {
        v->warnings |= W_OVERSPEED;
    } else {
        v->warnings &= ~W_OVERSPEED;
    }
}
