/*
 * pid.c - speed control and the vehicle model (Mission 2)
 * Owner: Person B
 *
 * Each tick:
 *   - target is 0, or more than BRAKE_MARGIN_KMH too fast -> motor off,
 *     brake by up to BRAKE_DECEL_KMH, recover energy for every km/h lost
 *     (Mission 3). A zero target always brakes to exactly 0;
 *   - otherwise PID computes PWM duty 0..100 % and the model updates
 *     speed: v += K_ACCEL * duty - K_DRAG * v.
 * PID details: derivative on measured speed (no kick when the target
 * changes), integral frozen while the output is saturated (anti-windup),
 * and a model-based speed limiter so the car never passes its target
 * (the 30 km/h low-battery cap and the 20 km/h V2V limit hold exactly).
 */
#include "common.h"

static float clamp_f(float x, float lo, float hi)
{
    return (x < lo) ? lo : (x > hi) ? hi : x;
}

static void brake(vehicle_t *v)
{
    float lost = clamp_f(v->speed_kmh - v->target_kmh, 0.0f, BRAKE_DECEL_KMH);
    v->speed_kmh   -= lost;
    v->duty_pct     = DUTY_MIN;
    v->braking      = lost > 0.0f;
    v->pid_integral = 0.0f;              /* start fresh when we accelerate again */
    battery_regen(v, lost);
}

static void drive(vehicle_t *v)
{
    float err   = v->target_kmh - v->speed_kmh;
    float deriv = -(v->speed_kmh - v->pid_prev_speed);
    v->braking  = false;

    /* speed limiter: never command more duty than would take the car past
     * the target this tick (from the model), so a limit is never exceeded */
    float duty_hi = clamp_f((err + K_DRAG * v->speed_kmh) / K_ACCEL, DUTY_MIN, DUTY_MAX);

    /* anti-windup: integrate only if that does not push further into a limit */
    float out = PID_KP * err + PID_KI * (v->pid_integral + err) + PID_KD * deriv;
    bool saturated_high = (out > duty_hi && err > 0.0f);
    bool saturated_low  = (out < DUTY_MIN && err < 0.0f);
    if (!saturated_high && !saturated_low)
        v->pid_integral += err;

    v->duty_pct = clamp_f(PID_KP * err + PID_KI * v->pid_integral + PID_KD * deriv,
                          DUTY_MIN, duty_hi);
    v->speed_kmh += K_ACCEL * v->duty_pct - K_DRAG * v->speed_kmh;
    if (v->speed_kmh < 0.0f)
        v->speed_kmh = 0.0f;
}

void pid_task(vehicle_t *v)
{
    float speed_before = v->speed_kmh;

    if (v->target_kmh <= 0.0f || v->speed_kmh > v->target_kmh + BRAKE_MARGIN_KMH)
        brake(v);
    else
        drive(v);

    v->pid_prev_speed = speed_before;

    if (v->speed_kmh > OVERSPEED_KMH)
        v->warnings |= W_OVERSPEED;
    else
        v->warnings &= (warn_flags_t)~W_OVERSPEED;
}
