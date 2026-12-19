/*
 * battery.c - state of charge by coulomb counting (Mission 2)
 * Owner: Person B
 *
 * Every tick the motor is driving (duty > 0) the pack supplies 100 A
 * for 10 s:  100 A * 10 s / 3600 = 0.2778 Ah  =  0.5556 % of 50 Ah.
 * No drain while braking or stopped (motor off).
 * Below 20 % the low-battery warning is set; arbitration then caps
 * the speed at 30 km/h from the next tick.
 * Regeneration (Mission 3): +0.02 % per km/h lost while braking, max 100 %.
 */
#include "common.h"

#define DRAIN_PCT_PER_TICK \
    (BATT_DRIVE_CURRENT_A * BATT_SECONDS_PER_TICK / 3600.0f / BATT_CAPACITY_AH * 100.0f)

void battery_regen(vehicle_t *v, float kmh_lost)
{
    if (kmh_lost <= 0.0f)
        return;
    v->soc_pct += kmh_lost * REGEN_PCT_PER_KMH;
    if (v->soc_pct > 100.0f)
        v->soc_pct = 100.0f;
}

void battery_task(vehicle_t *v)
{
    if (v->duty_pct > 0.0f) {
        v->soc_pct -= DRAIN_PCT_PER_TICK;
        if (v->soc_pct < 0.0f)
            v->soc_pct = 0.0f;
    }

    bool low = (v->soc_pct < SOC_LOW_PCT);
    bool was_low = (v->warnings & W_LOW_BATT) != 0;
    if (low && !was_low) {
        v->warnings |= W_LOW_BATT;
        logf_t(v, "BATT charge %.2f %% < %.0f %% -> limit %.0f km/h\n",
               v->soc_pct, SOC_LOW_PCT, LOW_BATT_SPEED_KMH);
    } else if (!low && was_low) {
        v->warnings &= (warn_flags_t)~W_LOW_BATT;
        logf_t(v, "BATT charge %.2f %% back above %.0f %%\n", v->soc_pct, SOC_LOW_PCT);
    }
}
