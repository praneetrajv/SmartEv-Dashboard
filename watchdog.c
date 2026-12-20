/*
 * watchdog.c - sensor watchdog (bonus safety feature)
 * Owner: Person A
 *
 * Every valid CAN frame refreshes v->last_frame_t (controller.c). The
 * sensors normally send temperatures every second, so silence means the
 * sensor network has failed and the car is driving blind.
 *
 *   silent for >= 2 s  -> SENSOR_STALE: slow down, cap at 20 km/h
 *   silent for >= 4 s  -> SENSOR_LOST:  brake to a stop
 *   frames come back   -> both cleared, normal driving resumes
 *
 * Fail-safe principle: when the controller cannot trust its inputs it
 * must move the car towards the safest state, not keep going as before.
 */
#include "common.h"

void watchdog_task(vehicle_t *v)
{
    uint32_t silent = v->t - v->last_frame_t;
    bool lost  = silent >= WATCHDOG_LOST_S;
    bool stale = !lost && silent >= WATCHDOG_STALE_S;

    bool was_stale = (v->warnings & W_SENSOR_STALE) != 0;
    bool was_lost  = (v->warnings & W_SENSOR_LOST)  != 0;

    if (lost && !was_lost)
        logf_t(v, "WDOG no sensor frame for %u s -> sensors LOST, stopping\n",
               (unsigned)silent);
    else if (stale && !was_stale)
        logf_t(v, "WDOG no sensor frame for %u s -> sensors STALE, slowing to %.0f km/h\n",
               (unsigned)silent, STALE_SPEED_KMH);
    else if (!lost && !stale && (was_lost || was_stale))
        logf_t(v, "WDOG sensor frames back -> normal\n");

    v->warnings &= (warn_flags_t)~(W_SENSOR_STALE | W_SENSOR_LOST);
    if (lost)
        v->warnings |= W_SENSOR_LOST;
    else if (stale)
        v->warnings |= W_SENSOR_STALE;
}
