#include "common.h"

void battery_regen(vehicle_t *v, float kmh_lost)
{
    if (kmh_lost <= 0.0f) return;
    float gain = kmh_lost * REGEN_PCT_PER_KMH;
    v->soc_pct += gain;
    if (v->soc_pct > 100.0f) {
        v->soc_pct = 100.0f;
    }
}

void battery_task(vehicle_t *v)
{
    if (v->state == ST_STOPPED || v->state == ST_BRAKE) {
        return;
    }

    float drained_ah = BATT_DRIVE_CURRENT_A * (BATT_SECONDS_PER_TICK / 3600.0f);
    float drained_pct = (drained_ah / BATT_CAPACITY_AH) * 100.0f;

    v->soc_pct -= drained_pct;
    if (v->soc_pct < 0.0f) {
        v->soc_pct = 0.0f;
    }
}
