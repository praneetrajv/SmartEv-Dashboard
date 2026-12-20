/*
 * state.c - decides the target speed and vehicle state every tick
 * Owner: Person B
 *
 * Rules are checked in priority order; the first that applies wins.
 * The brief's five rules, plus the bonus safety rules marked *:
 *   1. battery fault      -> target 0,  BRAKE until stopped, then STOPPED
 *   2. *sensors lost      -> target 0,  BRAKE until stopped, then STOPPED
 *   3. obstacle           -> target 0,  BRAKE until stopped, then STOPPED
 *   4. V2V warning        -> target min(driver, 20 km/h), SLOW
 *   5. *sensors stale     -> target min(driver, 20 km/h), SLOW
 *   6. *sensors disagree  -> target min(driver, 30 km/h), SLOW
 *   7. low battery        -> target min(driver, 30 km/h), SLOW
 *   8. driver request     -> target = driver, CRUISE (STOPPED if request is 0)
 * Music is muted while the state is BRAKE.
 */
#include "common.h"

const char *state_name(veh_state_t s)
{
    switch (s) {
    case ST_CRUISE:  return "CRUISE";
    case ST_SLOW:    return "SLOW";
    case ST_BRAKE:   return "BRAKE";
    case ST_STOPPED: return "STOPPED";
    }
    return "?";
}

const char *reason_name(arb_reason_t r)
{
    switch (r) {
    case REASON_DRIVER:     return "driver";
    case REASON_LOW_BATT:   return "low battery";
    case REASON_V2V:        return "V2V";
    case REASON_OBSTACLE:   return "obstacle";
    case REASON_BATT_FAULT: return "battery fault";
    case REASON_SENSOR_DISAGREE: return "sensors disagree";
    case REASON_SENSOR_STALE:    return "sensors stale";
    case REASON_SENSOR_LOST:     return "sensors lost";
    }
    return "?";
}

static float min_f(float a, float b) { return (a < b) ? a : b; }

/* State for a "stop the car" rule: still moving -> BRAKE, else STOPPED. */
static veh_state_t stop_state(const vehicle_t *v)
{
    return (v->speed_kmh > STOPPED_EPS_KMH) ? ST_BRAKE : ST_STOPPED;
}

void state_arbitrate(vehicle_t *v)
{
    float        target;
    veh_state_t  state;
    arb_reason_t reason;

    if (v->warnings & W_BATT_FAULT) {
        target = 0.0f;
        state  = stop_state(v);
        reason = REASON_BATT_FAULT;
    } else if (v->warnings & W_SENSOR_LOST) {
        target = 0.0f;
        state  = stop_state(v);
        reason = REASON_SENSOR_LOST;
    } else if (v->warnings & W_OBSTACLE) {
        target = 0.0f;
        state  = stop_state(v);
        reason = REASON_OBSTACLE;
    } else if (v->warnings & W_V2V_BRAKE) {
        target = min_f(v->driver_req_kmh, V2V_SPEED_KMH);
        state  = ST_SLOW;
        reason = REASON_V2V;
    } else if (v->warnings & W_SENSOR_STALE) {
        target = min_f(v->driver_req_kmh, STALE_SPEED_KMH);
        state  = ST_SLOW;
        reason = REASON_SENSOR_STALE;
    } else if (v->warnings & W_SENSOR_DISAGREE) {
        target = min_f(v->driver_req_kmh, DISAGREE_SPEED_KMH);
        state  = ST_SLOW;
        reason = REASON_SENSOR_DISAGREE;
    } else if (v->warnings & W_LOW_BATT) {
        target = min_f(v->driver_req_kmh, LOW_BATT_SPEED_KMH);
        state  = ST_SLOW;
        reason = REASON_LOW_BATT;
    } else {
        target = v->driver_req_kmh;
        state  = (target > 0.0f) ? ST_CRUISE : stop_state(v);
        reason = REASON_DRIVER;
    }

    if (state != v->state || reason != v->reason)
        logf_t(v, "STATE %s -> %s (%s), target %.0f km/h\n",
               state_name(v->state), state_name(state), reason_name(reason), target);

    v->target_kmh  = target;
    v->state       = state;
    v->reason      = reason;
    v->media_muted = (state == ST_BRAKE);
}
