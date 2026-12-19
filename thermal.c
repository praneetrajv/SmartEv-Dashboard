/*
 * thermal.c - fan control, battery over-temperature, fault clear (Mission 6)
 * Owner: Person A
 *
 * Fan uses hysteresis: ON at >= 90 C, OFF at <= 80 C, otherwise keep state.
 *   45 s: coolant 95 -> fan ON.   50 s: coolant 78 -> fan OFF.
 * Battery > 60 C -> W_BATT_FAULT (arbitration stops the car), store P0A7E.
 *   The fault LATCHES: it stays until a clear is accepted.
 * A clear is accepted only when battery <= 60 C.
 *   60 s: battery 65 C -> refused.   65 s: battery 40 C -> accepted, resume.
 */
#include "common.h"

void thermal_task(vehicle_t *v)
{
    /* fan hysteresis */
    if (!v->fan_on && v->coolant_c >= FAN_ON_C) {
        v->fan_on = true;
        v->warnings |= W_COOLANT_HOT;
        logf_t(v, "HEAT coolant %d C >= %d -> fan ON\n", v->coolant_c, FAN_ON_C);
    } else if (v->fan_on && v->coolant_c <= FAN_OFF_C) {
        v->fan_on = false;
        v->warnings &= (warn_flags_t)~W_COOLANT_HOT;
        logf_t(v, "HEAT coolant %d C <= %d -> fan OFF\n", v->coolant_c, FAN_OFF_C);
    }

    /* battery over-temperature */
    if (v->batt_c > BATT_FAULT_C && !(v->warnings & W_BATT_FAULT)) {
        v->warnings |= W_BATT_FAULT;
        dtc_add(&v->dtcs, DTC_BATT_OVERTEMP, (uint8_t)v->t);
        logf_t(v, "HEAT battery %d C > %d -> STOP, stored %s\n",
               v->batt_c, BATT_FAULT_C, DTC_BATT_OVERTEMP);
    }

    /* fault clear request (from 0x150 or OBD mode 04) */
    if (v->fault_clear_req) {
        v->fault_clear_req = false;
        if (v->dtcs == NULL && !(v->warnings & W_BATT_FAULT)) {
            logf_t(v, "DTC  clear requested: nothing stored\n");
        } else if (v->batt_c > BATT_FAULT_C) {
            logf_t(v, "DTC  clear REFUSED: battery %d C > %d C\n",
                   v->batt_c, BATT_FAULT_C);
        } else {
            dtc_clear(&v->dtcs);
            v->warnings &= (warn_flags_t)~W_BATT_FAULT;
            logf_t(v, "DTC  cleared (battery %d C) -> resume driving\n", v->batt_c);
        }
    }
}
