#include "common.h"
#include <stdio.h>

static void print_warnings(warn_flags_t w)
{
    if (w == 0u) {
        printf("NONE");
        return;
    }
    bool first = true;
    const struct { warn_flags_t mask; const char *label; } table[] = {
        { W_OVERSPEED,    "OVERSPEED"    },
        { W_LOW_BATT,     "LOW_BATT"     },
        { W_OBSTACLE,     "OBSTACLE"     },
        { W_V2V_BRAKE,    "V2V_BRAKE"    },
        { W_COOLANT_HOT,  "COOLANT_HOT"  },
        { W_BATT_FAULT,   "BATT_FAULT"   },
        { W_CAN_ATTACK,   "CAN_ATTACK"   },
        { W_CAN_FLOOD,    "CAN_FLOOD"    },
        { W_ROUTE_REPLAN, "ROUTE_REPLAN" },
    };
    for (size_t i = 0; i < sizeof(table) / sizeof(table[0]); i++) {
        if ((w & table[i].mask) != 0u) {
            printf("%s%s", first ? "" : "|", table[i].label);
            first = false;
        }
    }
}

void dashboard_task(vehicle_t *v)
{
    if ((v->t % DASH_PERIOD_S) != 0) return;

    const char *media_str = !v->media_on ? "OFF" : (v->media_muted ? "MUTED" : "ON");
    printf("[DASH t=%2us] speed=%5.1f km/h | pwm=%5.1f%% | soc=%6.2f%% | state=%-7s | media=%-5s | warn=",
           v->t, v->speed_kmh, v->duty_pct, v->soc_pct, state_name(v->state), media_str);
    print_warnings(v->warnings);
    printf(" (arb=%s)\n", reason_name(v->reason));
    fflush(stdout);
}
