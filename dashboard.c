/*
 * dashboard.c - status line every 5 s (Mission 1)
 * Owner: Person B
 * Shows speed, PWM duty, battery charge, state (and why), media, warnings.
 */
#include "common.h"
#include <stdio.h>
#include <string.h>

static const struct {
    warn_flags_t bit;
    const char  *name;
} warn_names[] = {
    { W_OVERSPEED,    "OVERSPEED"  },
    { W_LOW_BATT,     "LOW_BATT"   },
    { W_OBSTACLE,     "OBSTACLE"   },
    { W_V2V_BRAKE,    "V2V_BRAKE"  },
    { W_COOLANT_HOT,  "FAN"        },
    { W_BATT_FAULT,   "BATT_FAULT" },
    { W_CAN_ATTACK,   "CAN_ATTACK" },
    { W_CAN_FLOOD,    "CAN_FLOOD"  },
    { W_ROUTE_REPLAN, "REPLAN"     },
    { W_SENSOR_STALE, "SENSOR_STALE" },
    { W_SENSOR_LOST,  "SENSOR_LOST"  },
    { W_SENSOR_DISAGREE, "SENSOR_DISAGREE" },
};

/* Comma-separated names of the set warning bits, or "none". */
const char *warning_names(warn_flags_t w, char *buf, size_t len)
{
    size_t pos = 0;
    buf[0] = '\0';
    for (size_t i = 0; i < sizeof warn_names / sizeof warn_names[0]; i++) {
        if ((w & warn_names[i].bit) && pos < len)
            pos += (size_t)snprintf(buf + pos, len - pos, "%s%s",
                                    pos ? "," : "", warn_names[i].name);
    }
    return pos ? buf : "none";
}

static const char *media_text(const vehicle_t *v)
{
    if (!v->media_on)
        return "off";
    return v->media_muted ? "muted" : "on";
}

void dashboard_task(vehicle_t *v)
{
    char warn[160];

    logf_t(v, "DASH speed %5.1f km/h | duty %5.1f %% | charge %6.2f %% | "
              "%-7s (%s) | media %-5s | warnings: %s\n",
           v->speed_kmh, v->duty_pct, v->soc_pct, state_name(v->state),
           reason_name(v->reason), media_text(v), warning_names(v->warnings, warn, sizeof warn));
}
