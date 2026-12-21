/*
 * telemetry.c - live data feed for a visual dashboard (e.g. Node-RED)
 * Owner: Person A
 *
 * With -u, every tick the snapshot (the same one the live text dashboard
 * draws) is sent as one line of JSON over UDP to 127.0.0.1:5006:
 *
 *   {"t":20,"speed":67.6,"target":0.0,"duty":0.0,"soc":69.29,
 *    "state":"BRAKE","reason":"obstacle","accel":0,"brake":1,
 *    "music":"muted","fan":0,"coolant":70,"battery":35,"ttc":1.82,
 *    "row":0,"col":4,"warnings":"OBSTACLE",
 *    "map":["....C***",".####..*",...]}
 *
 * "map" is the 8x8 route map, one string per row (same as the live text
 * dashboard): C car, G goal, # blocked, * route still ahead, . free.
 *
 * UDP is fire-and-forget: if nothing is listening the datagram is simply
 * lost, so the drive never waits for or depends on the dashboard.
 */
#define _POSIX_C_SOURCE 200809L
#include "common.h"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

static int                g_fd = -1;
static struct sockaddr_in g_addr;

bool telemetry_open(void)
{
    g_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_fd < 0) {
        perror("telemetry: socket");
        return false;
    }
    memset(&g_addr, 0, sizeof g_addr);
    g_addr.sin_family = AF_INET;
    g_addr.sin_port   = htons(TELEMETRY_PORT);
    inet_pton(AF_INET, TELEMETRY_ADDR, &g_addr.sin_addr);
    return true;
}

void telemetry_task(vehicle_t *v)
{
    if (g_fd < 0)
        return;

    snapshot_t s = snapshot_take(v);
    char warn[160], json[768];
    int n = snprintf(json, sizeof json,
        "{\"t\":%u,\"speed\":%.1f,\"target\":%.1f,\"duty\":%.1f,\"soc\":%.2f,"
        "\"state\":\"%s\",\"reason\":\"%s\",\"accel\":%d,\"brake\":%d,"
        "\"music\":\"%s\",\"fan\":%d,\"coolant\":%d,\"battery\":%d,\"ttc\":%.2f,"
        "\"row\":%d,\"col\":%d,\"warnings\":\"%s\",\"map\":[",
        (unsigned)s.t, s.speed_kmh, s.target_kmh, s.duty_pct, s.soc_pct,
        state_name(s.state), reason_name(s.reason), s.accelerating, s.braking,
        !s.media_on ? "off" : (s.media_muted ? "muted" : "on"), s.fan_on,
        s.coolant_c, s.batt_c, s.ttc_s, s.cell.row, s.cell.col,
        warning_names(s.warnings, warn, sizeof warn));
    for (int r = 0; r < GRID_ROWS && n > 0 && (size_t)n < sizeof json; r++) {
        char row[GRID_COLS + 1];
        for (int c = 0; c < GRID_COLS; c++)
            row[c] = map_cell(v, r, c);
        row[GRID_COLS] = '\0';
        n += snprintf(json + n, sizeof json - (size_t)n, "%s\"%s\"", r ? "," : "", row);
    }
    if (n > 0 && (size_t)n < sizeof json)
        n += snprintf(json + n, sizeof json - (size_t)n, "]}\n");
    if (n < 0 || (size_t)n >= sizeof json)
        return;                                   /* cannot happen with these fields */

    /* best effort: a missing listener must never affect the drive */
    (void)sendto(g_fd, json, (size_t)n, 0, (struct sockaddr *)&g_addr, sizeof g_addr);
}

void telemetry_close(void)
{
    if (g_fd >= 0)
        close(g_fd);
    g_fd = -1;
}
