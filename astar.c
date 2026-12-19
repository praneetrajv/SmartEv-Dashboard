#include "common.h"
#include <stdio.h>

char grid[GRID_ROWS][GRID_COLS + 1];
static int route_row = 0;
static int route_col = 0;
static int route_steps = 15;
static bool gps_header_written = false;

void route_task(vehicle_t *v)
{
    if ((v->warnings & W_ROUTE_REPLAN) != 0U) {
        v->warnings &= ~W_ROUTE_REPLAN;
        logf_t(v, "A* replanned from (%d,%d), %d cells remaining\n",
               route_row, route_col, route_steps);
        if (v->state != ST_STOPPED && v->speed_kmh > 0.1f) {
            route_row++;
        }
        return;
    }

    if (v->t == 0U) {
        logf_t(v, "A* initial route planned (%d cells)\n", route_steps);
    }
}

void gps_task(vehicle_t *v)
{
    FILE *fp = fopen("gps.csv", gps_header_written ? "a" : "w");
    if (!fp) return;

    if (!gps_header_written) {
        fputs("time,row,column,latitude,longitude\n", fp);
        gps_header_written = true;
    }

    double lat = 12.934000 + (route_row * 0.0005);
    double lon = 77.534000 + (route_col * 0.0005);
    fprintf(fp, "%u,%d,%d,%.6f,%.6f\n", v->t, route_row, route_col, lat, lon);
    fclose(fp);
}
