#include "common.h"
#include <stdio.h>
#include <stdlib.h>

char grid[GRID_ROWS][GRID_COLS + 1] = {
    "........",
    ".####...",
    "....#...",
    "..#.#.#.",
    "..#...#.",
    "..####..",
    "......#.",
    "...#...."
};

typedef struct {
    int8_t r, c;
    int    g, f;
    int    parent;
    bool   closed;
    bool   open;
} node_t;

static int manhattan(int r1, int c1, int r2, int c2)
{
    return abs(r1 - r2) + abs(c1 - c2);
}

static bool is_walkable(int r, int c)
{
    if (r < 0 || r >= GRID_ROWS || c < 0 || c >= GRID_COLS) return false;
    return grid[r][c] != '#';
}

bool astar_plan(cell_t start, cell_t goal, route_t *out)
{
    const int total = GRID_ROWS * GRID_COLS;
    node_t nodes[MAX_PATH];

    for (int i = 0; i < total; i++) {
        nodes[i].r = (int8_t)(i / GRID_COLS);
        nodes[i].c = (int8_t)(i % GRID_COLS);
        nodes[i].g = 1e9;
        nodes[i].f = 1e9;
        nodes[i].parent = -1;
        nodes[i].closed = false;
        nodes[i].open = false;
    }

    if (!is_walkable(start.row, start.col) || !is_walkable(goal.row, goal.col)) {
        return false;
    }

    int start_idx = start.row * GRID_COLS + start.col;
    int goal_idx  = goal.row * GRID_COLS + goal.col;

    nodes[start_idx].g = 0;
    nodes[start_idx].f = manhattan(start.row, start.col, goal.row, goal.col);
    nodes[start_idx].open = true;

    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    int found = -1;
    while (true) {
        int curr = -1;
        int best_f = 1e9;
        for (int i = 0; i < total; i++) {
            if (nodes[i].open && !nodes[i].closed && nodes[i].f < best_f) {
                best_f = nodes[i].f;
                curr = i;
            }
        }
        if (curr < 0) break;
        if (curr == goal_idx) {
            found = curr;
            break;
        }

        nodes[curr].open = false;
        nodes[curr].closed = true;

        for (int d = 0; d < 4; d++) {
            int nr = nodes[curr].r + dr[d];
            int nc = nodes[curr].c + dc[d];
            if (!is_walkable(nr, nc)) continue;

            int ni = nr * GRID_COLS + nc;
            if (nodes[ni].closed) continue;

            int tent_g = nodes[curr].g + 1;
            if (tent_g < nodes[ni].g) {
                nodes[ni].parent = curr;
                nodes[ni].g = tent_g;
                nodes[ni].f = tent_g + manhattan(nr, nc, goal.row, goal.col);
                nodes[ni].open = true;
            }
        }
    }

    if (found < 0) return false;

    cell_t rev[MAX_PATH];
    int count = 0;
    for (int cur = found; cur != -1 && count < MAX_PATH; cur = nodes[cur].parent) {
        rev[count].row = nodes[cur].r;
        rev[count].col = nodes[cur].c;
        count++;
    }

    out->len = (uint8_t)count;
    out->idx = 0;
    for (int i = 0; i < count; i++) {
        out->cells[i] = rev[count - 1 - i];
    }
    return true;
}

void route_task(vehicle_t *v)
{
    cell_t goal = { GOAL_ROW, GOAL_COL };

    if (v->route.len == 0) {
        cell_t start = { START_ROW, START_COL };
        if (astar_plan(start, goal, &v->route)) {
            logf_t(v, "A* initial route planned (%u cells)", v->route.len);
        }
    }

    if ((v->warnings & W_ROUTE_REPLAN) != 0u) {
        cell_t curr = (v->route.len > 0) ? v->route.cells[v->route.idx]
                                         : (cell_t){ START_ROW, START_COL };
        route_t next_route;
        if (astar_plan(curr, goal, &next_route)) {
            v->route = next_route;
            logf_t(v, "A* replanned from (%d,%d), %u cells remaining",
                   curr.row, curr.col, v->route.len);
        }
        v->warnings &= (warn_flags_t)~W_ROUTE_REPLAN;
    }

    if (v->state == ST_STOPPED || v->speed_kmh <= 0.1f) {
        return;
    }

    if (v->t > 0 && (v->t % MOVE_PERIOD_S) == 0 && v->t != v->last_move_t) {
        if ((v->route.idx + 1u) < v->route.len) {
            v->route.idx++;
            v->last_move_t = v->t;
        }
    }
}

void gps_task(vehicle_t *v)
{
    if ((v->t % GPS_PERIOD_S) != 0) return;

    static bool header_written = false;
    FILE *fp = fopen("gps.csv", header_written ? "a" : "w");
    if (!fp) return;

    if (!header_written) {
        fprintf(fp, "time,row,column,latitude,longitude\n");
        header_written = true;
    }

    cell_t pos = (v->route.len > 0) ? v->route.cells[v->route.idx]
                                    : (cell_t){ START_ROW, START_COL };
    double lat = LAT_BASE + LATLON_STEP * (double)pos.row;
    double lon = LON_BASE + LATLON_STEP * (double)pos.col;

    fprintf(fp, "%u,%d,%d,%.6f,%.6f\n", v->t, pos.row, pos.col, lat, lon);
    fclose(fp);
}
