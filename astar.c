/*
 * astar.c - route planning, movement and GPS log (Mission 4)
 * Owner: Person B
 *
 * A* on the 8x8 grid, 4-way moves, cost 1 per move, Manhattan heuristic
 * (admissible, so the route is shortest). Ties: lowest f, then lowest h,
 * then lowest cell index, so the result is always the same.
 *   Initial route (0,0)->(7,7): 14 moves, along row 0 then down column 7.
 *   At 25 s (4,7) closes. It is the only link from the right-hand side
 *   to the bottom rows, so the new route goes back west along row 0.
 * The car moves one cell along the route every 5 s while it is moving.
 * gps.csv gets time,row,column,latitude,longitude every 5 s.
 */
#include "common.h"
#include <stdio.h>
#include <string.h>

char grid[GRID_ROWS][GRID_COLS + 1] = {
    "........",
    ".####...",
    "....#...",
    "..#.#.#.",
    "..#...#.",
    "..####..",
    "......#.",
    "...#....",
};

#define N_CELLS   (GRID_ROWS * GRID_COLS)
#define NO_PARENT (-1)

static int  idx_of(int r, int c) { return r * GRID_COLS + c; }
static int  abs_i(int x)         { return x < 0 ? -x : x; }

static bool walkable(int r, int c)
{
    return r >= 0 && r < GRID_ROWS && c >= 0 && c < GRID_COLS && grid[r][c] != '#';
}

static int manhattan(int r, int c, cell_t goal)
{
    return abs_i(r - goal.row) + abs_i(c - goal.col);
}

bool astar_plan(cell_t start, cell_t goal, route_t *out)
{
    if (!walkable(start.row, start.col) || !walkable(goal.row, goal.col))
        return false;

    int  g[N_CELLS], parent[N_CELLS];
    bool open[N_CELLS] = { false }, closed[N_CELLS] = { false };
    for (int i = 0; i < N_CELLS; i++) {
        g[i]      = N_CELLS * 2;     /* larger than any real path cost */
        parent[i] = NO_PARENT;
    }

    int s = idx_of(start.row, start.col), goal_i = idx_of(goal.row, goal.col);
    g[s] = 0;
    open[s] = true;

    static const int dr[4] = { -1, 1, 0, 0 };   /* up, down, left, right */
    static const int dc[4] = { 0, 0, -1, 1 };

    for (;;) {
        int best = -1, best_f = 0, best_h = 0;
        for (int i = 0; i < N_CELLS; i++) {
            if (!open[i])
                continue;
            int h = manhattan(i / GRID_COLS, i % GRID_COLS, goal);
            int f = g[i] + h;
            if (best < 0 || f < best_f || (f == best_f && h < best_h)) {
                best = i; best_f = f; best_h = h;
            }
        }
        if (best < 0)
            return false;                         /* open set empty: no route */
        if (best == goal_i)
            break;

        open[best] = false;
        closed[best] = true;
        int r = best / GRID_COLS, c = best % GRID_COLS;
        for (int k = 0; k < 4; k++) {
            int nr = r + dr[k], nc = c + dc[k];
            if (!walkable(nr, nc))
                continue;
            int n = idx_of(nr, nc);
            if (closed[n] || g[best] + 1 >= g[n])
                continue;
            g[n] = g[best] + 1;
            parent[n] = best;
            open[n] = true;
        }
    }

    /* walk back from goal to start, then reverse into out->cells */
    int path[N_CELLS], len = 0;
    for (int i = goal_i; i != NO_PARENT; i = parent[i])
        path[len++] = i;
    for (int k = 0; k < len; k++) {
        out->cells[k].row = (int8_t)(path[len - 1 - k] / GRID_COLS);
        out->cells[k].col = (int8_t)(path[len - 1 - k] % GRID_COLS);
    }
    out->len = (uint8_t)len;
    out->idx = 0;
    return true;
}

static void log_route(const vehicle_t *v, const char *what)
{
    char buf[N_CELLS * 6 + 1];
    size_t pos = 0;
    for (uint8_t k = 0; k < v->route.len && pos < sizeof buf; k++)
        pos += (size_t)snprintf(buf + pos, sizeof buf - pos, "(%d,%d)",
                                v->route.cells[k].row, v->route.cells[k].col);
    logf_t(v, "ROUTE %s, %u moves: %s\n", what, (unsigned)(v->route.len - 1), buf);
}

void route_task(vehicle_t *v)
{
    if (v->t == 0)
        log_route(v, "initial A*");

    if (v->replan_needed) {
        v->replan_needed = false;
        v->warnings &= (warn_flags_t)~W_ROUTE_REPLAN;
        cell_t here = v->route.cells[v->route.idx];
        cell_t goal = { GOAL_ROW, GOAL_COL };
        char what[48];
        snprintf(what, sizeof what, "replanned from (%d,%d)", here.row, here.col);
        if (astar_plan(here, goal, &v->route))
            log_route(v, what);
        else
            logf_t(v, "ROUTE no route from (%d,%d) to goal\n", here.row, here.col);
    }

    bool moving   = v->speed_kmh > STOPPED_EPS_KMH;
    bool time_up  = v->t > 0 && v->t % MOVE_PERIOD_S == 0;
    bool not_done = v->route.idx + 1 < v->route.len;
    if (moving && time_up && not_done) {
        v->route.idx++;
        v->last_move_t = v->t;
        cell_t c = v->route.cells[v->route.idx];
        logf_t(v, "ROUTE moved to (%d,%d)%s\n", c.row, c.col,
               v->route.idx + 1 == v->route.len ? " - goal reached" : "");
    }
}

void gps_task(vehicle_t *v)
{
    FILE *fp = fopen("gps.csv", v->t == 0 ? "w" : "a");
    if (fp == NULL) {
        perror("gps.csv");
        return;
    }
    if (v->t == 0)
        fputs("time,row,column,latitude,longitude\n", fp);

    cell_t c = v->route.cells[v->route.idx];
    fprintf(fp, "%u,%d,%d,%.4f,%.4f\n", (unsigned)v->t, c.row, c.col,
            LAT_BASE + LATLON_STEP * c.row, LON_BASE + LATLON_STEP * c.col);
    fclose(fp);
}
