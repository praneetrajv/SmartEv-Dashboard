/*
 * livedash.c - live text dashboard (bonus: 3 points)
 * Owner: Person A
 *
 * With -l the panel below is redrawn in place every tick using ANSI
 * escape codes (no libraries):
 *   \033[H   cursor to top-left        \033[K   clear rest of the line
 *   \033[2J  clear screen              \033[J   clear rest of the screen
 *   \033[31m red ... \033[0m normal    \033[?25l / \033[?25h hide / show cursor
 *
 * The panel goes to stderr so stdout (the log, saved by run.sh) stays
 * clean text. Everything shown comes from one snapshot taken per tick;
 * the same snapshot can feed other outputs (e.g. a UDP telemetry feed).
 */
#include "common.h"
#include <stdio.h>
#include <string.h>

#define BAR_WIDTH      24
#define SPEED_BAR_MAX  120.0f
#define RECENT_LINES   8
#define LINE_MAX_CHARS 160

#define RED    "\033[31m"
#define GREEN  "\033[32m"
#define YELLOW "\033[33m"
#define GREY   "\033[90m"
#define BOLD   "\033[1m"
#define RESET  "\033[0m"
#define EOL    "\033[K\n"

static bool g_enabled = false;
static bool g_first   = true;
static char g_recent[RECENT_LINES][LINE_MAX_CHARS];
static int  g_recent_next = 0;                /* ring buffer write position */

snapshot_t snapshot_take(const vehicle_t *v)
{
    snapshot_t s;
    s.t            = v->t;
    s.speed_kmh    = v->speed_kmh;
    s.target_kmh   = v->target_kmh;
    s.duty_pct     = v->duty_pct;
    s.soc_pct      = v->soc_pct;
    s.ttc_s        = v->ttc_s;
    s.state        = v->state;
    s.reason       = v->reason;
    s.braking      = v->braking;
    s.accelerating = v->duty_pct > 0.0f;
    s.media_on     = v->media_on;
    s.media_muted  = v->media_muted;
    s.fan_on       = v->fan_on;
    s.coolant_c    = v->coolant_c;
    s.batt_c       = v->batt_c;
    s.warnings     = v->warnings;
    s.cell         = v->route.cells[v->route.idx];
    return s;
}

void livedash_enable(void)
{
    g_enabled = true;
}

/* Keep the last few log lines to show under the panel. */
void livedash_note(const char *line)
{
    snprintf(g_recent[g_recent_next], LINE_MAX_CHARS, "%s", line);
    char *nl = strchr(g_recent[g_recent_next], '\n');
    if (nl != NULL)
        *nl = '\0';
    g_recent_next = (g_recent_next + 1) % RECENT_LINES;
}

/* [██████░░░░] : filled = value / max * width, clamped to the bar */
static void bar(float value, float max)
{
    int filled = (int)(value / max * BAR_WIDTH + 0.5f);
    if (filled < 0) filled = 0;
    if (filled > BAR_WIDTH) filled = BAR_WIDTH;
    fputc('[', stderr);
    for (int i = 0; i < BAR_WIDTH; i++)
        fputs(i < filled ? "█" : "░", stderr);
    fputc(']', stderr);
}

static const char *state_colour(veh_state_t s)
{
    switch (s) {
    case ST_CRUISE:  return GREEN;
    case ST_SLOW:    return YELLOW;
    case ST_BRAKE:   return RED;
    case ST_STOPPED: return GREY;
    }
    return RESET;
}

static const char *lamp(bool on)
{
    return on ? "●" : "○";
}

/* One map cell: 'C' car, 'G' goal, '#' blocked, '*' route still ahead,
 * '.' free. Shared by the terminal map and the telemetry feed. */
char map_cell(const vehicle_t *v, int r, int c)
{
    cell_t car = v->route.cells[v->route.idx];
    if (r == car.row && c == car.col)
        return 'C';
    if (r == GOAL_ROW && c == GOAL_COL)
        return 'G';
    if (grid[r][c] == '#')
        return '#';
    for (uint8_t k = v->route.idx; k < v->route.len; k++)
        if (v->route.cells[k].row == r && v->route.cells[k].col == c)
            return '*';
    return '.';
}

static void draw_map(const vehicle_t *v)
{
    for (int r = 0; r < GRID_ROWS; r++) {
        fputs(r == 0 ? " MAP      " : "          ", stderr);
        for (int c = 0; c < GRID_COLS; c++) {
            switch (map_cell(v, r, c)) {
            case 'C': fputs(BOLD GREEN "C " RESET, stderr); break;
            case 'G': fputs(BOLD "G " RESET, stderr);       break;
            case '#': fputs(GREY "# " RESET, stderr);       break;
            case '*': fputs(YELLOW "* " RESET, stderr);     break;
            default:  fputs(". ", stderr);                  break;
            }
        }
        if (r == 0) fputs("   C car  G goal", stderr);
        if (r == 1) fputs("   * route  # blocked", stderr);
        fputs(EOL, stderr);
    }
}

void livedash_task(vehicle_t *v)
{
    if (!g_enabled)
        return;

    snapshot_t s = snapshot_take(v);
    char warn[160];
    const char *rule = "──────────────────────────────────────────────────────────────────" EOL;

    if (g_first) {
        fputs("\033[?25l\033[2J", stderr);         /* hide cursor, clear screen */
        g_first = false;
    }
    fputs("\033[H", stderr);

    fprintf(stderr, BOLD " SmartEV live dashboard" RESET "%*s t = %2u / %u s" EOL,
            28, "", (unsigned)s.t, (unsigned)SIM_DURATION_S);
    fputs(rule, stderr);

    fputs(" SPEED    ", stderr);
    bar(s.speed_kmh, SPEED_BAR_MAX);
    fprintf(stderr, " %5.1f km/h  target %3.0f" EOL, s.speed_kmh, s.target_kmh);

    fputs(" MOTOR    ", stderr);
    bar(s.duty_pct, DUTY_MAX);
    fprintf(stderr, " %5.1f %%     %sACCEL %s" RESET "  %sBRAKE %s" RESET EOL, s.duty_pct,
            s.accelerating ? GREEN : GREY, lamp(s.accelerating),
            s.braking ? RED : GREY, lamp(s.braking));

    fputs(" CHARGE   ", stderr);
    bar(s.soc_pct, 100.0f);
    fprintf(stderr, " %5.1f %%" EOL, s.soc_pct);

    fprintf(stderr, " STATE    %s%-7s" RESET " (%s)", state_colour(s.state),
            state_name(s.state), reason_name(s.reason));
    fprintf(stderr, "   music %s   fan %s" EOL,
            !s.media_on ? "off" : (s.media_muted ? "muted" : "on"), s.fan_on ? "ON" : "off");

    fprintf(stderr, " TEMPS    coolant %3d C   battery %3d C", s.coolant_c, s.batt_c);
    if (s.ttc_s >= 0.0f)
        fprintf(stderr, "   TTC %.2f s", s.ttc_s);
    fputs(EOL, stderr);

    fprintf(stderr, " WARNINGS %s%s" RESET EOL, s.warnings ? RED : GREEN,
            warning_names(s.warnings, warn, sizeof warn));
    fputs(rule, stderr);

    draw_map(v);
    fputs(rule, stderr);

    fputs(" recent events" EOL, stderr);
    for (int i = 0; i < RECENT_LINES; i++) {
        const char *line = g_recent[(g_recent_next + i) % RECENT_LINES];
        fprintf(stderr, GREY " %.76s" RESET EOL, line);
    }
    fputs("\033[J", stderr);
    fflush(stderr);
}

void livedash_finish(void)
{
    if (!g_enabled)
        return;
    fputs("\033[?25h", stderr);                     /* show cursor again */
    fputs("\n Drive finished - full log in smartev.log\n", stderr);
    fflush(stderr);
}
