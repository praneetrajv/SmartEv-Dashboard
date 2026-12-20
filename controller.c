/*
 * controller.c - main(): starts the sensor child, runs the tick loop
 * Owner: Person A
 *
 *   parent                                child (sensors.c)
 *   ------                                -----------------
 *   load + check scenario file
 *   bind UDP 127.0.0.1:5005
 *   pipe(), fork()  ------------------->  writes frames for tick t
 *   read frame                             ... then ID_TICK_SYNC(t)
 *     validate -> dispatch (handler table)
 *   on ID_TICK_SYNC: run scheduler table, reset per-tick counters
 *
 * Usage: ./smartev [-f scenario.txt] [-l] [-u] [-t tick_ms] [start_charge_percent]
 *   -f  scenario file (default scenario.txt)
 *   -l  live dashboard on the terminal (the log still goes to stdout)
 *   -u  send telemetry as JSON over UDP to 127.0.0.1:5006 (visual dashboard)
 *   -t  real milliseconds per tick (default 100, or 500 with -l / -u)
 *   start charge defaults to 80 %
 */
#define _POSIX_C_SOURCE 200809L
#include "common.h"
#include <errno.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

static int   g_v2v_fd = -1;
static pid_t g_child  = -1;
static bool  g_live   = false;

void logf_t(const vehicle_t *v, const char *fmt, ...)
{
    char line[256];
    int  pos = snprintf(line, sizeof line, "[t=%02u] ", (unsigned)v->t);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line + pos, sizeof line - (size_t)pos, fmt, ap);
    va_end(ap);
    fputs(line, stdout);
    if (g_live)
        livedash_note(line);
}

/* ---------------- cooperative scheduler ---------------- */
static void v2v_task(vehicle_t *v) { v2v_poll(v, g_v2v_fd); }

/* Order matters: inputs -> decision -> actuation -> outputs */
static const task_t tasks[] = {
    { "v2v",       v2v_task,       1             },
    { "watchdog",  watchdog_task,  1             },
    { "thermal",   thermal_task,   1             },
    { "fusion",    fusion_task,    1             },
    { "arbitrate", state_arbitrate,1             },
    { "pid",       pid_task,       1             },
    { "battery",   battery_task,   1             },
    { "route",     route_task,     1             },
    { "gps",       gps_task,       GPS_PERIOD_S  },
    { "dashboard", dashboard_task, DASH_PERIOD_S },
    { "live",      livedash_task,  1             },  /* does nothing unless -l */
    { "telemetry", telemetry_task, 1             },  /* does nothing unless -u */
};
#define N_TASKS (sizeof tasks / sizeof tasks[0])

static void run_tick(vehicle_t *v)
{
    for (size_t i = 0; i < N_TASKS; i++)
        if (v->t % tasks[i].period_s == 0)
            tasks[i].fn(v);
}

/* ---------------- helpers ---------------- */
static ssize_t read_full(int fd, void *buf, size_t n)
{
    uint8_t *p = buf;
    size_t got = 0;
    while (got < n) {
        ssize_t r = read(fd, p + got, n - got);
        if (r < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (r == 0) break;              /* EOF: child closed the pipe */
        got += (size_t)r;
    }
    return (ssize_t)got;
}

typedef struct {
    const char *scenario_path;
    uint32_t    tick_ms;
    float       start_soc;
    bool        telemetry;
} options_t;

static void usage(const char *prog)
{
    fprintf(stderr, "usage: %s [-f scenario_file] [-l] [-u] [-t tick_ms] [start_charge 0-100]\n",
            prog);
    exit(EXIT_FAILURE);
}

static options_t parse_options(int argc, char **argv)
{
    options_t o = { SCENARIO_DEFAULT_PATH, TICK_MS_DEFAULT, SOC_DEFAULT_PCT, false };
    bool tick_given = false;
    int c;
    while ((c = getopt(argc, argv, "f:lut:")) != -1) {
        char *end = NULL;
        switch (c) {
        case 'f':
            o.scenario_path = optarg;
            break;
        case 'l':
            g_live = true;
            break;
        case 'u':
            o.telemetry = true;
            break;
        case 't': {
            long ms = strtol(optarg, &end, 10);
            if (end == optarg || *end != '\0' || ms < 0 || ms > 5000)
                usage(argv[0]);
            o.tick_ms = (uint32_t)ms;
            tick_given = true;
            break;
        }
        default:
            usage(argv[0]);
        }
    }
    if ((g_live || o.telemetry) && !tick_given)
        o.tick_ms = TICK_MS_LIVE;

    if (optind < argc) {
        char *end = NULL;
        o.start_soc = strtof(argv[optind], &end);
        if (end == argv[optind] || *end != '\0' || o.start_soc < 0.0f || o.start_soc > 100.0f)
            usage(argv[0]);
        optind++;
    }
    if (optind < argc)
        usage(argv[0]);
    return o;
}

static void on_signal(int sig)
{
    (void)sig;
    if (g_child > 0)
        kill(g_child, SIGTERM);        /* async-signal-safe */
    if (g_live) {
        static const char show_cursor[] = "\033[?25h\n";
        ssize_t w = write(STDERR_FILENO, show_cursor, sizeof show_cursor - 1);
        (void)w;
    }
    _exit(130);
}

static void vehicle_init(vehicle_t *v, float soc)
{
    memset(v, 0, sizeof *v);
    v->soc_pct   = soc;
    v->state     = ST_STOPPED;
    v->reason    = REASON_DRIVER;
    v->lidar_m   = -1.0f;
    v->camera_m  = -1.0f;
    v->fused_m   = -1.0f;
    v->ttc_s     = -1.0f;
    v->coolant_c = COOLANT_NORMAL_C;
    v->batt_c    = BATT_NORMAL_C;
}

/* ---------------- main ---------------- */
int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);  /* line-buffered so tee shows it live */

    options_t opt = parse_options(argc, argv);

    static scenario_t scenario;        /* checked before anything starts */
    if (!scenario_load(opt.scenario_path, &scenario))
        return EXIT_FAILURE;

    static vehicle_t v;
    vehicle_init(&v, opt.start_soc);
    printf("SmartEV controller start: charge %.1f %%, scenario %s (%zu events)\n",
           v.soc_pct, opt.scenario_path, scenario.n);
    if (g_live)
        livedash_enable();

    cell_t start = { START_ROW, START_COL }, goal = { GOAL_ROW, GOAL_COL };
    if (!astar_plan(start, goal, &v.route))
        printf("WARNING: no initial route found\n");

    g_v2v_fd = v2v_open_rx();          /* bind before fork */
    if (g_v2v_fd < 0)
        return EXIT_FAILURE;

    int p[2];
    if (pipe(p) < 0) {
        perror("pipe");
        return EXIT_FAILURE;
    }

    g_child = fork();
    if (g_child < 0) {
        perror("fork");
        return EXIT_FAILURE;
    }
    if (g_child == 0) {                /* ----- child: sensors ----- */
        close(p[0]);
        close(g_v2v_fd);
        signal(SIGPIPE, SIG_IGN);
        sensors_run(p[1], &scenario, opt.tick_ms);
        close(p[1]);
        _exit(EXIT_SUCCESS);
    }

    /* ----- parent: controller ----- */
    close(p[1]);
    if (opt.telemetry && telemetry_open())
        printf("telemetry: JSON over UDP to %s:%u every tick\n", TELEMETRY_ADDR, TELEMETRY_PORT);
    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    uint32_t frames_ok = 0;
    for (;;) {
        can_frame_t f;
        ssize_t n = read_full(p[0], &f, sizeof f);
        if (n == 0)
            break;                     /* drive finished */
        if (n != (ssize_t)sizeof f) {
            fprintf(stderr, "controller: short read (%zd bytes)\n", n);
            break;
        }
        v.t = f.tick;

        if (f.id == ID_TICK_SYNC) {
            run_tick(&v);
            can_new_tick(&v);
            continue;
        }
        if (can_validate(&v, &f) == CAN_OK) {
            v.last_frame_t = v.t;      /* the watchdog's heartbeat */
            can_dispatch(&v, &f);
            frames_ok++;
        }
    }

    close(p[0]);
    int status = 0;
    waitpid(g_child, &status, 0);
    if (g_live)
        livedash_finish();
    telemetry_close();
    close(g_v2v_fd);

    printf("\n=========== DRIVE SUMMARY ===========\n");
    printf("final speed      : %.1f km/h (%s)\n", v.speed_kmh, state_name(v.state));
    printf("final charge     : %.2f %%\n", v.soc_pct);
    printf("route position   : row %d col %d\n",
           v.route.cells[v.route.idx].row, v.route.cells[v.route.idx].col);
    printf("frames accepted  : %u\n", (unsigned)frames_ok);
    printf("frames rejected  : %u\n", (unsigned)v.frames_rejected);
    printf("V2V dropped      : %u\n", (unsigned)v.v2v_dropped);
    printf("fault codes      :\n");
    dtc_print(v.dtcs);
    dtc_clear(&v.dtcs);
    printf("sensor process   : exit %d\n", WIFEXITED(status) ? WEXITSTATUS(status) : -1);
    return EXIT_SUCCESS;
}
