#include "sim.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "guardctl.h"

/* ---- the world ---- */

static const sim_scen *W; /* scenario being run */
static sim_result *R;
static volatile sig_atomic_t *s_running;
static app_state *s_state;

static double now;
static double icc_target; /* channel-0 target, 1/256 C */
static double tf;         /* the servo's filtered temperature, C */
static double duty0;      /* channel-0 duty ask = the fan, % */
static int fw_done[4];
static int stock_c256 = 91 * 256;
static int disabled_done, reenabled_done;

volatile int g_last_c256 = -1;
volatile int g_prev_c256 = -1;
int g_lock_fd = -1;

#ifndef TAU_TEMP
#define TAU_TEMP 1.0 /* s: the servo's own temperature filter */
#endif
#ifndef TAU_DUTY
#define TAU_DUTY 1.5 /* s: how fast the duty follows what the servo asks */
#endif
#define STEP 0.02

static double gain(void) { return W->gain > 0 ? W->gain : 8.0; }
static double floor_pct(void) { return W->floor_pct > 0 ? W->floor_pct : 23.0; }
static double s_noise, s_noise_t;
static unsigned s_rng = 12345;
static double temp_now(void) {
    if (W->noise > 0 && now - s_noise_t >= 0.7) {
        s_noise_t = now;
        s_rng = s_rng * 1103515245u + 12345u;
        s_noise = ((double)((s_rng >> 8) % 2001) / 1000.0 - 1.0) * W->noise;
    }
    return W->temp(now, W->user) + (W->noise > 0 ? s_noise : 0);
}

static double tau_temp(void) { return W->tau_temp > 0 ? W->tau_temp : TAU_TEMP; }

static double s_int, s_dfilt, s_eprev;

static void plant_step(double dt) {
    tf += (temp_now() + W->servo_off - tf) * dt / tau_temp();
    double over = tf - icc_target / 256.0;
    double ask = floor_pct() + (over > 0 ? gain() * over : 0);
    if (W->ki > 0 || W->kd > 0) {
        /* PID: P on the error both ways, integral kept >= 0, derivative of
         * the error (setpoint kick) through a 3 s filter */
        s_int += W->ki * over * dt;
        if (s_int < 0)
            s_int = 0;
        if (s_int > 77)
            s_int = 77;
        s_dfilt += ((over - s_eprev) / dt - s_dfilt) * dt / 3.0;
        s_eprev = over;
        ask = floor_pct() + gain() * over + s_int + W->kd * s_dfilt;
        if (ask < floor_pct())
            ask = floor_pct();
    }
    if (ask > 100)
        ask = 100;
    duty0 += (ask - duty0) * dt / TAU_DUTY;
}

static void world_events(void) {
    for (int i = 0; i < 4; i++)
        if (W->fw_reset_at[i] > 0 && !fw_done[i] && now >= W->fw_reset_at[i]) {
            fw_done[i] = 1;
            icc_target = stock_c256; /* the firmware reloads its own target */
        }
    if (s_state && W->disable_at > 0 && !disabled_done && now >= W->disable_at) {
        disabled_done = 1;
        s_state->cfg.enabled = 0;
    }
    if (s_state && W->reenable_at > 0 && !reenabled_done && now >= W->reenable_at) {
        reenabled_done = 1;
        s_state->cfg.enabled = 1;
    }
}

static void advance(double dt) {
    double left = dt;
    while (left > 1e-9) {
        double d = left < STEP ? left : STEP;
        now += d;
        left -= d;
        plant_step(d);
        world_events();
    }
    if (now >= W->t_end)
        *s_running = 0;
}

/* sleep/usleep as seen by control.c (-Dsleep=sim_sleep -Dusleep=sim_usleep) */
unsigned int sim_sleep(unsigned int s) {
    advance((double)s);
    return 0;
}
int sim_usleep(useconds_t us) {
    advance((double)us / 1e6);
    return 0;
}

/* ---- fan.h ---- */

static int sensor_c(void) { return (int)floor(temp_now() + 0.5); }

static int duty_reading(void) {
    if (W->no_duty)
        return -1;
    if (W->glitch_len > 0 && now >= W->glitch_at && now < W->glitch_at + W->glitch_len)
        return (int)W->glitch_duty;
    return (int)floor(duty0 + 0.5);
}

void fan_read(fan_sample *out) {
    out->cpu_c = sensor_c();
    out->soc_c = out->cpu_c - 2;
    out->duty_pct = duty_reading();
    if (R->ns < SIM_MAX_SAMPLES) {
        sim_sample *s = &R->s[R->ns++];
        s->t = now;
        s->temp = out->cpu_c;
        s->duty = (int)floor(duty0 + 0.5);
        s->hold = s_state ? s_state->plateau_holding : 0;
        s->setpoint = s_state ? s_state->current_setpoint : -1;
        s->icc_target = (int)icc_target;
    }
}

int fan_read_temp_c(void) { return sensor_c(); }

int fan_target_c256(void) { return (int)icc_target; }

int fan_set_target_c256(int c256) {
    if (c256 < 0)
        c256 = 0;
    if (c256 > 100 * 256)
        c256 = 100 * 256;
    icc_target = c256;
    if (R->nw < SIM_MAX_WRITES) {
        R->w[R->nw].t = now;
        R->w[R->nw].v = c256;
        R->nw++;
    }
    return 0;
}

int fan_channels(fan_channel ch[FAN_CHANNELS]) {
    for (int i = 0; i < FAN_CHANNELS; i++) {
        ch[i].target_c256 = i == 0 ? (int)icc_target : 100 * 256;
        ch[i].temp_c256 = (int)(tf * 256);
        ch[i].duty_q10 = (int)((i == 0 ? duty0 : floor_pct()) * 1024 / 100 + 0.5);
    }
    return FAN_CHANNELS;
}

int fan_stock_c256(void) { return stock_c256; }
int fan_stock_ok(int c) {
    return c >= 60 * 256 && c <= FAN_STOCK_DEFAULT_C256 && c % 256 == 0 && c != 77 * 256;
}
void fan_stock_use(int c) {
    if (fan_stock_ok(c))
        stock_c256 = c;
}
int fan_stock_save(int c) {
    if (!fan_stock_ok(c))
        return -1;
    stock_c256 = c;
    return 0;
}
int fan_stock_saved(void) { return -1; }
int fan_stock_known(void) { return 0; }
void fan_stock_load(void) {}
int fan_restore_stock_if_ours(int ours, int prev) {
    (void)ours;
    (void)prev;
    return 0;
}

/* ---- guardctl.h ---- */

void fc_lock_note_target(int c256) {
    if (c256 < 0)
        c256 = -1;
    if (c256 < 0)
        g_prev_c256 = -1;
    else if (c256 != g_last_c256)
        g_prev_c256 = g_last_c256;
    g_last_c256 = c256;
}
void fc_lock_note_failed(int confirmed) {
    if (confirmed < 0)
        confirmed = -1;
    if (confirmed != g_last_c256) {
        g_prev_c256 = g_last_c256;
        g_last_c256 = confirmed;
    }
}

/* ---- history.h, app.h ---- */

void fc_hist_record(int cpu_c, int duty_pct, int want_pct) {
    (void)cpu_c;
    (void)duty_pct;
    (void)want_pct;
}

void app_lock(app_state *st) { (void)st; }
void app_unlock(app_state *st) { (void)st; }

void fc_log(const char *fmt, ...) {
    char msg[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof msg, fmt, ap);
    va_end(ap);
    if (!R || !R->log || R->log_len > SIM_LOG_CAP - 600)
        return;
    R->log_len += snprintf(R->log + R->log_len, 600, "[%7.1f] %s\n", now, msg);
}

/* ---- running a scenario ---- */

void sim_user_curve(curve_config *c) {
    static const curve_point pts[] = {{50, 13}, {55, 24}, {60, 26}, {65, 29},
                                      {70, 33}, {74, 34}, {77, 37}, {80, 40}};
    c->points_count = (int)(sizeof pts / sizeof pts[0]);
    memcpy(c->points, pts, sizeof pts);
}


void sim_run(sim_loop_fn loop, volatile sig_atomic_t *running, const sim_scen *sc,
             sim_result *out) {
    static app_state st;
    W = sc;
    R = out;
    s_running = running;
    s_state = &st;
    out->nw = out->ns = out->log_len = 0;
    if (!out->log)
        out->log = malloc(SIM_LOG_CAP);
    out->log[0] = 0;

    now = 0;
    stock_c256 = 91 * 256;
    icc_target = stock_c256;
    tf = sc->temp(0, sc->user) + sc->servo_off;
    s_int = s_dfilt = 0;
    s_noise = s_noise_t = 0;
    s_rng = 12345;
    s_eprev = tf - stock_c256 / 256.0;
    duty0 = floor_pct();
    memset(fw_done, 0, sizeof fw_done);
    disabled_done = reenabled_done = 0;
    g_last_c256 = g_prev_c256 = -1;

    memset(&st, 0, sizeof st);
    st.current_setpoint = -1;
    st.console_min = -1;
    st.last_c256 = -1;
    for (int i = 0; i < FAN_CHANNELS; i++)
        st.ch[i].target_c256 = st.ch[i].temp_c256 = st.ch[i].duty_q10 = -1;
    fc_defaults(&st.cfg);
    st.cfg.enabled = 1;
    st.cfg.plateau = sc->plateau;
    st.cfg.plateau_pct = sc->plateau_pct ? sc->plateau_pct : FC_PLATEAU_DEF_PCT;
    st.cfg.plateau_log = sc->plateau_log;
    if (sc->user_curve)
        sim_user_curve(&st.cfg);

    *running = 1;
    loop(&st);
}

/* ---- measuring ---- */

int sim_duty_max(const sim_result *r, double t0, double t1) {
    int m = -1;
    for (int i = 0; i < r->ns; i++)
        if (r->s[i].t >= t0 && r->s[i].t < t1 && r->s[i].duty > m)
            m = r->s[i].duty;
    return m;
}

double sim_duty_mean(const sim_result *r, double t0, double t1) {
    double sum = 0;
    int n = 0;
    for (int i = 0; i < r->ns; i++)
        if (r->s[i].t >= t0 && r->s[i].t < t1) {
            sum += r->s[i].duty;
            n++;
        }
    return n ? sum / n : -1;
}

int sim_writes_between(const sim_result *r, double t0, double t1) {
    int n = 0;
    for (int i = 0; i < r->nw; i++)
        if (r->w[i].t >= t0 && r->w[i].t < t1)
            n++;
    return n;
}

int sim_target_before(const sim_result *r, double t) {
    int v = -1;
    for (int i = 0; i < r->nw; i++)
        if (r->w[i].t < t)
            v = r->w[i].v;
    return v;
}

double sim_first_write_eq(const sim_result *r, double t0, int v) {
    for (int i = 0; i < r->nw; i++)
        if (r->w[i].t >= t0 && r->w[i].v == v)
            return r->w[i].t;
    return -1;
}

int sim_log_has(const sim_result *r, const char *s) {
    return r->log && strstr(r->log, s) != NULL;
}