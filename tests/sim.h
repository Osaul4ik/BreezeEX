#pragma once
/* Host model of the PS5 fan: the ICC servo, the sensors and the clock, so
 * the real control loop (source/control.c + ctl_core.c) can be run on a PC
 * against a temperature trace, in virtual time. The stubs here stand in for
 * fan.c, guardctl.c, history.c and the logger. */

#include <signal.h>

#include "app.h"

#define SIM_MAX_WRITES 40000
#define SIM_MAX_SAMPLES 40000
#define SIM_LOG_CAP (1 << 20)

typedef struct sim_scen {
    const char *name;
    double t_end;                      /* seconds of virtual time */
    double (*temp)(double t, void *u); /* CPU temperature trace */
    void *user;
    double gain;       /* ICC gain, % duty per C over the target; 0 = 8 */
    double floor_pct;  /* console minimum fan; 0 = 23 (a game running) */
    double fw_reset_at[4]; /* the console resets the target to stock; 0 = unused */
    double glitch_at, glitch_len, glitch_duty; /* the duty reading lies */
    int no_duty;       /* duty reading unavailable */
    int plateau;       /* config: plateau on */
    int plateau_pct;   /* config: plateau fan; 0 = default */
    int plateau_log;
    double disable_at; /* config: curve switched off at this time; 0 = never */
    double reenable_at;
    double tau_temp;   /* the servo's temperature filter, s; 0 = TAU_TEMP */
    double servo_off;  /* the servo's temp runs this much over the CPU sensor, C */
    /* PID servo (0 = the plain proportional one): integral, % per s per C,
     * and a derivative on the error, % per C/s, so a target moved down
     * fast kicks the fan up (seen on the console: 75 -> 60 C in 3 s, fan
     * 42 % -> 69 %, then a slow decay). */
    double ki, kd;
    /* Lowest the integral winds, % (<= 0). Below zero the servo winds down
     * while the fan sits on the minimum with the target over its temp, and
     * then keeps the fan there until the temp has been over the target for
     * a while (seen on the console: a landing chasing the temp up left the
     * fan on 23 % for 30 s at 2 C over the target). */
    double int_min;
    double noise;      /* +- C of sensor noise, a new value every 0.7 s */
    const curve_point *points; /* the user's curve; NULL = the default one */
    int points_count;
} sim_scen;

typedef struct sim_write {
    double t;
    int v; /* 1/256 C */
} sim_write;

typedef struct sim_sample {
    double t;
    int temp, duty, hold, setpoint;
    int icc_target; /* what the servo holds at the time of the read */
} sim_sample;

typedef struct sim_result {
    sim_write w[SIM_MAX_WRITES];
    int nw;
    sim_sample s[SIM_MAX_SAMPLES];
    int ns;
    char *log; /* all fc_log lines, one per line, with the time */
    int log_len;
    double duty_peak_after; /* filled by sim_peak() */
} sim_result;

typedef void *(*sim_loop_fn)(void *);

/* Runs `loop` (fc_control_loop or the old copy, with its own g_running) on
 * the scenario. `running` is that copy's g_running. */
void sim_run(sim_loop_fn loop, volatile sig_atomic_t *running, const sim_scen *sc,
             sim_result *out);

/* Highest sampled fan duty with t0 <= t < t1. */
int sim_duty_max(const sim_result *r, double t0, double t1);
/* Mean sampled fan duty over [t0, t1). */
double sim_duty_mean(const sim_result *r, double t0, double t1);
/* Writes to the ICC in [t0, t1). */
int sim_writes_between(const sim_result *r, double t0, double t1);
/* The last target written before t, 1/256 C; -1 if none. */
int sim_target_before(const sim_result *r, double t);
/* Time of the first write at or after t0 that equals v; -1 if none. */
double sim_first_write_eq(const sim_result *r, double t0, int v);
/* 1 if the log has a line containing s. */
int sim_log_has(const sim_result *r, const char *s);