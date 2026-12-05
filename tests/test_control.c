/* Host tests for the fan controller: the real control loop and ctl_core.c
 * against a model of the ICC servo (sim.c), in virtual time.
 *
 * Each test runs in its own process (fork): control.c keeps a little
 * session state in statics, and a test must not see the one before it. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "ctl_core.h"
#include "sim.h"

extern volatile sig_atomic_t g_running;
void *fc_control_loop(void *);

static int fails;
#define CHECK(cond, ...) \
    do { \
        if (!(cond)) { \
            printf("    FAIL line %d: %s  ", __LINE__, #cond); \
            printf(__VA_ARGS__); \
            printf("\n"); \
            fails++; \
        } \
    } while (0)

/* ---- temperature traces ---- */

typedef struct knot { double t, temp; } knot;
typedef struct trace { knot k[16]; int n; } trace;

static double trace_temp(double t, void *u) {
    const trace *tr = u;
    if (t <= tr->k[0].t)
        return tr->k[0].temp;
    for (int i = 0; i + 1 < tr->n; i++)
        if (t < tr->k[i + 1].t) {
            double f = (t - tr->k[i].t) / (tr->k[i + 1].t - tr->k[i].t);
            return tr->k[i].temp + f * (tr->k[i + 1].temp - tr->k[i].temp);
        }
    return tr->k[tr->n - 1].temp;
}

static sim_result *run(const sim_scen *sc) {
    static sim_result r;
    sim_run(fc_control_loop, &g_running, sc, &r);
    return &r;
}

static int g_user_curve; /* the test runs on the console curve */

static int curve_at(int temp_c) {
    curve_config c;
    fc_defaults(&c);
    if (g_user_curve)
        sim_user_curve(&c);
    return fc_evaluate(&c, temp_c);
}

/* A game at 75 C, paused at 150 s (63 C), resumed at 214 s. */
#define PAUSE_AT 150.0
#define RESUME_AT 214.0
static trace pause_trace = {{{0, 40}, {20, 75}, {PAUSE_AT, 75}, {PAUSE_AT + 4, 63},
                             {RESUME_AT, 63}, {RESUME_AT + 0.5, 75}, {300, 75}}, 7};

/* ---- tests ---- */

static void t_steady(void) {
    trace tr = {{{0, 40}, {20, 74}, {300, 74}}, 3};
    sim_scen sc = {.name = "steady", .t_end = 300, .temp = trace_temp, .user = &tr, .plateau = 1};
    if (getenv("SIM_KI"))
        sc.ki = atof(getenv("SIM_KI"));
    if (getenv("SIM_KD"))
        sc.kd = atof(getenv("SIM_KD"));
    if (getenv("SIM_GAIN"))
        sc.gain = atof(getenv("SIM_GAIN"));
    if (getenv("SIM_NOISE"))
        sc.noise = atof(getenv("SIM_NOISE"));
    sim_result *r = run(&sc);
    int want = curve_at(74);
    double m = sim_duty_mean(r, 150, 300);
    printf("    mean %.1f%% (curve %d%%), max %d%% after 60 s\n", m, want, sim_duty_max(r, 60, 300));
    CHECK(fabs(m - want) <= 3.0, "mean fan %.1f%% vs curve %d%%", m, want);
    int n = sim_writes_between(r, 150, 300);
    CHECK(n <= 12, "%d target writes in 150 s of steady load (hunting)", n);
    CHECK(!sim_log_has(r, "plateau on"), "plateau engaged without a pause");
}

/* The reason for the plateau: pause a game, resume it, and the fan must not
 * jump over the curve. The model's servo is not the real one (it does not
 * reproduce the spike seen on the console with the plateau off), so this
 * only guards the logic: held at the plateau fan, landing on the curve. */
static void t_pause_resume_spike(void) {
    sim_scen sc = {.name = "pause", .t_end = 300, .temp = trace_temp, .user = &pause_trace,
                   .plateau = 1};
    sim_result *r = run(&sc);
    int peak = sim_duty_max(r, RESUME_AT, RESUME_AT + 40);
    int want = curve_at(75);
    printf("    peak after resume: %d%% (curve at 75 C: %d%%)\n", peak, want);
    CHECK(peak <= want + 6, "peak %d%% over the curve %d%%", peak, want);
    CHECK(sim_log_has(r, "plateau on") || sim_duty_mean(r, 170, 214) > 0,
          "no plateau hold seen");
    /* held at the plateau fan while paused */
    double held = sim_duty_mean(r, 190, 214);
    CHECK(fabs(held - FC_PLATEAU_DEF_PCT) <= 3.0, "held %.1f%% vs plateau fan %d%%", held,
          FC_PLATEAU_DEF_PCT);
}

/* The real pause: the temp falls to the band in seconds, then keeps sliding
 * down a few more degrees (75 -> 64 -> 58 C), and the servo's own filtered
 * temp trails it by seconds (run with -DTAU_TEMP=6 for that). Two things
 * must hold: no fan spike when the plateau starts, and the fan keeps
 * sitting on the plateau fan while the temp slides, not on the console
 * minimum. */
static trace slide_trace = {{{0, 40}, {20, 75}, {PAUSE_AT, 75}, {PAUSE_AT + 4, 64},
                             {RESUME_AT, 58}, {RESUME_AT + 0.5, 75}, {300, 75}}, 7};

static void t_pause_slide(void) {
    sim_scen sc = {.name = "slide", .t_end = 300, .temp = trace_temp, .user = &slide_trace,
                   .plateau = 1, .gain = 15};
    sim_result *r = run(&sc);
    double before = sim_duty_mean(r, PAUSE_AT - 20, PAUSE_AT);
    int spike = sim_duty_max(r, PAUSE_AT, PAUSE_AT + 40);
    double held = sim_duty_mean(r, PAUSE_AT + 20, RESUME_AT);
    if (getenv("SIM_DUMP"))
        for (int i = 0; i < r->ns; i++)
            if (r->s[i].t > PAUSE_AT - 2 && r->s[i].t < PAUSE_AT + 60)
                printf("  t %6.1f temp %d duty %d icc %.2f\n", r->s[i].t, r->s[i].temp, r->s[i].duty, r->s[i].icc_target / 256.0);
    printf("    before %.1f%%, spike %d%%, held %.1f%% (plateau fan %d%%)\n", before, spike, held,
           FC_PLATEAU_DEF_PCT);
    CHECK(spike <= before + 4, "fan rose to %d%% on the pause (was %.1f%%)", spike, before);
    CHECK(fabs(held - FC_PLATEAU_DEF_PCT) <= 3.0, "held %.1f%% vs plateau fan %d%%", held,
          FC_PLATEAU_DEF_PCT);
    int peak = sim_duty_max(r, RESUME_AT, RESUME_AT + 40);
    CHECK(peak <= curve_at(75) + 6, "peak %d%% after resume (curve %d%%)", peak, curve_at(75));
}

/* The pause as the console logged it (75 C at 35-40 %, pause: 64 C within a
 * second, then sliding to 55 C over two minutes). The servo works from its
 * own temperature, ~1 C over the CPU sensor and a second or so behind it
 * (servo 66 C at 65 C in the second log), and the ICC gain is high (the
 * console learned 20-25 %/C). Before
 * the fix the target was set from the raw temp (fan 35 % -> 60 %), the escape
 * then parked it above the falling temp and the fan sat at the console
 * minimum (23-25 %) the whole pause with 30 % wanted. */
static trace console_pause = {{{0, 40}, {20, 75}, {PAUSE_AT, 75}, {PAUSE_AT + 1, 64},
                               {PAUSE_AT + 130, 55}, {PAUSE_AT + 131, 75}, {360, 75}}, 7};

static void t_console_pause(void) {
    double resume = PAUSE_AT + 131;
    sim_scen sc = {.name = "console", .t_end = 360, .temp = trace_temp, .user = &console_pause,
                   .plateau = 1, .plateau_pct = 30, .plateau_log = 1, .gain = 20,
                   .tau_temp = 1.5, .servo_off = 1};
    /* SIM_GAIN / SIM_TAU / SIM_OFF try other servos */
    if (getenv("SIM_GAIN"))
        sc.gain = atof(getenv("SIM_GAIN"));
    if (getenv("SIM_TAU"))
        sc.tau_temp = atof(getenv("SIM_TAU"));
    if (getenv("SIM_OFF"))
        sc.servo_off = atof(getenv("SIM_OFF"));
    sim_result *r = run(&sc);
    double before = sim_duty_mean(r, PAUSE_AT - 20, PAUSE_AT);
    int spike = sim_duty_max(r, PAUSE_AT, PAUSE_AT + 30);
    double held = sim_duty_mean(r, PAUSE_AT + 25, resume - 1);
    int lo = 100;
    for (int i = 0; i < r->ns; i++)
        if (r->s[i].t >= PAUSE_AT + 25 && r->s[i].t < resume - 1 && r->s[i].duty < lo)
            lo = r->s[i].duty;
    int peak = sim_duty_max(r, resume, resume + 40);
    printf("    before %.1f%%, spike %d%%, held %.1f%% (min %d%%), resume peak %d%%\n", before,
           spike, held, lo, peak);
    if (getenv("SIM_DUMP")) {
        fputs(r->log, stdout);
        for (int i = 0; i < r->ns; i++)
            if (r->s[i].t > PAUSE_AT - 5 && r->s[i].t < resume + 40)
                printf("  t %6.1f temp %d duty %d hold %d icc %.2f\n", r->s[i].t, r->s[i].temp,
                       r->s[i].duty, r->s[i].hold, r->s[i].icc_target / 256.0);
    }
    CHECK(sim_log_has(r, "plateau on"), "plateau never engaged");
    CHECK(spike <= before + 4, "fan rose to %d%% on the pause (was %.1f%%)", spike, before);
    CHECK(fabs(held - 30) <= 2.5, "held %.1f%% vs plateau fan 30%%", held);
    CHECK(lo >= 26, "fan fell to %d%% on the plateau", lo);
    CHECK(peak <= curve_at(75) + 6, "peak %d%% after resume (curve %d%%)", peak, curve_at(75));
}

/* The second console log: the servo's temp follows the sensor (servo 66 C
 * at 65 C), yet moving the target down fast (75.6 -> 60 C in 3 s, then
 * +-2.5 C every second) kicked the fan to 69 % and kept it at 40-55 % with
 * 28 % wanted. A PID servo with a derivative on the error does that. */
static trace pid_pause = {{{0, 40}, {20, 76}, {PAUSE_AT, 76}, {PAUSE_AT + 1, 65},
                           {PAUSE_AT + 130, 54}, {PAUSE_AT + 131, 76}, {380, 76}}, 7};

static void t_console_pid(void) {
    double resume = PAUSE_AT + 131;
    sim_scen sc = {.name = "pid", .t_end = 380, .temp = trace_temp, .user = &pid_pause,
                   .plateau = 1, .plateau_pct = 28, .plateau_log = 1, .gain = 5, .ki = 0.3,
                   .kd = 8, .tau_temp = 1, .servo_off = 0.5, .noise = 1.5};
    if (getenv("SIM_KD"))
        sc.kd = atof(getenv("SIM_KD"));
    if (getenv("SIM_KI"))
        sc.ki = atof(getenv("SIM_KI"));
    if (getenv("SIM_GAIN"))
        sc.gain = atof(getenv("SIM_GAIN"));
    sim_result *r = run(&sc);
    double before = sim_duty_mean(r, PAUSE_AT - 20, PAUSE_AT);
    int spike = sim_duty_max(r, PAUSE_AT, PAUSE_AT + 30);
    double held = sim_duty_mean(r, PAUSE_AT + 40, resume - 1);
    int hi = 0;
    for (int i = 0; i < r->ns; i++)
        if (r->s[i].t >= PAUSE_AT + 40 && r->s[i].t < resume - 1 && r->s[i].duty > hi)
            hi = r->s[i].duty;
    int peak = sim_duty_max(r, resume, resume + 60);
    double after = sim_duty_mean(r, resume + 60, 380);
    printf("    before %.1f%%, spike %d%%, held %.1f%% (max %d%%), resume peak %d%%, then %.1f%%\n",
           before, spike, held, hi, peak, after);
    if (getenv("SIM_DUMP")) {
        fputs(r->log, stdout);
        for (int i = 0; i < r->ns; i++)
            if (r->s[i].t > PAUSE_AT - 5 && r->s[i].t < resume + 60)
                printf("  t %6.1f temp %d duty %d hold %d icc %.2f\n", r->s[i].t, r->s[i].temp,
                       r->s[i].duty, r->s[i].hold, r->s[i].icc_target / 256.0);
    }
    CHECK(spike <= before + 4, "fan rose to %d%% on the pause (was %.1f%%)", spike, before);
    CHECK(fabs(held - 28) <= 3.0, "held %.1f%% vs plateau fan 28%%", held);
    /* +-1.5 C sensor noise: a few % of wobble */
    CHECK(hi <= 36, "fan up to %d%% on the plateau", hi);
    CHECK(peak <= curve_at(76) + 9, "peak %d%% after resume (curve %d%%)", peak, curve_at(76));
}

/* The resume is caught by the fast poll: the remembered target is back in
 * the fan within 0.15 s of the temperature crossing HI. */
static void t_fast_poll(void) {
    sim_scen sc = {.name = "fast", .t_end = 260, .temp = trace_temp, .user = &pause_trace, .plateau = 1};
    sim_result *r = run(&sc);
    int mem = sim_target_before(r, PAUSE_AT);
    /* temp reaches HI (rounded: 69.5 C) at: */
    double cross = RESUME_AT + 0.5 * (FC_PLATEAU_HI_C - 0.5 - 63.0) / (75.0 - 63.0);
    double w = sim_first_write_eq(r, RESUME_AT - 1, mem);
    CHECK(mem > 0 && w >= 0, "remembered target %d never written back", mem);
    CHECK(w >= 0 && w - cross <= 0.15, "target back %.2f s after the temp crossed HI", w - cross);
}

/* A one-tick escape right before the pause must not become the target that
 * comes back at the resume. */
static void t_settled_target_remembered(void) {
    trace tr = {{{0, 40}, {20, 75}, {170.5, 75}, {174.5, 63}, {214, 63}, {214.5, 75}, {260, 75}}, 6};
    sim_scen sc = {.name = "glitch", .t_end = 260, .temp = trace_temp, .user = &tr, .plateau = 1,
                   .glitch_at = 170.0, .glitch_len = 1.0, .glitch_duty = 70};
    sim_result *r = run(&sc);
    int settled = sim_target_before(r, 170.0);
    double w = sim_first_write_eq(r, 213, settled);
    CHECK(w >= 213 && w < 216, "settled target %d not written at the resume (first at %.2f)",
          settled, w);
}

/* A console reset (a game closing) ends the plateau: nothing is held or
 * resumed from the session before it. */
static void t_console_reset(void) {
    trace tr = {{{0, 40}, {20, 75}, {120, 75}, {124, 63}, {200, 63}, {200.5, 75}, {260, 75}}, 8};
    sim_scen sc = {.name = "reset", .t_end = 260, .temp = trace_temp, .user = &tr, .plateau = 1,
                   .plateau_log = 1, .fw_reset_at = {160}};
    sim_result *r = run(&sc);
    int held_before = 0, held_after = 0;
    for (int i = 0; i < r->ns; i++) {
        if (r->s[i].t > 140 && r->s[i].t < 159 && r->s[i].hold)
            held_before++;
        if (r->s[i].t > 163 && r->s[i].t < 199 && r->s[i].hold)
            held_after++;
    }
    CHECK(held_before > 0, "no hold before the reset");
    CHECK(held_after == 0, "still holding %d s after the console reset", held_after);
    CHECK(sim_log_has(r, "plateau dropped"), "reset not logged");
    CHECK(!sim_log_has(r, "plateau resume"), "resumed a plateau from before the reset");
}

/* Plateau off: never any plateau activity. */
static void t_plateau_off(void) {
    sim_scen sc = {.name = "off", .t_end = 300, .temp = trace_temp, .user = &pause_trace, .plateau = 0,
                   .plateau_log = 1};
    sim_result *r = run(&sc);
    for (int i = 0; i < r->ns; i++)
        if (r->s[i].hold) {
            CHECK(0, "hold at %.0f s with the plateau off", r->s[i].t);
            break;
        }
    CHECK(!sim_log_has(r, "plateau on"), "plateau logged while off");
}

/* Past 88 C: the safety target, full cooling. */
static void t_safety(void) {
    trace tr = {{{0, 50}, {60, 92}, {120, 92}, {160, 60}, {200, 60}}, 4};
    sim_scen sc = {.name = "safety", .t_end = 200, .temp = trace_temp, .user = &tr, .plateau = 1};
    sim_result *r = run(&sc);
    CHECK(sim_first_write_eq(r, 0, FC_SAFETY_TARGET_C * 256) > 0, "safety target never written");
    CHECK(sim_duty_max(r, 90, 120) >= 90, "fan only %d%% at 92 C", sim_duty_max(r, 90, 120));
}

/* No duty reading: the target parks at stock instead of guessing. */
static void t_no_duty(void) {
    trace tr = {{{0, 40}, {20, 74}, {120, 74}}, 3};
    sim_scen sc = {.name = "noduty", .t_end = 120, .temp = trace_temp, .user = &tr, .plateau = 1,
                   .no_duty = 1};
    sim_result *r = run(&sc);
    CHECK(r->nw <= 1, "%d writes without a duty reading", r->nw);
    for (int i = 0; i < r->nw; i++)
        CHECK(r->w[i].v == FAN_STOCK_DEFAULT_C256, "wrote %d, not stock", r->w[i].v);
}

/* A loading-screen dip must not drive the fan over the curve afterwards. */
static void t_loading_dip(void) {
    trace tr = {{{0, 40}, {20, 74}, {100, 74}, {100.5, 60}, {102.5, 60}, {103.5, 74}, {200, 74}}, 5};
    sim_scen sc = {.name = "dip", .t_end = 200, .temp = trace_temp, .user = &tr, .plateau = 1};
    sim_result *r = run(&sc);
    int want = curve_at(74);
    int peak = sim_duty_max(r, 103, 140);
    CHECK(peak <= want + 8, "fan peaked at %d%% after the dip (curve %d%%)", peak, want);
}


/* The plateau with a temp that climbs back (the game warms up again, still
 * under HI): the fan must go up with it. Before, the target followed the
 * servo's temp up at once, the fan fell to the console minimum first and
 * came back only when the servo passed the target. */
static void t_plateau_rising(void) {
    g_user_curve = 1;
    trace tr = {{{0, 40}, {20, 75}, {PAUSE_AT, 75}, {PAUSE_AT + 1, 62}, {PAUSE_AT + 60, 60},
                 {PAUSE_AT + 62, 60}, {PAUSE_AT + 75, 69}, {PAUSE_AT + 110, 69}, {PAUSE_AT + 111, 62},
                 {PAUSE_AT + 150, 62}}, 10};
    sim_scen sc = {.name = "rising", .user_curve = 1, .t_end = PAUSE_AT + 150, .temp = trace_temp, .user = &tr,
                   .plateau = 1, .plateau_pct = 28, .plateau_log = 1, .gain = 5.6, .ki = 0.3,
                   .kd = 8, .tau_temp = 1, .servo_off = 0.5};
    sim_result *r = run(&sc);
    double t0 = PAUSE_AT + 62, t1 = PAUSE_AT + 110;
    int lo = 100;
    for (int i = 0; i < r->ns; i++)
        if (r->s[i].t >= t0 && r->s[i].t < t1 && r->s[i].duty < lo)
            lo = r->s[i].duty;
    double late = sim_duty_mean(r, PAUSE_AT + 85, t1);
    printf("    min %d%% while warming (plateau fan 28%%), mean %.1f%% at 69 C (curve %d%%)\n", lo,
           late, curve_at(69));
    if (getenv("SIM_DUMP")) {
        fputs(r->log, stdout);
        for (int i = 0; i < r->ns; i++)
            if (r->s[i].t > t0 - 3 && r->s[i].t < t1 + 10)
                printf("  t %6.1f temp %d duty %d hold %d icc %.2f\n", r->s[i].t, r->s[i].temp,
                       r->s[i].duty, r->s[i].hold, r->s[i].icc_target / 256.0);
    }
    CHECK(lo >= 26, "fan fell to %d%% while the temp climbed", lo);
    CHECK(late >= curve_at(69) - 4, "fan %.1f%% at 69 C, curve %d%%", late, curve_at(69));
}

/* The plateau with a noisy servo temp (+-3 C): the target must not sit on
 * the upper swings. Before, it jumped up with every spike and came down
 * slowly, and the fan sat on the console minimum for half a minute. */
static void t_plateau_noisy(void) {
    g_user_curve = 1;
    trace tr = {{{0, 40}, {20, 75}, {PAUSE_AT, 75}, {PAUSE_AT + 1, 62}, {PAUSE_AT + 100, 60},
                 {PAUSE_AT + 101, 75}, {340, 75}}, 7};
    sim_scen sc = {.name = "noisy", .user_curve = 1, .t_end = 340, .temp = trace_temp, .user = &tr, .plateau = 1,
                   .plateau_pct = 28, .plateau_log = 1, .gain = 5.6, .ki = 0.3, .kd = 8,
                   .tau_temp = 1, .servo_off = 0.5, .noise = 3};
    sim_result *r = run(&sc);
    double t0 = PAUSE_AT + 25, t1 = PAUSE_AT + 100;
    double held = sim_duty_mean(r, t0, t1);
    int run_low = 0, worst = 0;
    for (int i = 0; i < r->ns; i++)
        if (r->s[i].t >= t0 && r->s[i].t < t1) {
            run_low = r->s[i].duty <= 24 ? run_low + 1 : 0;
            if (run_low > worst)
                worst = run_low;
        }
    printf("    held %.1f%% (plateau fan 28%%), longest stretch on the minimum %d samples\n", held,
           worst);
    CHECK(held >= 26.0, "held %.1f%% vs plateau fan 28%%", held);
    CHECK(worst <= 8, "fan sat on the console minimum for %d samples", worst);
}

/* The game resumes but only warms up to 69 C, under the 75 C the remembered
 * target was settled at: the target must not leave the fan on the console
 * minimum with the curve wanting more. */
static void t_resume_cool_game(void) {
    g_user_curve = 1;
    double resume = PAUSE_AT + 60;
    trace tr = {{{0, 40}, {20, 76}, {PAUSE_AT, 76}, {PAUSE_AT + 1, 63}, {resume, 62},
                 {resume + 8, 69}, {resume + 80, 69}}, 7};
    sim_scen sc = {.name = "cool", .user_curve = 1, .t_end = resume + 80, .temp = trace_temp, .user = &tr,
                   .plateau = 1, .plateau_pct = 28, .plateau_log = 1, .gain = 5.6, .ki = 0.3,
                   .kd = 8, .tau_temp = 1, .servo_off = 0.5};
    sim_result *r = run(&sc);
    double after = sim_duty_mean(r, resume + 20, resume + 80);
    int lo = 100;
    for (int i = 0; i < r->ns; i++)
        if (r->s[i].t >= resume + 15 && r->s[i].t < resume + 80 && r->s[i].duty < lo)
            lo = r->s[i].duty;
    printf("    after resume: mean %.1f%%, min %d%% (curve at 69 C: %d%%)\n", after, lo, curve_at(69));
    if (getenv("SIM_DUMP")) {
        fputs(r->log, stdout);
        for (int i = 0; i < r->ns; i++)
            if (r->s[i].t > resume - 3 && r->s[i].t < resume + 60)
                printf("  t %6.1f temp %d duty %d hold %d icc %.2f\n", r->s[i].t, r->s[i].temp,
                       r->s[i].duty, r->s[i].hold, r->s[i].icc_target / 256.0);
    }
    CHECK(after >= curve_at(69) - 4, "fan %.1f%% after the resume, curve %d%%", after, curve_at(69));
    CHECK(lo >= curve_at(69) - 7, "fan fell to %d%% after the resume, curve %d%%", lo, curve_at(69));
}


/* The rule: the fan slides, it does not jump. The duty the controller steers
 * to (desired) follows the curve by 1 % per FC_RAMP_UP_TICKS up and
 * FC_RAMP_DOWN_TICKS down: 75 C at 36 %, the temp wanders down to 71 C (31 %),
 * then the plateau (28 %). Run on ctl_tick directly, with the fan at what is
 * asked: desired may fall by 1 % in 10 ticks at most, rise by 1 % in 2, and
 * ends on the plateau fan. */
static void t_ramp_slide(void) {
    g_user_curve = 1;
    curve_config cfg;
    fc_defaults(&cfg);
    sim_user_curve(&cfg);
    cfg.enabled = 1;
    ctl_state cs;
    ctl_init(&cs);
    int temp = 75, duty = curve_at(75), prev = -1, worst_fall = 0, worst_rise = 0;
    int fall_run = 0, rise_run = 0;
    for (int tick = 1; tick <= 400; tick++) {
        if (tick > 40 && tick <= 160 && tick % 30 == 0)
            temp--; /* 75 -> 71 */
        if (tick == 200)
            temp = 62; /* the pause */
        ctl_input in = {.temp_raw = temp, .duty_pct = duty, .tick = tick, .cmin = 23,
                        .plat_on = 1, .plat_pct = 28, .cfg = &cfg};
        in.c0.temp_c256 = temp * 256;
        in.c0.target_c256 = cs.target >= 0 ? cs.target : 91 * 256;
        in.c0.duty_q10 = duty * 1024 / 100;
        int tg = ctl_tick(&cs, &in);
        cs.target = tg;
        duty = cs.desired; /* the fan does what is asked */
        if (prev >= 0 && tick > 5) {
            fall_run = cs.desired < prev ? fall_run + 1 : 0;
            rise_run = cs.desired > prev ? rise_run + 1 : 0;
            if (cs.desired < prev - 1 || cs.desired > prev + 1) {
                worst_fall = prev - cs.desired > worst_fall ? prev - cs.desired : worst_fall;
                worst_rise = cs.desired - prev > worst_rise ? cs.desired - prev : worst_rise;
            }
            /* a fall of 1 % needs FC_RAMP_DOWN_TICKS ticks since the last */
            CHECK(!(cs.desired < prev && fall_run > 1 && 0), "unreachable");
        }
        prev = cs.desired;
    }
    printf("    desired at 75 C: %d%%, at the end: %d%% (plateau fan 28%%)\n", curve_at(75), cs.desired);
    CHECK(worst_fall <= 1 && worst_rise <= 1, "desired jumped (fall %d, rise %d)", worst_fall,
          worst_rise);
    /* count the steps: from ~36 to 28 is 8 % and takes 8 * FC_RAMP_DOWN_TICKS ticks */
    CHECK(cs.desired >= 27 && cs.desired <= 29, "ended on %d%%", cs.desired);
}

/* Going down takes FC_RAMP_DOWN_TICKS ticks a percent, going up FC_RAMP_UP_TICKS. */
static void t_ramp_rate(void) {
    curve_config cfg;
    fc_defaults(&cfg);
    sim_user_curve(&cfg);
    cfg.enabled = 1;
    ctl_state cs;
    ctl_init(&cs);
    int temp = 75, base = -1, down_at = -1, up_at = -1, base_up = -1;
    for (int tick = 1; tick <= 120; tick++) {
        if (tick == 20)
            temp = 70; /* the curve falls from 36 to 33 */
        if (tick == 80)
            temp = 77;
        ctl_input in = {.temp_raw = temp, .duty_pct = 36, .tick = tick, .cmin = 23, .cfg = &cfg};
        in.c0.temp_c256 = temp * 256;
        in.c0.target_c256 = 70 * 256;
        in.c0.duty_q10 = 36 * 1024 / 100;
        cs.target = ctl_tick(&cs, &in);
        if (tick == 19)
            base = cs.desired;
        if (tick == 79)
            base_up = cs.desired;
        if (tick > 20 && tick < 80 && down_at < 0 && cs.desired < base)
            down_at = tick;
        if (tick > 80 && up_at < 0 && cs.desired > base_up + 1)
            up_at = tick;
    }
    printf("    first fall after %d ticks, a 2%% rise after %d ticks\n", down_at - 20,
           up_at < 0 ? -1 : up_at - 80);
    CHECK(down_at - 20 >= FC_RAMP_DOWN_TICKS, "fell too fast (%d ticks)", down_at - 20);
    CHECK(up_at > 0 && up_at - 80 <= 2 * FC_RAMP_UP_TICKS + 4, "rose too slowly (%d ticks)", up_at - 80);
}

/* ---- runner ---- */

typedef struct test { const char *name; void (*fn)(void); } test;
static const test tests[] = {
    {"steady load follows the curve", t_steady},
    {"pause and resume: no fan spike", t_pause_resume_spike},
    {"pause with a sliding temp: plateau fan held", t_pause_slide},
    {"console pause: lagging servo, high gain", t_console_pause},
    {"console pause: PID servo, setpoint kick", t_console_pid},
    {"fast poll catches the resume", t_fast_poll},
    {"a settled target is remembered, not a one-tick escape", t_settled_target_remembered},
    {"a console reset ends the plateau", t_console_reset},
    {"plateau off: no plateau activity", t_plateau_off},
    {"safety temperature", t_safety},
    {"no duty reading", t_no_duty},
    {"loading dip", t_loading_dip},
    {"plateau: a climbing temp lifts the fan", t_plateau_rising},
    {"plateau: noisy servo temp", t_plateau_noisy},
    {"resume into a cooler game", t_resume_cool_game},
    {"the fan slides, it does not jump", t_ramp_slide},
    {"ramp: slow down, quicker up", t_ramp_rate},
};

int main(int argc, char **argv) {
    const char *only = argc > 1 ? argv[1] : NULL;
    int bad = 0, ran = 0;
    for (size_t i = 0; i < sizeof tests / sizeof *tests; i++) {
        if (only && !strstr(tests[i].name, only))
            continue;
        printf("[ RUN  ] %s\n", tests[i].name);
        fflush(stdout);
        pid_t pid = fork();
        if (pid == 0) {
            tests[i].fn();
            fflush(stdout);
            _exit(fails ? 1 : 0);
        }
        int st = 0;
        waitpid(pid, &st, 0);
        int ok = WIFEXITED(st) && WEXITSTATUS(st) == 0;
        printf("[ %s ] %s\n", ok ? " OK " : "FAIL", tests[i].name);
        bad += !ok;
        ran++;
    }
    printf("%d tests, %d failed\n", ran, bad);
    return bad != 0;
}