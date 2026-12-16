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

static int curve_at(int temp_c) {
    curve_config c;
    fc_defaults(&c);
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
        if (r->s[i].t >= PAUSE_AT + 30 && r->s[i].t < resume - 1 && r->s[i].duty < lo)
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
    /* the landing (30 s); after it the normal loop, which hunts a few %
     * over the curve against an integrating servo */
    int peak = sim_duty_max(r, resume, resume + 31);
    double after = sim_duty_mean(r, resume + 31, 380);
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
    /* the fast poll restores the target at HI + hysteresis now, a few C later */
    CHECK(peak <= curve_at(76) + 8, "peak %d%% on the landing (curve %d%%)", peak, curve_at(76));
    CHECK(fabs(after - curve_at(76)) <= 4, "%.1f%% after the landing (curve %d%%)", after,
          curve_at(76));
}

/* The third console log: a noisy servo temp (+-3 C from the sensor) on the
 * plateau left the fan on the console minimum for half a minute ("the temp
 * rises, the fan first drops, then adds"), and a game that warms up slowly
 * after the pause (68-70 C under the remembered 73 C) left it there too
 * ("after the plateau it drops to low"). */
static trace warm_pause = {{{0, 40}, {20, 76}, {PAUSE_AT, 76}, {PAUSE_AT + 1, 62},
                            {PAUSE_AT + 60, 60}, {PAUSE_AT + 70, 66}, {PAUSE_AT + 130, 76},
                            {420, 76}}, 8};

static void t_noisy_slow_resume(void) {
    sim_scen sc = {.name = "warm", .t_end = 420, .temp = trace_temp, .user = &warm_pause,
                   .plateau = 1, .plateau_pct = 28, .plateau_log = 1, .gain = 6, .ki = 0.2,
                   .kd = 4, .tau_temp = 1, .servo_off = 0.5, .noise = 2.5};
    sim_result *r = run(&sc);
    double held = sim_duty_mean(r, PAUSE_AT + 20, PAUSE_AT + 60);
    /* the longest run on the console minimum while the curve wants more */
    double run_s = 0, best = 0, prev = -1;
    for (int i = 0; i < r->ns; i++) {
        double t = r->s[i].t;
        /* the plateau and the landing (the temp is back at 70 C ~80 s in,
         * the landing is 30 s at most); after it the normal loop and its
         * jump guard, which this sensor noise sets off */
        if (t < PAUSE_AT + 20 || t > PAUSE_AT + 112)
            continue;
        int want = t < PAUSE_AT + 60 ? 28 : curve_at(r->s[i].temp);
        if (r->s[i].duty <= 24 && want >= 28)
            run_s += prev < 0 ? 0 : t - prev;
        else
            run_s = 0;
        if (run_s > best)
            best = run_s;
        prev = t;
    }
    double after = sim_duty_mean(r, PAUSE_AT + 150, 420);
    printf("    held %.1f%%, longest on the minimum %.0f s, then %.1f%% (curve %d%%)\n", held, best,
           after, curve_at(76));
    if (getenv("SIM_DUMP")) {
        fputs(r->log, stdout);
        for (int i = 0; i < r->ns; i++)
            if (r->s[i].t > PAUSE_AT - 5)
                printf("  t %6.1f temp %d duty %d hold %d icc %.2f\n", r->s[i].t, r->s[i].temp,
                       r->s[i].duty, r->s[i].hold, r->s[i].icc_target / 256.0);
    }
    CHECK(fabs(held - 28) <= 3, "held %.1f%% vs plateau fan 28%%", held);
    CHECK(best <= 12, "%.0f s on the console minimum with more wanted", best);
    CHECK(fabs(after - curve_at(76)) <= 4, "%.1f%% after (curve %d%%)", after, curve_at(76));
}

/* The fourth console log: a game running right at the plateau's upper
 * bound (67-70 C) flipped the plateau on and off every second, each resume
 * dropped the target ~6 C to a stale remembered one and the fan climbed to
 * 53 % with the curve at 33 %. */
static trace at_hi = {{{0, 40}, {20, 72}, {60, 72}, {70, 68.5}, {300, 68.5}}, 5};

static void t_game_at_hi(void) {
    sim_scen sc = {.name = "at_hi", .t_end = 300, .temp = trace_temp, .user = &at_hi,
                   .plateau = 1, .plateau_pct = 30, .plateau_log = 1, .gain = 6, .ki = 0.2,
                   .kd = 4, .tau_temp = 1, .servo_off = 0.5, .noise = 1.5};
    sim_result *r = run(&sc);
    double m = sim_duty_mean(r, 120, 300);
    int hi = sim_duty_max(r, 120, 300);
    printf("    mean %.1f%%, max %d%% (curve %d%%), plateau %s\n", m, hi, curve_at(68),
           sim_log_has(r, "plateau fan") ? "started" : "never started");
    CHECK(!sim_log_has(r, "plateau fan"), "the plateau started with the game at 67-70 C");
    CHECK(fabs(m - curve_at(68)) <= 4, "mean %.1f%% vs curve %d%%", m, curve_at(68));
}

/* The fifth console log: after a short pause the game climbed back 70 ->
 * 78 C over ~25 s; the landing chased the servo's temp up (target 69.6 ->
 * 76.1 C) and the fan sat on the console minimum the whole 30 s with
 * 33-38 % wanted. */
static trace climb_back = {{{0, 40}, {20, 71}, {PAUSE_AT, 71}, {PAUSE_AT + 1, 60},
                           {PAUSE_AT + 14, 58}, {PAUSE_AT + 15, 70}, {PAUSE_AT + 42, 78},
                           {320, 78}}, 8};

/* The user's curve from the console log: steeper than the default one. */
static const curve_point user_curve[] = {{50, 13}, {55, 24}, {60, 26}, {65, 29},
                                         {70, 33}, {74, 34}, {77, 37}, {80, 40}};
#define USER_N ((int)(sizeof user_curve / sizeof *user_curve))

static int user_at(int temp_c) {
    curve_config c;
    fc_defaults(&c);
    c.points_count = USER_N;
    memcpy(c.points, user_curve, sizeof user_curve);
    fc_sanitize(&c);
    return fc_evaluate(&c, temp_c);
}

static void t_climb_back(void) {
    double resume = PAUSE_AT + 15;
    sim_scen sc = {.points = user_curve, .points_count = USER_N, .name = "climb", .t_end = 320, .temp = trace_temp, .user = &climb_back,
                   .plateau = 1, .plateau_pct = 30, .plateau_log = 1, .gain = 5, .ki = 0.5,
                   .int_min = -30, .tau_temp = 1, .servo_off = 0.5, .noise = 1};
    const char *e;
    if ((e = getenv("SIM_GAIN"))) sc.gain = atof(e);
    if ((e = getenv("SIM_KI"))) sc.ki = atof(e);
    if ((e = getenv("SIM_KD"))) sc.kd = atof(e);
    if ((e = getenv("SIM_OFF"))) sc.servo_off = atof(e);
    if ((e = getenv("SIM_NOISE"))) sc.noise = atof(e);
    if ((e = getenv("SIM_TAU"))) sc.tau_temp = atof(e);
    if ((e = getenv("SIM_IMIN"))) sc.int_min = atof(e);
    sim_result *r = run(&sc);
    double land = sim_duty_mean(r, resume + 8, resume + 30);
    int lo_run = 0, run_n = 0;
    for (int i = 0; i < r->ns; i++) {
        if (r->s[i].t < resume || r->s[i].t > resume + 30)
            continue;
        run_n = r->s[i].duty <= 24 ? run_n + 1 : 0;
        if (run_n > lo_run)
            lo_run = run_n;
    }
    int peak = sim_duty_max(r, resume, resume + 40);
    printf("    landing %.1f%% (curve %d-%d%%), longest on the minimum %d s, peak %d%%\n", land,
           user_at(70), user_at(78), lo_run, peak);
    if (getenv("SIM_DUMP")) {
        fputs(r->log, stdout);
        for (int i = 0; i < r->ns; i++)
            if (r->s[i].t > PAUSE_AT - 5 && r->s[i].t < resume + 60)
                printf("  t %6.1f temp %d duty %d hold %d icc %.2f\n", r->s[i].t, r->s[i].temp,
                       r->s[i].duty, r->s[i].hold, r->s[i].icc_target / 256.0);
    }
    /* the plateau now waits FC_PLATEAU_EXIT_TICKS s at HI before it ends
     * (the top hysteresis), and its target sits at the temp meanwhile */
    CHECK(lo_run <= 13, "%d s on the console minimum on the landing", lo_run);
    CHECK(land >= user_at(70) - 4, "landing %.1f%% vs curve %d%%", land, user_at(70));
    CHECK(peak <= user_at(78) + 8, "peak %d%% (curve %d%%)", peak, user_at(78));
}

/* The resume is caught by the fast poll: the remembered target is back in
 * the fan within 0.15 s of the temperature crossing HI. */
/* A game whose load swings 62..72 C every 8 s (the console log of 09:29):
 * the plateau used to start and end ten times in a minute, each end moving
 * the target. With the hysteresis on top it starts once and holds. */
static double flap_temp(double t, void *u) {
    (void)u;
    if (t < 20)
        return 40 + 32 * t / 20;
    if (t < 100) {
        double p = fmod(t - 20, 8);
        if (p < 4)
            return 72;
        if (p < 5)
            return 72 - 10 * (p - 4);
        if (p < 7)
            return 62;
        return 62 + 10 * (p - 7);
    }
    return 75;
}

static int count_str(const char *s, const char *pat) {
    int n = 0;
    for (; s && (s = strstr(s, pat)); s++)
        n++;
    return n;
}

static void t_flap(void) {
    sim_scen sc = {.name = "flap", .t_end = 200, .temp = flap_temp, .plateau = 1, .plateau_log = 1};
    sim_result *r = run(&sc);
    int on = count_str(r->log, "plateau fan");
    int tg = count_str(r->log, "plateau resume");
    double mean = sim_duty_mean(r, 40, 100);
    printf("    plateau started %d times, resumed %d times, fan mean %.1f%% in the swinging\n", on, tg, mean);
    if (getenv("SIM_DUMP"))
        fputs(r->log, stdout);
    CHECK(on <= 2, "plateau started %d times", on);
    CHECK(tg <= 2, "plateau resumed %d times", tg);
}

/* A game paused for 7 s and resumed for 12 s, three times over (the console
 * log of 14:51): the fan under the curve for the whole of a resume, at
 * 75-80 C with the fan on 25-28% where the curve says 37-39%. */
static trace toggle_trace = {{{0, 40}, {20, 75}, {100, 75}, {103, 63}, {110, 63}, {110.5, 77},
                              {122, 78}, {123, 63}, {131, 63}, {131.5, 78}, {143, 78},
                              {144, 63}, {151, 63}, {151.5, 78}, {200, 78}}, 15};

/* A game starting from idle (log 02:30:01): the temp jumps from 53 to 68 C in a
 * second, the target was far under it and the escape puts it up at once; with
 * a servo that kicks against a setpoint step the fan fell to the minimum for
 * 5 s at 68 C. The target goes up in steps and the fan stays up. */
static void t_start(void) {
    trace tr = {{{0, 45}, {20, 62}, {60, 62}, {61, 69}, {62, 70}, {120, 72}}, 6};
    sim_scen sc = {.points = user_curve, .points_count = USER_N, .name = "start", .t_end = 120,
                   .temp = trace_temp, .user = &tr, .plateau = 1, .plateau_pct = 30,
                   .plateau_log = 1, .gain = 8, .ki = 0.5, .kd = 2, .int_min = -30, .tau_temp = 1,
                   .servo_off = 0.5, .noise = 1};
    if (getenv("SIM_KD"))
        sc.kd = atof(getenv("SIM_KD"));
    sim_result *r = run(&sc);
    int low = 0, peak = 0;
    for (int i = 0; i < r->ns; i++)
        if (r->s[i].t >= 62 && r->s[i].t < 80) {
            if (r->s[i].duty <= 26)
                low++;
            if (r->s[i].duty > peak)
                peak = r->s[i].duty;
        }
    printf("    %d s at <= 26%% after the start (curve %d%%), peak %d%%\n", low, user_at(70), peak);
    if (getenv("SIM_DUMP"))
        for (int i = 0; i < r->ns; i++)
            if (r->s[i].t > 58 && r->s[i].t < 85)
                printf("  t %6.1f temp %d duty %d icc %.2f\n", r->s[i].t, r->s[i].temp,
                       r->s[i].duty, r->s[i].icc_target / 256.0);
    CHECK(low <= 3, "%d s at the minimum right after the start", low);
    /* the surge from the idle target far under the temp is the servo's own
     * (log: 37 %); only a runaway is caught here */
    CHECK(peak <= user_at(70) + 25, "peak %d%% after the start (curve %d%%)", peak, user_at(70));
}

/* A menu flick: the temp drops for 2 s and is back (log 20:18:57,
 * 20:20:19). The plateau does not start (its kick would only add to the
 * dip, which the servo follows on its own), and nothing goes over the curve. */
static void t_flick(void) {
    trace tr = {{{0, 40}, {20, 75}, {100, 75}, {101, 63}, {102.5, 63}, {103, 75}, {160, 75}}, 7};
    sim_scen sc = {.points = user_curve, .points_count = USER_N, .name = "flick", .t_end = 160,
                   .temp = trace_temp, .user = &tr, .plateau = 1, .plateau_pct = 30,
                   .plateau_log = 1, .gain = 8, .ki = 0.5, .int_min = -30, .tau_temp = 1,
                   .servo_off = 0.5, .noise = 1};
    sim_result *r = run(&sc);
    int held = 0, lo = 100, peak = 0;
    for (int i = 0; i < r->ns; i++) {
        if (r->s[i].t >= 99 && r->s[i].t < 130) {
            held += r->s[i].hold;
            if (r->s[i].duty < lo)
                lo = r->s[i].duty;
            if (r->s[i].duty > peak)
                peak = r->s[i].duty;
        }
    }
    printf("    plateau ticks %d, fan %d..%d%% (curve %d%%)\n", held, lo, peak, user_at(75));
    CHECK(held == 0, "the plateau started on a 2 s dip (%d ticks)", held);
    CHECK(peak <= user_at(75) + 8, "peak %d%% on the dip (curve %d%%)", peak, user_at(75));
}

static void t_toggle(void) {
    sim_scen sc = {.points = user_curve, .points_count = USER_N, .name = "toggle", .t_end = 200,
                   .temp = trace_temp, .user = &toggle_trace, .plateau = 1, .plateau_pct = 30,
                   .plateau_log = 1, .gain = 8, .ki = 0.5, .int_min = -30, .tau_temp = 1,
                   .servo_off = 0.5, .noise = 1};
    if (getenv("SIM_KD"))
        sc.kd = atof(getenv("SIM_KD"));
    sim_result *r = run(&sc);
    static const double res[3] = {110.5, 131.5, 151.5};
    double low = 0, worst = 100;
    int peak = 0;
    for (int k = 0; k < 3; k++) {
        double m = sim_duty_mean(r, res[k] + 4, res[k] + 12);
        if (k == 0 || m < worst)
            worst = m;
        for (int i = 0; i < r->ns; i++)
            if (r->s[i].t >= res[k] + 4 && r->s[i].t < res[k] + 12 && r->s[i].duty <= 28)
                low += 1;
        int pk = sim_duty_max(r, res[k], res[k] + 14);
        if (pk > peak)
            peak = pk;
    }
    printf("    worst resume mean %.1f%% (curve %d%%), %.0f samples at <= 28%% in the resumes, peak %d%%\n",
           worst, user_at(78), low, peak);
    if (getenv("SIM_DUMP")) {
        fputs(r->log, stdout);
        for (int i = 0; i < r->ns; i++)
            if (r->s[i].t > 98 && r->s[i].t < 160)
                printf("  t %6.1f temp %d duty %d hold %d icc %.2f\n", r->s[i].t, r->s[i].temp,
                       r->s[i].duty, r->s[i].hold, r->s[i].icc_target / 256.0);
    }
    CHECK(worst >= user_at(78) - 8, "a resume's fan %.1f%% vs curve %d%%", worst, user_at(78));
    CHECK(low <= 3, "%.0f samples on the low side at a hot servo", low);
    CHECK(peak <= user_at(78) + 8, "peak %d%% (curve %d%%)", peak, user_at(78));
}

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

/* ---- runner ---- */

typedef struct test { const char *name; void (*fn)(void); } test;
static const test tests[] = {
    {"steady load follows the curve", t_steady},
    {"pause and resume: no fan spike", t_pause_resume_spike},
    {"pause with a sliding temp: plateau fan held", t_pause_slide},
    {"console pause: lagging servo, high gain", t_console_pause},
    {"console pause: PID servo, setpoint kick", t_console_pid},
    {"noisy servo, slow warm-up after the pause", t_noisy_slow_resume},
    {"game at 67-70 C: no plateau flapping", t_game_at_hi},
    {"climb back after a pause: landing adds fan", t_climb_back},
    {"plateau stays on while the load swings across HI", t_flap},
    {"game start from idle: the fan stays up", t_start},
    {"menu flick: no plateau on a 2 s dip", t_flick},
    {"quick pause/resume toggling: the fan stays with the curve", t_toggle},
    {"fast poll catches the resume", t_fast_poll},
    {"a settled target is remembered, not a one-tick escape", t_settled_target_remembered},
    {"a console reset ends the plateau", t_console_reset},
    {"plateau off: no plateau activity", t_plateau_off},
    {"safety temperature", t_safety},
    {"no duty reading", t_no_duty},
    {"loading dip", t_loading_dip},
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