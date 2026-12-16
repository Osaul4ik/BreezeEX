#include "control.h"
#include "ctl_core.h"
#include "guardctl.h"
#include "history.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* The decisions are in ctl_core.c (no I/O, testable on a host); this file
 * reads the sensors, takes the lock, talks to the ICC and sleeps. */

volatile sig_atomic_t g_running = 1;

/* The four servo channels, every other tick. The console's minimum fan
 * speed (13% in the menus, 23% while a game runs) is what a channel asks
 * for while it sits well below its own target, and at least one channel
 * (the intake one, target 100 C) always idles there. */
static int read_channels(app_state *st) {
    fan_channel ch[FAN_CHANNELS];
    if (fan_channels(ch) == 0)
        return 0;
    int floor_q10 = -1;
    for (int i = 0; i < FAN_CHANNELS; i++)
        if (ch[i].duty_q10 >= 0 && ch[i].temp_c256 >= 0 && ch[i].target_c256 >= 0 &&
            ch[i].temp_c256 < ch[i].target_c256 - C256(3) &&
            (floor_q10 < 0 || ch[i].duty_q10 < floor_q10))
            floor_q10 = ch[i].duty_q10;
    app_lock(st);
    memcpy(st->ch, ch, sizeof ch);
    if (floor_q10 >= 0)
        st->console_min = (floor_q10 * 100 + 512) / 1024;
    app_unlock(st);
    return 1;
}

/* A line a tick around a pause, a resume and a load change, for working
 * out what the ICC does with the target: from a dip, the plateau, the
 * landing after it, the jump guard or a temp step of FC_TRACE_STEP_C, to
 * FC_TRACE_AFTER_TICKS after. Columns: CPU and SoC temps; the servo's own
 * temp, the target it holds and the duty it asks for (channel 0, "*" when
 * the reading is a tick old); the fan, its median, the duty wanted and the
 * console minimum; the target read back at the tick's start and the one
 * Breeze holds after it (a "!" when it was written this tick); the learned
 * gain; the state: P plateau, L landing, D dip hold, G jump guard. */
#define FC_TRACE_AFTER_TICKS 90
#define FC_TRACE_STEP_C 3

static void c256_str(char *b, int n, int v) {
    if (v < 0)
        snprintf(b, n, "-");
    else
        snprintf(b, n, "%d.%02d", v / 256, (v % 256) * 100 / 256);
}

static void trace_tick(const ctl_state *cs, const ctl_input *in, const fan_sample *s, int fresh,
                       int readback, int wrote) {
    char sv[16], tg[16], rb[16], nt[16];
    c256_str(sv, sizeof sv, in->c0.temp_c256);
    c256_str(tg, sizeof tg, in->c0.target_c256);
    c256_str(rb, sizeof rb, readback);
    c256_str(nt, sizeof nt, cs->target);
    /* the guard's flag stays set through the plateau and the landing, which
     * do not run it: shown only when it is in charge */
    const char *guard_s = cs->guard_on ? "G" : "";
#if FC_PLATEAU_HOLD
    if (cs->plat_fast || cs->resume_n > 0)
        guard_s = "";
#endif
    int ch_pct = in->c0.duty_q10 >= 0 ? (in->c0.duty_q10 * 100 + 512) / 1024 : -1;
    fc_log("trace: cpu %d soc %d | servo %s%s tgt %s ask %d%% | fan %d%% f %d%% want %d%% min %d%% | "
           "held %s now %s%s | gain %d.%d (p %d.%d) | %s%s%s%s",
           s->cpu_c, s->soc_c, sv, fresh ? "" : "*", tg, ch_pct, s->duty_pct, cs->duty_f,
           cs->desired, in->cmin, rb, nt, wrote ? "!" : "", cs->gain_x16 / 16,
           (cs->gain_x16 % 16) * 10 / 16, cs->gain_p_x16 / 16, (cs->gain_p_x16 % 16) * 10 / 16,
#if FC_PLATEAU_HOLD
           cs->ph.holding ? "P" : "", cs->resume_n > 0 ? "L" : "",
#else
           "", "",
#endif
           cs->dip_hold > 0 ? "D" : "", guard_s);
}

/* Stock learning. The firmware loads its own channel-0 target (91 C on a
 * CFI-2116, 86 C in one pattern bank) when a game starts or closes; Breeze
 * sees that as the target changing away from what it wrote (a reset). It
 * only does that on a pattern switch, so a value that comes back within
 * seconds is another tool writing the fan (drakmor's fan_target re-asserts
 * 85 C every 2 s), and so is one the firmware never uses (fan_stock_ok). A
 * reset that is neither is a sighting: the firmware's value for the current
 * pattern, used as this session's stock; two in a row with the same value
 * go to stock.conf (which a firmware update can change). The value read at
 * start is not one: it can be a leftover from another tool or a killed
 * Breeze. Ticks are about a second (sleep(1) plus the reads). */
#define RESET_GAP_TICKS 30
#define OTHER_LOG_TICKS 60

static int s_reset_tick = -1; /* tick of the previous reset */
static int s_other_tick = -1; /* last "something else" line */
static int s_seen = -1, s_seen_n; /* last sighting, how many in a row */

/* 1 if this reset is a sighting; 2 if it is also the one to save. */
static int reset_seen(int c256, int tick) {
    int gap = s_reset_tick < 0 || tick - s_reset_tick >= RESET_GAP_TICKS;
    s_reset_tick = tick;
    if (!gap || !fan_stock_ok(c256)) {
        if (s_other_tick < 0 || tick - s_other_tick >= OTHER_LOG_TICKS) {
            /* the firmware's own value again within seconds is its pattern
             * switching (the minimum 10 <-> 23 %, log 02:29), not a tool */
            if (fan_stock_known() && c256 == fan_stock_c256())
                fc_log("ctl: the console reset the fan target to %d.%02dC again", c256 / 256,
                       (c256 % 256) * 100 / 256);
            else
                fc_log("ctl: something else keeps setting the fan target (%d.%02dC)",
                       c256 / 256, (c256 % 256) * 100 / 256);
            s_other_tick = tick;
        }
        return 0;
    }
    fc_log("ctl: the console reset the fan target to %d.%02dC", c256 / 256,
           (c256 % 256) * 100 / 256);
    s_seen_n = c256 == s_seen ? s_seen_n + 1 : 1;
    s_seen = c256;
    return s_seen_n >= 2 && c256 != fan_stock_saved() ? 2 : 1;
}

int fc_fan_restore_locked(app_state *st) {
    int ours = g_last_c256, prev = g_prev_c256; /* what breeze.lock says */
    int r = 0;
    if (ours >= 0 || prev >= 0) {
        r = fan_restore_stock_if_ours(ours, prev);
        if (r < 0) /* couldn't read or write: write it */
            r = fan_set_target_c256(fan_stock_c256()) == 0 ? 1 : -1;
    }
    st->current_setpoint = -1;
    /* A failed restore keeps the record: the next tick, the exit path, the
     * guard or the crash handler try again. */
    if (r >= 0) {
        st->last_c256 = -1;
        fc_lock_note_target(-1);
    }
    return r;
}

/* Closed loop: every second, read temp + real fan duty, look up the desired
 * duty, and steer the ICC target up/down until they match (ctl_tick decides;
 * see ctl_core.h). The ICC target is a temperature the firmware controller
 * cools toward; lower target = more fan. Values above the current
 * temperature mean "no action" (stock). The demand uses an EMA-smoothed
 * temperature (bursty loads must not jerk it), and stepping is trend-gated
 * with cooldowns because the ICC's duty response lags several seconds and
 * arrives steep. */
void *fc_control_loop(void *arg) {
    app_state *st = arg;
    int rewrite_tick = 0;
    int tick = 0;
    int retry_logged = 0;
    int logged_target = -1; /* the last target written to the log */
    int trace_left = 0;     /* ticks of trace lines still to write */
    int trace_temp = -1;    /* the temp a step is measured from */
#if FC_PLATEAU_HOLD
    int fast_prev = -1;     /* the fast poll's reading before */
    int fast_n = 0;         /* the fast poll's reading count, for spacing the band's writes */
    int band_n = -1000;     /* ... and the reading of the band's last write */
#endif
    ctl_state cs;
    ctl_init(&cs);

    /* What the ICC holds before Breeze writes anything: the firmware's
     * stock target, unless another tool (or a killed Breeze) left one. */
    int boot = fan_target_c256();
    if (boot >= 0)
        fc_log("ctl: fan target at start %d.%02dC, stock %s %d.%02dC", boot / 256,
               (boot % 256) * 100 / 256, fan_stock_known() ? "learned" : "assumed",
               fan_stock_c256() / 256, (fan_stock_c256() % 256) * 100 / 256);

    while (g_running) {
#if FC_PLATEAU_HOLD
        if (cs.plat_fast) {
            /* Plateau: only the temperature, FC_PLATEAU_FAST_HZ times a
             * second, for one second. At/over HI (the game resumed) the
             * remembered target goes back at once, before the ICC answers
             * the jump with a fan spike; the full tick below follows. */
            int fl_n = 0, fl_lo = 0, fl_hi = 0, fl_last = 0;
            for (int i = 0; i < FC_PLATEAU_FAST_HZ && g_running; i++) {
                usleep(1000000 / FC_PLATEAU_FAST_HZ);
                int t = fan_read_temp_c();
                fast_n++;
                /* the climb back, as the fast poll sees it: one line a
                 * second (lowest, highest, last) after the loop */
                if (t >= FC_PLATEAU_HI_C - 6) {
                    if (fl_n == 0 || t < fl_lo)
                        fl_lo = t;
                    if (fl_n == 0 || t > fl_hi)
                        fl_hi = t;
                    fl_last = t;
                    fl_n++;
                }
                int prev_t = fast_prev;
                fast_prev = t;
                /* never down: a target dropped at once kicks the fan up */
                if (t < FC_PLATEAU_HI_C || cs.ph.target < 0 || cs.target >= cs.ph.target)
                    continue;
                /* one reading is noise at any height (a 73 among 67-70 put
                 * the target back with the plateau still on: log 14:54:44,
                 * the fan on the minimum for a second at 72 C) */
                if (prev_t < FC_PLATEAU_HI_C)
                    continue;
                int put = cs.ph.target;
                /* in the band under HI + hysteresis the plateau stays on and
                 * steers on; the target goes back from HI + hysteresis up.
                 * The load jumping in (the game out of the menu) would run
                 * the fan to 50 % on the plateau's low target for the 1-3 s
                 * until the full tick: the target goes a degree under the
                 * temp at once, the fan then wants about the plateau's. */
                int band = t < FC_PLATEAU_HI_C + FC_PLATEAU_EXIT_HYST_C;
                if (band) {
                    /* the fast reading is noisy (a menu's 64..70 C within a
                     * second): only two in a row at/over HI are a jump, and
                     * the lower of the two is the temp */
                    /* under it by the plateau fan's worth at the learned
                     * gain (2..3 C): a degree let the fan fall from 31 % to
                     * the minimum for 3 s (log 11:02:01), the servo's temp
                     * being under the CPU's */
                    int off = 512;
                    app_lock(st);
                    int pp = st->cfg.plateau_pct, cm = st->console_min;
                    app_unlock(st);
                    if (cs.gain_p_x16 > 0 && cm >= 0 && pp > cm)
                        off = (pp - cm) * 256 * 16 / cs.gain_p_x16;
                    if (off < 512)
                        off = 512; /* the servo reads 1-2 C under the CPU's */
                    if (off > 768)
                        off = 768;
                    put = (t < prev_t ? t : prev_t) * 256 - off;
                    if (put > cs.ph.target)
                        put = cs.ph.target;
                    if (put <= cs.target + 128)
                        continue;
                    /* the target up by 7 C at once dropped the fan to the
                     * minimum for 5 s with the temp at 70-72 C (log 02:00:25):
                     * the servo answers a step with a kick against it, as it
                     * does for a step down. In steps, spaced. */
                    if (fast_n - band_n < FC_PLATEAU_BAND_GAP)
                        continue;
                    if (put - cs.target > FC_PLATEAU_BAND_STEP_C256)
                        put = cs.target + FC_PLATEAU_BAND_STEP_C256;
                    band_n = fast_n;
                }
                int still_on, rc = 0;
                app_lock(st);
                still_on = st->cfg.enabled && !st->stopping;
                if (still_on) {
                    fc_lock_note_target(put);
                    rc = fan_set_target_c256(put);
                    st->current_setpoint = rc == 0 ? put : -1;
                    if (rc == 0)
                        st->last_c256 = put;
                    else
                        fc_lock_note_failed(st->last_c256);
                }
                app_unlock(st);
                if (still_on && rc == 0) {
                    cs.target = put;
                    if (cs.plat_log)
                        fc_log(band ? "ctl: plateau band at %dC, target up to %d.%02dC"
                                    : "ctl: plateau resume at %dC, target back to %d.%02dC", t,
                               cs.target / 256, (cs.target % 256) * 100 / 256);
                }
                if (!band)
                    break;
            }
            if (fl_n > 0)
                fc_log("fast: %d-%dC, last %dC (%d readings)", fl_lo, fl_hi, fl_last, fl_n);
        } else
#endif
        {
#if FC_PLATEAU_HOLD
            fast_prev = -1; /* a plateau's first reading has no one before it */
#endif
            sleep(1);
        }
        if (!g_running)
            break;

        fan_sample s;
        fan_read(&s);

        int enabled;
        curve_config cfg;
        app_lock(st);
        st->sample = s;
        cfg = st->cfg; /* this tick's curve and plateau settings */
        enabled = cfg.enabled;
        if (!enabled) {
            st->current_setpoint = -1;
            st->plateau_holding = 0;
        }
        int temp_raw = s.cpu_c >= 0 ? s.cpu_c : s.soc_c;
        /* Same "wants" the panel shows live (curve at the raw temp). */
        int hist_want = enabled && temp_raw > 0 ? fc_evaluate(&cfg, temp_raw) : -1;
        app_unlock(st);
        cs.plat_log = cfg.plateau_log;
        fc_hist_record(temp_raw, s.duty_pct, hist_want);
        /* Every other tick, but every tick while the plateau may start or
         * holds: it steers from the servo's own temperature, which falls
         * ~1.5 C a second when a game is paused, and a reading a tick old
         * puts the target that much too high (the fan sat on the console
         * minimum for the first 15 s of the plateau). */
        ++tick;
#if FC_PLATEAU_HOLD
        int fresh = 0;
        if (tick % 2 == 0 || cs.ph.armed || cs.plat_fast)
#else
        int fresh = 0;
        if (tick % 2 == 0)
#endif
            fresh = read_channels(st);

        /* Read the target back: the firmware replaces it when a game starts
         * or closes, and then the stock value is in it. The other target in
         * breeze.lock is Breeze's own too (a write that reported failure
         * may still have taken): the fan holding it is no reset, it is the
         * target Breeze has in the fan. */
        int readback = fan_target_c256();
        int ours, other;
        app_lock(st);
        ours = st->last_c256;
        other = g_prev_c256;
        if (readback >= 0 && readback == other && readback != ours) {
            st->last_c256 = other;
            fc_lock_note_target(other);
        }
        app_unlock(st);
        int fw_reset = readback >= 0 && ours >= 0 && readback != ours && readback != other;
        if (fw_reset) {
            int seen = reset_seen(readback, tick);
            app_lock(st);
            if (seen)
                fan_stock_use(readback);
            if (st->last_c256 == ours) {
                st->last_c256 = -1;
                st->current_setpoint = -1;
            }
            fc_lock_note_target(st->last_c256); /* also records the stock in use */
#if FC_PLATEAU_HOLD && FC_PLATEAU_RESET_CLEARS
            if (seen)
                st->plateau_holding = 0;
#endif
            app_unlock(st);
#if FC_PLATEAU_HOLD && FC_PLATEAU_RESET_CLEARS
            /* A real console reset (a game started or closed), not another
             * tool writing the fan: the plateau's resume target is from the
             * session before it. */
            if (seen)
                ctl_forget_plateau(&cs);
#endif
            if (seen == 2 && fan_stock_save(readback) == 0)
                fc_log("ctl: learned the stock fan target, %d.%02dC", readback / 256,
                       (readback % 256) * 100 / 256);
        }

        if (!enabled) {
            ctl_reset(&cs);
            rewrite_tick = 0;
            /* Curve off but a target of Breeze's still noted: the restore
             * failed. Retried every tick until it is done. */
            app_lock(st);
            int r = 2; /* nothing to retry */
            if (!st->cfg.enabled && !st->stopping && (g_last_c256 >= 0 || g_prev_c256 >= 0))
                r = fc_fan_restore_locked(st);
            app_unlock(st);
            if (r < 0 && !retry_logged)
                fc_log("ctl: could not restore the stock target, retrying");
            else if (r == 1)
                fc_log("ctl: stock target restored on a retry");
            if (r != 2)
                retry_logged = r < 0;
            continue;
        }
        if (temp_raw < 0) {
#if FC_PLATEAU_HOLD
            cs.plat_fast = 0;
#endif
            continue;
        }

        ctl_input in;
        memset(&in, 0, sizeof in);
        in.temp_raw = temp_raw;
        in.duty_pct = s.duty_pct;
        in.tick = tick;
        in.plat_on = cfg.plateau;
        in.plat_pct = cfg.plateau_pct;
        in.cfg = &cfg;
        app_lock(st);
        in.c0 = st->ch[0];
        in.cmin = st->console_min;
        app_unlock(st);

#if FC_PLATEAU_HOLD
        int was_holding = cs.ph.holding;
#endif
        int new_target = ctl_tick(&cs, &in);
#if FC_PLATEAU_HOLD
        if (cs.ph.holding != was_holding) {
            app_lock(st);
            st->plateau_holding = cs.ph.holding;
            app_unlock(st);
        }
#endif

        int changed = new_target != cs.target, wrote = 0;
        cs.target = new_target;
        /* Rewrite when the target moves or the read-back differs (the
         * firmware reset it); without a read-back, every 2 s as before. */
        int stale = readback >= 0 ? readback != cs.target : ++rewrite_tick >= 2;
        if (changed || stale) {
            rewrite_tick = 0;
            /* Written under the lock, and only if still enabled: the panel
             * turning the curve off restores the stock target under the same
             * lock, and a custom write landing after it would stick. Noted
             * before the SET, so a kill between the two still finds it; a
             * failed SET keeps the previous target as Breeze's (the fan
             * still holds it) and the failed one as possible. */
            int still_on, rc = 0;
            app_lock(st);
            still_on = st->cfg.enabled && !st->stopping;
            if (still_on) {
                fc_lock_note_target(cs.target);
                rc = fan_set_target_c256(cs.target);
                st->current_setpoint = rc == 0 ? cs.target : -1;
                if (rc == 0)
                    st->last_c256 = cs.target;
                else
                    fc_lock_note_failed(st->last_c256);
            }
            app_unlock(st);
            wrote = still_on && rc == 0;
            if (!still_on) {
                cs.target = -1;
            } else if (rc == 0) {
                /* On the plateau the target follows the servo's temperature
                 * down every fraction of a degree: only a real move is logged. */
#if FC_PLATEAU_HOLD
                int quiet = cs.plat_fast && abs(cs.target - logged_target) < 128;
#else
                int quiet = 0;
#endif
                if (changed && !quiet) {
                    logged_target = cs.target;
                    /* the servo's own temp too: the ICC steers from it, not
                     * from the CPU sensor */
                    int sv = in.c0.temp_c256;
                    if (sv >= 0)
                        fc_log("ctl: target %d.%02dC (fan %d%% -> want %d%%, temp %dC, servo %d.%dC)",
                               cs.target / 256, (cs.target % 256) * 100 / 256, cs.duty_f,
                               cs.desired, temp_raw, sv / 256, (sv % 256) * 10 / 256);
                    else
                        fc_log("ctl: target %d.%02dC (fan %d%% -> want %d%%, temp %dC)",
                               cs.target / 256, (cs.target % 256) * 100 / 256, cs.duty_f,
                               cs.desired, temp_raw);
                }
            } else {
                cs.target = -1;
                fc_log("ctl: write failed");
            }
        }

        /* the trace window: opened by a pause, a landing, the guard or a
         * temp step, kept open FC_TRACE_AFTER_TICKS after */
        int step = trace_temp >= 0 && abs(temp_raw - trace_temp) >= FC_TRACE_STEP_C;
        int busy = cs.dip_hold > 0 || cs.guard_on || step;
#if FC_PLATEAU_HOLD
        busy = busy || cs.ph.holding || cs.plat_fast || cs.resume_n > 0;
#endif
        if (busy)
            trace_left = FC_TRACE_AFTER_TICKS;
        if (trace_left > 0) {
            trace_tick(&cs, &in, &s, fresh, readback, wrote);
            trace_left--;
        }
        /* a step is from where the temp sat a few seconds ago */
        if (trace_temp < 0 || tick % 4 == 0)
            trace_temp = temp_raw;
    }
    return NULL;
}