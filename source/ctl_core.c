#include "ctl_core.h"

#include <stdlib.h>
#include <string.h>

#include "app.h" /* fc_log */

/* Plateau lines go to the log only when the panel's plateau log is on. */
#define PLOG(on, ...) \
    do { \
        if (on) \
            fc_log(__VA_ARGS__); \
    } while (0)

/* What one tick works with, beyond the state. */
typedef struct tick {
    int temp_raw;
    int temp_ema;
    int temp; /* the demand temp: the larger of raw and smoothed */
    int duty_f;
    int trend;
    int plat_frozen; /* the plateau fan is in charge this tick */
    int was_holding; /* it was last tick */
} tick;

/* ---- jump guard history ---- */

#if FC_JUMP_GUARD
static void jump_hist_add(jump_hist *p, int temp_c) {
    p->sum += temp_c;
    if (++p->n >= FC_JUMP_BUCKET_TICKS) {
        p->ring[p->idx] = (p->sum + p->n / 2) / p->n;
        p->idx = (p->idx + 1) % FC_JUMP_MINUTES;
        if (p->filled < FC_JUMP_MINUTES)
            p->filled++;
        p->sum = p->n = 0;
    }
}

/* 0 while there is no history. */
static int jump_hist_c(const jump_hist *p) {
    int best = 0;
    for (int i = 0; i < p->filled; i++)
        if (p->ring[i] > best)
            best = p->ring[i];
    if (p->n >= FC_JUMP_BUCKET_TICKS / 3 && (p->sum + p->n / 2) / p->n > best)
        best = (p->sum + p->n / 2) / p->n;
    return best;
}
#endif

/* ---- plateau hold ---- */

#if FC_PLATEAU_HOLD
static void plateau_hold_reset(plateau_hold *h) {
    h->armed = h->hi_n = h->holding = h->held_n = h->lo_n = 0;
    h->target = -1;
    h->settled = 0;
    h->st_n = h->st_min = h->st_peak = 0;
    h->st_start = -1;
}

/* One call per tick with the raw temp. 1 = the plateau fan is in charge;
 * h->target is the target to put back when it ends at/over HI. */
static int plateau_hold_update(plateau_hold *h, int temp_raw, int log_on) {
    if (temp_raw >= FC_PLATEAU_HI_C) {
        if (h->hi_n < FC_PLATEAU_ARM_TICKS)
            h->hi_n++;
        if (h->hi_n >= FC_PLATEAU_ARM_TICKS)
            h->armed = 1;
    } else {
        h->hi_n = 0;
        if (temp_raw < FC_PLATEAU_LO_C - FC_PLATEAU_LO_HYST_C)
            h->armed = 0;
    }
    /* Starts only well under HI (a pause drops 10 C at once): a game that
     * runs right at HI (67-70 C) flipped it on and off every second, and
     * every resume moved the target. Once on, it holds up to HI. */
    /* Hysteresis on top: once on, it ends only at HI + EXIT_HYST_C, or when
     * the temp has stayed at/over HI for EXIT_TICKS in a row. A game whose
     * load swung 62..72 C every 4 s (seen on the console) started and ended
     * it ten times in a minute, each end moving the target. */
    h->hi_run = h->holding && temp_raw >= FC_PLATEAU_HI_C ? h->hi_run + 1 : 0;
    h->lo_n = temp_raw < FC_PLATEAU_HI_C - FC_PLATEAU_ENTRY_C ? h->lo_n + 1 : 0;
    int hold = h->armed && h->target >= 0;
    if (hold) {
        if (h->holding)
            hold = temp_raw < FC_PLATEAU_HI_C + FC_PLATEAU_EXIT_HYST_C &&
                   h->hi_run < FC_PLATEAU_EXIT_TICKS;
        else
            /* a dip of 3-4 s (a menu flick) is over before the fan could
             * follow: the plateau's kick and the 5-6 s on the minimum after
             * it were worse than the dip (log 20:18:57, 20:20:19) */
            hold = h->lo_n >= FC_PLATEAU_START_TICKS;
    }
    if (hold) {
        if (++h->held_n == FC_PLATEAU_LOG_TICKS)
            PLOG(log_on, "ctl: plateau on (temp %dC, resume target %d.%02dC)", temp_raw,
                 h->target / 256, (h->target % 256) * 100 / 256);
    } else {
        if (h->held_n >= FC_PLATEAU_LOG_TICKS)
            PLOG(log_on, "ctl: plateau off after %d s (temp %dC)", h->held_n, temp_raw);
        h->held_n = 0;
    }
    h->holding = hold;
    return hold;
}
#endif

/* ---- small filters ---- */

/* Median of the last n duty samples. Single-second duty transients (observed:
 * 33 % -> 70 % -> 25 % at a steady temperature) must not drive target steps. */
static int median_duty(const int *v, int n) {
    int a[7];
    for (int i = 0; i < n; i++)
        a[i] = v[i];
    for (int i = 1; i < n; i++) {
        int k = a[i], j = i - 1;
        while (j >= 0 && a[j] > k) {
            a[j + 1] = a[j];
            j--;
        }
        a[j + 1] = k;
    }
    return a[n / 2];
}

/* ICC gain from one settled sample of channel 0: the servo adds duty above
 * the console's minimum in proportion to how far its filtered temperature is
 * over its target. Returns % per C in 1/16 units, -1 when the sample says
 * nothing (servo idle at its floor, saturated, or hardly over target). A
 * high gain needs under 1 C of excess for the duty it gives, so the excess
 * floor is low and `extra` (>= 4 %, above the 1 % duty resolution) is what
 * guards against noise. */
static int gain_sample_x16(const fan_channel *c, int duty_pct, int floor_pct, int *over_out) {
    if (c->target_c256 < 0 || c->temp_c256 < 0 || floor_pct < 0)
        return -1;
    int over = c->temp_c256 - c->target_c256; /* 1/256 C */
    int extra = duty_pct - floor_pct;         /* % */
    if (over < C256(1) / 4 || over > C256(15) || extra < 4 || duty_pct > 95)
        return -1;
    *over_out = over;
    return (int)((int64_t)extra * 16 * 256 / over);
}

/* ---- state ---- */

void ctl_init(ctl_state *cs) {
    memset(cs, 0, sizeof *cs);
    cs->desired = -1;
    cs->pending = -1;
    cs->target = -1;
    cs->ema_x16 = -1;
    cs->prev_duty = -1;
    cs->duty_f = -1;
    cs->gain_x16 = FC_CTL_GAIN_DEF * 16;
    cs->gain_logged = cs->gain_x16;
    cs->gain_p_x16 = cs->gain_x16;
    cs->servo_last = -1;
#if FC_PLATEAU_HOLD
    plateau_hold_reset(&cs->ph);
#endif
}

void ctl_reset(ctl_state *cs) {
    cs->desired = -1;
    cs->pending = -1;
    cs->pending_n = 0;
    cs->target = -1;
    cs->ema_x16 = -1;
    cs->prev_duty = -1;
    cs->cooldown = 0;
    cs->duty_n = 0;
    cs->dip_hold = 0;
    cs->servo_last = -1;
    cs->servo_rise = 0;
#if FC_PLATEAU_HOLD
    plateau_hold_reset(&cs->ph);
    cs->plat_fast = 0;
    cs->tgt_still = 0;
    cs->hot_still = 0;
    cs->plat_ts = -1;
    cs->plat_off = 0;
    cs->resume_n = 0;
    cs->gain_hold = 0;
#endif
}

int ctl_band_target(const ctl_state *cs, int temp_c) {
#if FC_PLATEAU_HOLD
    if (cs->ph.target < 0)
        return -1;
    /* At the temp: the ICC answers a climb over a far lower target with a
     * fan spike, at the temp it sits on the console minimum. */
    int off = 0;
    int rt = C256(temp_c) - off;
    return rt < cs->ph.target ? rt : cs->ph.target;
#else
    (void)cs;
    (void)temp_c;
    return -1;
#endif
}

void ctl_forget_plateau(ctl_state *cs) {
#if FC_PLATEAU_HOLD
    if (cs->ph.held_n >= FC_PLATEAU_LOG_TICKS)
        PLOG(cs->plat_log, "ctl: plateau dropped after %d s, the console reset the fan target",
             cs->ph.held_n);
    if (cs->ph.holding) {
        /* the plateau fan was the demand: start over from the curve */
        cs->desired = -1;
        cs->pending = -1;
        cs->pending_n = 0;
    }
    plateau_hold_reset(&cs->ph);
    cs->plat_fast = 0;
    cs->tgt_still = 0;
    cs->plat_ts = -1;
    cs->plat_off = 0;
    cs->resume_n = 0;
#else
    (void)cs;
#endif
}

/* ---- the tick, step by step ---- */

/* ~4 s time constant. Only used to ignore dips: the demand takes the larger
 * of raw and smoothed temperature, so a rise is seen at once (a lagging
 * demand left the fan at 100% while the curve said 25%) while a falling
 * temperature still decays slowly. Kept in 1/16 C and rounded: the old
 * whole-degree average truncated, so after a climb it stalled up to 3 C under
 * a steady temp, and the rise gate (raw >= ema + 3) read "still rising" for as
 * long as that lasted, leaving the fan at the console's minimum. */
static void track_temp(ctl_state *cs, tick *t) {
    cs->ema_x16 = (cs->ema_x16 < 0) ? t->temp_raw * 16
                                    : cs->ema_x16 + (t->temp_raw * 16 - cs->ema_x16) / 4;
    t->temp_ema = (cs->ema_x16 + 8) / 16;
    t->temp = t->temp_raw > t->temp_ema ? t->temp_raw : t->temp_ema;
#if FC_JUMP_GUARD
    jump_hist_add(&cs->jh, t->temp_raw);
#endif

    /* Post-dip hold. A loading-screen dip (raw well under the EMA) drops the
     * ICC to its floor, and once the temp is back the ICC takes ~8-10 s to
     * bring the duty back up at an unchanged target. Stepping the target down
     * during that recovery stacked on top of it: observed 23% -> 50% with the
     * curve at 34%. The hold re-arms every dip tick, so it counts from the end
     * of the dip. */
    if (t->temp_raw <= t->temp_ema - FC_DIP_C) {
        if (cs->dip_hold == 0)
            fc_log("ctl: dip %dC (ema %dC), holding", t->temp_raw, t->temp_ema);
        cs->dip_hold = FC_DIP_HOLD_TICKS;
    } else if (cs->dip_hold > 0)
        cs->dip_hold--;
}

/* Plateau (see curve.h). Switched off in the panel: forget it. */
static void plateau_stage(ctl_state *cs, const ctl_input *in, tick *t) {
#if FC_PLATEAU_HOLD
    t->was_holding = cs->ph.holding;
    t->plat_frozen = 0;
    if (in->plat_on) {
        t->plat_frozen = plateau_hold_update(&cs->ph, t->temp_raw, cs->plat_log);
    } else {
        if (cs->ph.held_n >= FC_PLATEAU_LOG_TICKS)
            PLOG(cs->plat_log, "ctl: plateau switched off after %d s", cs->ph.held_n);
        plateau_hold_reset(&cs->ph);
    }
    /* Log-only stats: how long the plateau left the fan on the console's
     * minimum, and its peak (the 7 s holes and the 44 % kicks of the logs) */
    if (t->plat_frozen) {
        if (!t->was_holding) {
            cs->ph.st_min = cs->ph.st_n = 0;
            cs->ph.st_peak = in->duty_pct;
            cs->ph.st_start = in->duty_pct;
        }
        cs->ph.st_n++;
        if (in->cmin >= 0 && in->duty_pct >= 0 && in->duty_pct <= in->cmin + 1)
            cs->ph.st_min++;
        if (in->duty_pct > cs->ph.st_peak)
            cs->ph.st_peak = in->duty_pct;
    } else if (t->was_holding && cs->ph.held_n == 0 && cs->ph.st_n >= FC_PLATEAU_LOG_TICKS) {
        PLOG(cs->plat_log, "ctl: plateau stats: fan %d%% at the start, peak %d%%, %d s on the minimum",
             cs->ph.st_start, cs->ph.st_peak, cs->ph.st_min);
    }
    /* The game resumed and the fast poll did not catch it: the remembered
     * target goes back now, never down (a drop kicks the fan up; from a
     * target already over it the landing below steers down gently). */
    if (t->was_holding && !t->plat_frozen && t->temp_raw >= FC_PLATEAU_HI_C && cs->ph.target >= 0 &&
        cs->target >= 0 && cs->target < cs->ph.target) {
        cs->target = cs->ph.target;
        PLOG(cs->plat_log, "ctl: plateau resume at %dC, target back to %d.%02dC", t->temp_raw,
             cs->target / 256, (cs->target % 256) * 100 / 256);
    }
    /* Ended at/over HI: the game resumed, the remembered target (or a higher
     * one) is in, here or by the fast poll. Land on the curve from there. */
    if (t->was_holding && !t->plat_frozen && t->temp_raw >= FC_PLATEAU_HI_C &&
        cs->ph.target >= 0 && cs->target >= cs->ph.target)
        cs->resume_n = FC_PLATEAU_RESUME_TICKS;
    else if (t->plat_frozen)
        cs->resume_n = 0;
    cs->plat_fast = t->plat_frozen;
#else
    (void)cs;
    (void)in;
    t->plat_frozen = t->was_holding = 0;
#endif
}

/* Desired duty: move up immediately, back off only when persistent. Any run
 * of 3 lower readings counts, not 3 identical ones: an interpolated curve on a
 * noisy sensor wobbles a few percent per tick, and requiring exact repeats
 * pinned desired at its peak. The backoff lands on the highest reading of the
 * run (conservative). */
static void pick_desired(ctl_state *cs, const ctl_input *in, const tick *t) {
    int want = fc_evaluate(in->cfg, t->temp);
#if FC_PLATEAU_HOLD
    /* When the plateau ends, the demand starts over from the curve. */
    if (!t->plat_frozen && t->was_holding)
        cs->desired = -1;
#endif
    if (cs->desired < 0) {
        cs->desired = want;
    } else if (want > cs->desired) {
        cs->desired = want;
        cs->pending = -1;
        cs->pending_n = 0;
    } else if (want < cs->desired) {
        if (want > cs->pending)
            cs->pending = want;
        cs->pending_n++;
        if (cs->pending_n >= 3) {
            cs->desired = cs->pending;
            cs->pending = -1;
            cs->pending_n = 0;
        }
    } else {
        cs->pending = -1;
        cs->pending_n = 0;
    }
#if FC_PLATEAU_HOLD
    /* On the plateau the duty to reach is the plateau fan, at once, not the
     * curve. */
    if (t->plat_frozen) {
        cs->desired = in->plat_pct;
        cs->pending = -1;
        cs->pending_n = 0;
    }
#endif
}

/* Control runs on the median of the last 7 duty samples, not the raw reading
 * (see median_duty). 7 covers excursions up to 3 s. */
static void filter_duty(ctl_state *cs, const ctl_input *in, tick *t) {
    t->duty_f = in->duty_pct;
    if (in->duty_pct >= 0) {
        cs->duty_hist[cs->duty_n % 7] = in->duty_pct;
        cs->duty_n++;
        t->duty_f = median_duty(cs->duty_hist, cs->duty_n < 7 ? cs->duty_n : 7);
    }
    t->trend = (cs->prev_duty >= 0) ? t->duty_f - cs->prev_duty : 0;
    cs->prev_duty = t->duty_f;
    cs->stable_n = abs(t->trend) <= 1 ? cs->stable_n + 1 : 0;
    cs->duty_f = t->duty_f;
}

/* How fast the servo's own temperature climbs, from channel 0 (read every
 * tick or every other one). */
static void track_servo(ctl_state *cs, const ctl_input *in) {
    int ts = in->c0.temp_c256;
    if (ts < 0) {
        cs->servo_last = -1;
        cs->servo_rise = 0;
        return;
    }
    if (cs->servo_last >= 0 && ts == cs->servo_last && in->tick - cs->servo_tick < 3)
        return; /* not read again yet */
    if (cs->servo_last >= 0 && in->tick > cs->servo_tick)
        cs->servo_rise = (ts - cs->servo_last) / (in->tick - cs->servo_tick);
    else
        cs->servo_rise = 0;
    cs->servo_last = ts;
    cs->servo_tick = in->tick;
}

/* Learn the gain from channel 0 as read this tick (every other tick), only
 * while the duty has settled: the response lags, so a moving duty belongs to
 * an earlier temperature than the one it is paired with. */
static void learn_gain(ctl_state *cs, const ctl_input *in) {
#if FC_PLATEAU_HOLD
    /* Landing after a resume: the duty lags the temp, the sample is wrong. */
    if (cs->resume_n > 0) {
        cs->gain_hold = FC_GAIN_HOLD_TICKS;
        return;
    }
    if (cs->gain_hold > 0) {
        cs->gain_hold--;
        return;
    }
#endif
    if (in->tick % 2 != 0 || cs->stable_n < 2 || in->duty_pct < 0)
        return;
    int over = 0;
    int g = gain_sample_x16(&in->c0, in->duty_pct, in->cmin, &over);
    if (g < 0)
        return;
    if (over >= C256(FC_CTL_GAIN_P_OVER_C)) {
        int gp = g;
        if (gp > cs->gain_p_x16 * 3 / 2)
            gp = cs->gain_p_x16 * 3 / 2;
        if (gp < cs->gain_p_x16 * 2 / 3)
            gp = cs->gain_p_x16 * 2 / 3;
        cs->gain_p_x16 += (gp - cs->gain_p_x16) / 4;
        if (cs->gain_p_x16 < FC_CTL_GAIN_MIN * 16)
            cs->gain_p_x16 = FC_CTL_GAIN_MIN * 16;
        if (cs->gain_p_x16 > FC_CTL_GAIN_MAX * 16)
            cs->gain_p_x16 = FC_CTL_GAIN_MAX * 16;
    }
    /* a sample is noisy (the servo's temp swings 2 C a second): one far from
     * the learned gain moves it by no more than a half either way, a lone
     * 23 %/C among 10-13 (log 14:49:22) did not read the ICC, and a gain
     * too high puts the targets too near the temp and the fan under */
    if (g > cs->gain_x16 * 3 / 2)
        g = cs->gain_x16 * 3 / 2;
    if (g < cs->gain_x16 * 2 / 3)
        g = cs->gain_x16 * 2 / 3;
    cs->gain_x16 += (g - cs->gain_x16) / 4;
    if (cs->gain_x16 < FC_CTL_GAIN_MIN * 16)
        cs->gain_x16 = FC_CTL_GAIN_MIN * 16;
    if (cs->gain_x16 > FC_CTL_GAIN_MAX * 16)
        cs->gain_x16 = FC_CTL_GAIN_MAX * 16;
    if (abs(cs->gain_x16 - cs->gain_logged) >= 16) {
        fc_log("ctl: ICC gain %d.%d %%/C", cs->gain_x16 / 16, (cs->gain_x16 % 16) * 10 / 16);
        cs->gain_logged = cs->gain_x16;
    }
}

#if FC_JUMP_GUARD
/* Jump guard (see curve.h): while the temp sits well under the plateau it
 * keeps coming back to, don't let the target go lower than the one that gives
 * the curve's duty at that plateau. A jump back then lands on the curve
 * instead of overshooting it and falling back. */
static int jump_guard(ctl_state *cs, const ctl_input *in, const tick *t, int new_target) {
    int jump_c = jump_hist_c(&cs->jh);
    int guarded = jump_c > 0 && jump_c < FC_SAFETY_TEMP_C &&
                  t->temp_raw <= jump_c - FC_JUMP_MIN_C && in->cmin >= 0;
#if FC_PLATEAU_HOLD
    /* The plateau fan has its own landing (the remembered target). */
    if (t->plat_frozen)
        guarded = 0;
#endif
    if (guarded) {
        int want_p = fc_evaluate(in->cfg, jump_c);
        int cap = C256(jump_c + 1);
        if (want_p > in->cmin)
            cap = C256(jump_c) - (want_p - in->cmin) * 256 * 16 / cs->gain_x16;
        if (new_target < cap)
            new_target = cap;
    }
    if (guarded != cs->guard_on) {
        cs->guard_on = guarded;
        fc_log("ctl: jump guard %s (temp %dC, jump temp %dC)", guarded ? "on" : "off",
               t->temp_raw, jump_c);
        /* Leaving it, the ICC is about to spin up on its own and the duty
         * lags: stepping on that reading would undo the landing. */
        if (!guarded)
            cs->cooldown = FC_DIP_HOLD_TICKS;
    }
    return new_target;
}
#endif

/* Up to the stock target: the quietest Breeze is stock. */
static int clamp_target(int target) {
    int tmax = fan_stock_c256() > C256(FC_TARGET_MAX_C) ? fan_stock_c256() : C256(FC_TARGET_MAX_C);
    if (target > tmax)
        target = tmax;
    if (target < C256(FC_TARGET_MIN_C))
        target = C256(FC_TARGET_MIN_C);
    return target;
}

#if FC_PLATEAU_HOLD
/* Steering to a fixed fan, used by the plateau (the plateau fan) and by the
 * landing after it (the curve's fan, see FC_PLATEAU_RESUME_TICKS); these
 * do not go through the rules of steer_closed_loop, which are tuned for a
 * temperature that moves slowly.
 *
 * What the console showed:
 *   - the ICC answers a target moved DOWN fast with a fan kick that dies
 *     away slowly (75.6 -> 60 C in 3 s: fan 42 % -> 69 %);
 *   - a target moved UP drops the fan to the console minimum;
 *   - the servo's own temp is noisy (+-3 C from the sensor, either way).
 * A target that chased that temp up at once and down slowly sat on the
 * noise peaks, and the fan on the console minimum for half a minute with
 * 28 % wanted ("the temp rises, the fan first drops, then adds").
 *
 * So the target follows the servo's temp, smoothed over ~8 s, at an offset
 * under it (plat_off) that a slow integrator on the settled fan finds, and
 * it moves at most FC_PLATEAU_DOWN_C256 / FC_PLATEAU_UP_C256 a tick either
 * way (FC_PLATEAU_SLEW_C256 down while it is still far over that temp: the
 * game's target at the start of a pause, the remembered one at a resume).
 * On the plateau only, the fan well over the plateau fan puts the target
 * over the servo's temp at once (a kick to kill). */
static int steer_hold(ctl_state *cs, const ctl_input *in, const tick *t, int pct, int first,
                      int lift) {
    const int duty_f = t->duty_f;
    int ts = in->c0.temp_c256 >= 0 ? in->c0.temp_c256 : C256(t->temp_raw);
    int ts_was = cs->plat_ts;
    if (first || cs->plat_ts < 0) {
        cs->plat_ts = ts;
        /* the plateau starts from the servo's temp (the game's target is far
         * over it), the landing from the target as it is: from the servo's
         * temp it chased the game's climb up and left the fan on the
         * minimum for 30 s */
        cs->plat_off = lift ? 0 : ts - cs->target;
        cs->cooldown = FC_CTL_FINE_COOLDOWN_TICKS;
    } else if (lift && ts < cs->plat_ts - C256(FC_PLATEAU_TS_SNAP_C)) {
        cs->plat_ts = ts; /* the pause's fall, taken at once */
    } else {
        /* the landing follows the game's climb faster (~4 s) */
        cs->plat_ts += (ts - cs->plat_ts) / (lift ? 8 : 4);
    }

    /* the smoothed temp climbing: the raw one is too noisy to say */
    int climbing = ts_was >= 0 && !first && cs->plat_ts - ts_was >= C256(1) / 8;
    int err = pct - duty_f;
    int lifted = 0;
    if (lift && err < -FC_PLATEAU_LIFT_PCT) {
        if (cs->plat_off > -C256(1) / 2)
            cs->plat_off = -C256(1) / 2;
        cs->cooldown = FC_CTL_COOLDOWN_TICKS;
        lifted = 1;
    } else if (cs->cooldown > 0) {
        cs->cooldown--;
    } else if ((err > FC_CTL_DEADBAND_UP_PCT || err < -FC_CTL_DEADBAND_PCT) &&
               (cs->stable_n >= 2 || duty_f <= in->cmin + 1) &&
               /* still walking down to where the offset puts it: a bigger
                * offset only winds up */
               cs->target <= cs->plat_ts - cs->plat_off + C256(1) / 4) {
        /* the step is from the target as it is (held under the offset's
         * place while the fan was right) */
        if (cs->target < cs->plat_ts - cs->plat_off)
            cs->plat_off = cs->plat_ts - cs->target;
        int step = abs(err) * 256 / FC_PLATEAU_STEP_PCT_PER_C;
        if (step < FC_CTL_FINE_MIN)
            step = FC_CTL_FINE_MIN;
        if (step > FC_PLATEAU_STEP_MAX_C256)
            step = FC_PLATEAU_STEP_MAX_C256;
        cs->plat_off += err > 0 ? step : -step;
        if (cs->plat_off > C256(FC_PLATEAU_OFF_MAX_C))
            cs->plat_off = C256(FC_PLATEAU_OFF_MAX_C);
        if (cs->plat_off < -C256(FC_PLATEAU_OFF_MAX_C))
            cs->plat_off = -C256(FC_PLATEAU_OFF_MAX_C);
        cs->cooldown = FC_CTL_FINE_COOLDOWN_TICKS;
    }

    int want = cs->plat_ts - cs->plat_off;
    int target = cs->target;
    /* "far over the servo's temp" on the landing: over the smoothed one and
     * the one now, which a game jumping back is already at */
    int ts_hi = ts > cs->plat_ts ? ts : cs->plat_ts;
    int on_min = in->cmin >= 0 && in->duty_pct <= in->cmin + 1;
    /* the landing's reference: the servo's temp, but not under the CPU's (a
     * servo reading still lagging a game jumping back would pull the target
     * far under the temp and run the fan over) */
    int ref = ts_hi > C256(t->temp_raw) ? ts_hi : C256(t->temp_raw);
    /* the landing's hold point: the servo's temp less the learned gain's
     * worth of the wanted fan (an integrating servo learns a big gain and
     * holds near its temp) */
    int hold = -1;
    if (!lift && cs->gain_x16 > 0 && in->cmin >= 0 && pct > in->cmin) {
        int off = (pct - in->cmin) * 256 * 16 / cs->gain_x16;
        if (off > C256(FC_PLATEAU_OFF_MAX_C))
            off = C256(FC_PLATEAU_OFF_MAX_C);
        hold = ref - off;
    }
    if (lifted) {
        /* over the servo's temp as it is now, not the smoothed one */
        int over = ts + C256(1) / 2;
        if (target < over)
            target = over;
    } else if (!lift && on_min && err > FC_CTL_DEADBAND_UP_PCT &&
               target > ref - C256(FC_PLATEAU_PULL_C)) {
        /* the landing with the fan stuck on the console minimum at or over
         * the target: the servo's integral wound down on the plateau and a
         * climbing temp unwinds it too slowly (30 s on 23 % on the console),
         * so pull the target under the servo's temp, a bounded way */
        int lo = ref - C256(FC_PLATEAU_PULL_C);
        if (target > ref)
            target = ref;
        target = target - lo > FC_PLATEAU_PULL_C256 ? target - FC_PLATEAU_PULL_C256 : lo;
    } else if (!lift && hold >= 0 && !on_min && in->duty_pct >= pct - FC_CTL_DEADBAND_UP_PCT &&
               target < hold - C256(1) / 4) {
        /* the fan is back near the wanted one: catch it at the hold point
         * before the unwound integral runs it over */
        target = hold - target > FC_PLATEAU_SLEW_C256 ? target + FC_PLATEAU_SLEW_C256 : hold;
        cs->plat_off = cs->plat_ts - target;
    } else if (lift && in->duty_pct >= pct && target > ts_hi + C256(FC_PLATEAU_FLOOR_OVER_C) &&
               ts_hi + C256(FC_PLATEAU_FLOOR_OVER_C) > want) {
        /* the plateau's start with the fan still over the plateau fan: the
         * walk below waits for the fan to fall under it, and the game's
         * target far over the temp lets it fall to the minimum meanwhile;
         * the target over the temp changes nothing, so it goes to a few
         * degrees over it now, and the walk starts from there */
        int goal = ts_hi + C256(FC_PLATEAU_FLOOR_OVER_C);
        /* in steps: one big step down kicks the fan up 12 % (log 16:10:37,
         * 16:12:44) */
        target = target - goal > FC_PLATEAU_ENTRY_STEP_C256 ? target - FC_PLATEAU_ENTRY_STEP_C256 : goal;
    } else if (want > target && err < -FC_CTL_DEADBAND_PCT) {
        /* up only for too much fan: a target chasing the servo's temp up
         * leaves the fan on the console minimum */
        target = want - target > FC_PLATEAU_UP_C256 ? target + FC_PLATEAU_UP_C256 : want;
    } else if (want < target && err >= -FC_CTL_DEADBAND_PCT && in->duty_pct < pct &&
               /* a climbing temp adds fan only once the target is near it */
               (lift || ((!climbing || target > ts_hi + C256(1)) &&
                         in->duty_pct < pct - FC_CTL_DEADBAND_UP_PCT))) {
        /* down only for want of fan, as the fan is now too (the median
         * trails it by 3 s), and on the landing not while the servo's temp
         * is still climbing or the fan is: the ICC is adding fan itself */
        /* the fan on the console minimum: the target is still in "no
         * action", walking it to the servo's temp changes nothing yet */
        int floor = in->cmin >= 0 && in->duty_pct <= in->cmin + 1;
        int down;
        if (!lift) /* the landing: the remembered target is trusted, but one
                    * far over the servo's temp with the fan on the minimum
                    * is stale (a game warming up slowly), walk it faster */
            down = floor && target > ts_hi + C256(1) ? FC_PLATEAU_SLEW_C256
                                                      : FC_PLATEAU_LAND_DOWN_C256;
        else
            down = target > cs->plat_ts + (floor ? 0 : C256(1) / 2) ? FC_PLATEAU_SLEW_C256
                                                                     : FC_PLATEAU_DOWN_C256;
        /* the landing with the fan standing well under the wanted one, not
         * on the minimum (so the pull above is not for it), and not moving:
         * the servo's temp at 75-80 C with the fan on 25-28 % for 15 s at
         * 0.25 C a tick (log 14:51:17-32). Faster, while it stands. */
        if (!lift && !floor && in->duty_pct < pct - FC_PLATEAU_LAND_FAST_PCT && cs->stable_n >= 2 &&
            down < FC_PLATEAU_LAND_FAST_C256)
            down = FC_PLATEAU_LAND_FAST_C256;
        if (lift && floor && target > ts_hi + C256(FC_PLATEAU_FLOOR_OVER_C) &&
            ts_hi + C256(FC_PLATEAU_FLOOR_OVER_C) > want &&
            target - (ts_hi + C256(FC_PLATEAU_FLOOR_OVER_C)) > down)
            down = target - (ts_hi + C256(FC_PLATEAU_FLOOR_OVER_C));
        target = target - want > down ? target - down : want;
    }
    /* small moves are not written */
    if (abs(target - cs->target) < FC_CTL_FINE_MIN)
        target = cs->target;
    target = clamp_target(target);
    cs->tgt_still = target == cs->target ? cs->tgt_still + 1 : 0;
    return target;
}

/* The plateau is in charge: the plateau fan has priority over the curve. */
static int steer_plateau(ctl_state *cs, const ctl_input *in, const tick *t) {
    if (!t->was_holding)
        PLOG(cs->plat_log, "ctl: plateau fan %d%% (fan %d%%, temp %dC, servo %dC, console min %d%%)",
             in->plat_pct, t->duty_f, t->temp_raw,
             (in->c0.temp_c256 >= 0 ? in->c0.temp_c256 : C256(t->temp_raw)) / 256, in->cmin);
    /* In the band at/over HI the plateau stays on (hysteresis), with the
     * target over the temp: the plateau's own, far lower, would run the fan
     * up (78 % at 71 C in the sim). Not lowered here: down it goes again
     * once the temp is under HI. */
    if (t->was_holding && t->temp_raw >= FC_PLATEAU_HI_C && in->duty_pct > in->plat_pct + FC_PLATEAU_BAND_OVER_PCT) {
        int bt = ctl_band_target(cs, t->temp_raw);
        if (bt >= 0)
            return bt > cs->target ? bt : cs->target;
    }
    return steer_hold(cs, in, t, in->plat_pct, !t->was_holding, 1);
}
#endif

/* The normal case: duty feedback available, below the safety temperature. */
static int steer_closed_loop(ctl_state *cs, const ctl_input *in, const tick *t) {
    const int temp = t->temp;
    const int temp_raw = t->temp_raw;
    const int temp_ema = t->temp_ema;
    const int duty_f = t->duty_f;
    const int cmin = in->cmin;

    if (cs->target < 0)
        cs->target = fan_stock_c256();
#if FC_PLATEAU_HOLD
    /* The plateau has priority over the curve and its rules. */
    if (t->plat_frozen) {
        cs->hot_still = 0;
        return steer_plateau(cs, in, t);
    }
#endif
#if FC_PLATEAU_HOLD
    /* Just resumed: the remembered target is in, and from there the fan is
     * steered to the curve's like on the plateau, gently (see
     * FC_PLATEAU_RESUME_TICKS), until it is there. */
    if (cs->resume_n > 0) {
        int held = FC_PLATEAU_RESUME_TICKS - cs->resume_n;
        int there = held >= FC_PLATEAU_RESUME_MIN_TICKS && cs->stable_n >= 3 &&
                    cs->servo_rise < FC_SERVO_RISE_C256 / 4 &&
                    abs(cs->desired - duty_f) <= FC_CTL_DEADBAND_PCT;
        if (held == 0) {
            cs->land_low = 0;
            cs->land_peak = duty_f;
        }
        if (in->cmin >= 0 && duty_f <= in->cmin + 2 && t->temp_raw >= FC_PLATEAU_HI_C)
            cs->land_low++;
        if (duty_f > cs->land_peak)
            cs->land_peak = duty_f;
        if (--cs->resume_n == 0 || there) {
            PLOG(cs->plat_log,
                 "ctl: resume landing done after %d s (fan %d%%, want %d%%, peak %d%%, %d s on the minimum)",
                 held + 1, duty_f, cs->desired, cs->land_peak, cs->land_low);
            cs->resume_n = 0;
            cs->cooldown = FC_CTL_FINE_COOLDOWN_TICKS;
        } else {
            int r = steer_hold(cs, in, t, cs->desired, held == 0, 0);
            cs->hot_still = t->temp_raw >= FC_PLATEAU_HI_C && r == cs->target ? cs->hot_still + 1 : 0;
            return r;
        }
    }
#endif
    int new_target = cs->target;
    int err = cs->desired - duty_f;
    /* Small corrections are cheap now (a fraction of a degree), so the band is
     * narrow on both sides. With whole degrees one step near the console's
     * floor jumped the duty ~20% and the band had to be +4/-8% to stop a
     * 15-35% breathing cycle. */
    int adje = err > FC_CTL_DEADBAND_UP_PCT ? err : (err < -FC_CTL_DEADBAND_PCT ? err : 0);

    /* Rise gate: while the temp is climbing fast and the target is already
     * below it, the ICC is about to spin up on its own and the duty just
     * hasn't caught up yet. */
    int rising = temp_raw >= temp_ema + FC_RISE_C;
    /* Downward moves (more fan) wait out the post-dip hold and the rise gate;
     * upward steps and the escape stay live so a surge is still cut. */
    int servo_up = cs->servo_rise >= FC_SERVO_RISE_C256;
    int hold_down = adje > 0 && (cs->dip_hold > 0 || servo_up ||
                                 (rising && new_target < C256(temp_raw)));
    /* Park: any shortfall pulls a wound-up target back to just above the temp,
     * unless the temp is dipping or climbing fast. */
    int short_by = err >= FC_CTL_PARK_PCT ||
                   (err >= 1 && new_target > C256(temp + FC_CTL_WOUND_C));
    int park = adje == 0 && short_by && cs->dip_hold == 0 && !rising;
    /* Dead-zone skip: a target above the current temp is "no action", so
     * walking it down toward the temp changes nothing. When more fan is
     * needed, jump straight to just above the temp (still no-op, so no kick
     * and no cooldown) and let the next real step start acting. Never during
     * a dip (raw below the EMA): skipping there would drag the target down
     * after the falling temp, and when the temp snaps back the target sits far
     * below it. */
    /* "Just above the temp" is the servo's temp when it is known: the servo
     * works from its own, which runs ~2 C over the CPU sensor, so temp + 1 is
     * already 1 C into action there (after a resume it dragged the remembered
     * target down and the fan overshot to 40 %). */
    int noop = C256(temp + 1);
    if (in->c0.temp_c256 >= 0 && in->c0.temp_c256 + C256(1) > noop)
        noop = in->c0.temp_c256 + C256(1);
    int skip = ((adje > 0 && !hold_down) || park) && temp_raw >= temp_ema && new_target > noop;
    if (skip)
        new_target = noop;

    /* Where the model says the target should be for the curve's duty: the ICC
     * adds about `gain` % per C the temp is over the target, on top of the
     * console's minimum. Without a measured minimum, or when the curve is
     * at/under it, that is just above the temp (no action). */
    int ff_target = C256(temp + 1);
    if (cmin >= 0 && cs->desired > cmin)
        ff_target = C256(temp) - (cs->desired - cmin) * 256 * 16 / cs->gain_x16;

    /* Fast escape: a target left at or below a spiky CPU temp makes the ICC
     * cool hard (observed 23% -> 80% with the curve at 28%). When the fan is
     * well over the curve, jump straight to where the curve's duty is
     * expected, ignoring the cooldown, then let it settle. Raw duty, not the
     * median, so it reacts on the first sample. Only while the target is still
     * below that point: once it is there, the rest is the model's error, and
     * the steps below (which learn from it) correct it. Otherwise a small
     * residual re-fires the escape every tick and the steps never run. */
    int escape = cs->desired - in->duty_pct < -FC_CTL_ESCAPE_PCT &&
                 new_target <= C256(temp) && new_target < ff_target;
    if (escape) {
        new_target = ff_target;
        /* the fan on its way up from the minimum (a game starting: 23% ->
         * 38% in 3 s): a target exactly where the curve's fan is expected
         * let it fall back to the minimum for 4 s at a hot servo (log
         * 10:40:56) as the integral had wound down; a little lower keeps it */
        if (in->duty_pct > duty_f + 3 && cmin >= 0 && duty_f <= cmin + 3)
            new_target -= FC_CTL_ESCAPE_BELOW_C256;
        cs->cooldown = FC_CTL_COOLDOWN_TICKS;
    } else if (cs->cooldown > 0) {
        cs->cooldown--;
    } else if (adje != 0 && !skip && !hold_down) {
        /* Proportional step, about half of what the error needs at the learned
         * ICC gain (% of duty per C). */
        int step = abs(adje) * 128 * 16 / cs->gain_x16;
        if (step < FC_CTL_FINE_MIN)
            step = FC_CTL_FINE_MIN;
        if (step > FC_CTL_FINE_MAX)
            step = FC_CTL_FINE_MAX;
        /* hold while the plant is already moving toward the target */
        int moving_our_way = adje > 0 ? t->trend >= 2 : t->trend <= -2;
        if (!moving_our_way || abs(adje) > 12) {
            new_target += adje > 0 ? -step : step;
            cs->cooldown = FC_CTL_FINE_COOLDOWN_TICKS;
        }
    }
    /* No temp-relative clamping: a target above the current temp is already
     * "no action" (quietest). Clamping it down to follow a dipping temp would
     * FORCE cooling during dips - exactly wrong. */
#if FC_JUMP_GUARD
    new_target = jump_guard(cs, in, t, new_target);
#endif
    new_target = clamp_target(new_target);
    /* A target put up at once from far under the temp (53 -> 65.8 C with the
     * game at 68, log 02:30:01) drops the fan to the minimum for 5 s: the
     * servo answers the step with a kick against it. In steps, as the plateau's
     * entry goes down in steps. Only while the old target is acting (under the
     * servo's temp): above it nothing is done by it, and it may go up at once. */
    if (cs->target >= 0 && cs->target < noop - C256(1) &&
        new_target > cs->target + FC_CTL_UP_CAP_C256)
        new_target = cs->target + FC_CTL_UP_CAP_C256;
#if FC_PLATEAU_HOLD
    /* Plateau (see curve.h): remember the target while at/over HI, to put it
     * back when the temp returns there from the band. Only a settled one (the
     * same for FC_PLATEAU_STABLE_TICKS ticks), so a one-tick escape or a step
     * under way when the game is paused is not what comes back; the first
     * after a start or a console reset is taken as it is. */
    cs->tgt_still = new_target == cs->target ? cs->tgt_still + 1 : 0;
    /* The proof is ticks spent HOT with the target unchanged: counting the
     * cold ticks before the game started (tgt_still) saved the cold target
     * (59 C under a 71 C game) as "settled" on the first hot tick, and the
     * next resume wrote it back: +12 C over the target, fan 27 -> 47 %. Until a
     * target has settled hot, the remembered one is provisional and never
     * below what the curve's duty needs at this temp (ff_target). */
    cs->hot_still = temp_raw >= FC_PLATEAU_HI_C && new_target == cs->target ? cs->hot_still + 1 : 0;
    if (in->plat_on && temp_raw >= FC_PLATEAU_HI_C) {
        if (cs->hot_still >= FC_PLATEAU_STABLE_TICKS) {
            cs->ph.target = new_target;
            cs->ph.settled = 1;
        } else if (!cs->ph.settled) {
            cs->ph.target = new_target > ff_target ? new_target : ff_target;
        }
    }
#endif
    return new_target;
}

int ctl_tick(ctl_state *cs, const ctl_input *in) {
    tick t;
    memset(&t, 0, sizeof t);
    t.temp_raw = in->temp_raw;

    track_temp(cs, &t);
    plateau_stage(cs, in, &t);
    pick_desired(cs, in, &t);
    filter_duty(cs, in, &t);
    track_servo(cs, in);
    learn_gain(cs, in);

    if (t.temp_raw >= FC_SAFETY_TEMP_C) {
#if FC_PLATEAU_HOLD
        /* The safety target is not a setting to come back to. */
        cs->ph.target = -1;
        cs->tgt_still = 0;
#endif
        return C256(FC_SAFETY_TARGET_C);
    }
    if (in->duty_pct < 0) {
        /* no duty feedback: park at stock instead of guessing */
        return cs->target < 0 ? fan_stock_c256() : cs->target;
    }
    return steer_closed_loop(cs, in, &t);
}