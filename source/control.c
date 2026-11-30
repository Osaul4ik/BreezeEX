#include "control.h"
#include "guardctl.h"
#include "history.h"

#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define C256(c) ((c) * 256) /* whole degrees -> 1/256 C */
/* Plateau lines go to the log only when the panel's plateau log is on. */
#define PLOG(on, ...) \
    do { \
        if (on) \
            fc_log(__VA_ARGS__); \
    } while (0)

volatile sig_atomic_t g_running = 1;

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

/* The four servo channels, every other tick. The console's minimum fan
 * speed (13% in the menus, 23% while a game runs) is what a channel asks
 * for while it sits well below its own target, and at least one channel
 * (the intake one, target 100 C) always idles there. */
static void read_channels(app_state *st) {
    fan_channel ch[FAN_CHANNELS];
    if (fan_channels(ch) == 0)
        return;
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

/* ICC gain from one settled sample of channel 0: the servo adds duty above
 * the console's minimum in proportion to how far its filtered temperature is
 * over its target. Returns % per C in 1/16 units, -1 when the sample says
 * nothing (servo idle at its floor, saturated, or hardly over target). A
 * high gain needs under 1 C of excess for the duty it gives, so the excess
 * floor is low and `extra` (>= 4 %, above the 1 % duty resolution) is what
 * guards against noise. */
static int gain_sample_x16(const fan_channel *c, int duty_pct, int floor_pct) {
    if (c->target_c256 < 0 || c->temp_c256 < 0 || floor_pct < 0)
        return -1;
    int over = c->temp_c256 - c->target_c256; /* 1/256 C */
    int extra = duty_pct - floor_pct;         /* % */
    if (over < C256(1) / 4 || over > C256(15) || extra < 4 || duty_pct > 95)
        return -1;
    return (int)((int64_t)extra * 16 * 256 / over);
}

#if FC_JUMP_GUARD
/* The temp the console keeps jumping back to: the highest completed
 * per-minute mean in the ring, or the running one once it has enough
 * samples. 0 while there is no history. */
typedef struct plateau {
    int ring[FC_JUMP_MINUTES];
    int filled, idx;
    int sum, n;
} plateau;

static void plateau_add(plateau *p, int temp_c) {
    p->sum += temp_c;
    if (++p->n >= FC_JUMP_BUCKET_TICKS) {
        p->ring[p->idx] = (p->sum + p->n / 2) / p->n;
        p->idx = (p->idx + 1) % FC_JUMP_MINUTES;
        if (p->filled < FC_JUMP_MINUTES)
            p->filled++;
        p->sum = p->n = 0;
    }
}

static int plateau_c(const plateau *p) {
    int best = 0;
    for (int i = 0; i < p->filled; i++)
        if (p->ring[i] > best)
            best = p->ring[i];
    if (p->n >= FC_JUMP_BUCKET_TICKS / 3 && (p->sum + p->n / 2) / p->n > best)
        best = (p->sum + p->n / 2) / p->n;
    return best;
}
#endif

#if FC_PLATEAU_HOLD
/* Plateau hold state (see curve.h). */
typedef struct plat_hold {
    int armed;  /* held HI for ARM_TICKS in a row, not left through the bottom since */
    int hi_n;   /* consecutive ticks at/over HI, capped at ARM_TICKS */
    int target; /* last target written at/over HI, 1/256 C, -1 = none */
    int holding;
    int held_n; /* ticks of the current hold */
} plat_hold;

static void plat_hold_reset(plat_hold *h) {
    h->armed = h->hi_n = h->holding = h->held_n = 0;
    h->target = -1;
}

/* One call per tick with the raw temp. 1 = the plateau fan is in charge;
 * h->target is the target to put back when it ends at/over HI. */
static int plat_hold_update(plat_hold *h, int temp_raw, int log_on) {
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
    int hold = h->armed && temp_raw < FC_PLATEAU_HI_C && h->target >= 0;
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
 * duty, and steer the ICC target up/down until they match. The ICC target is
 * a temperature the firmware controller cools toward; lower target = more
 * fan. Values above the current temperature mean "no action" (stock).
 * The demand uses an EMA-smoothed temperature (bursty loads must not jerk
 * it), and stepping is trend-gated with cooldowns because the ICC's duty
 * response lags several seconds and arrives steep. */
void *fc_control_loop(void *arg) {
    app_state *st = arg;
    int rewrite_tick = 0;
    int desired = -1;
    int pending = -1;
    int pending_n = 0;
    int target = -1; /* 1/256 C, -1 = not set */
    int ema_x16 = -1; /* smoothed temp, 1/16 C */
    int prev_duty = -1;
    int cooldown = 0;
    int duty_hist[7] = {0};
    int duty_n = 0;
    int dip_hold = 0;
    int tick = 0;
    int gain_x16 = FC_CTL_GAIN_DEF * 16; /* ICC gain, learned, 1/16 %/C */
    int gain_logged = gain_x16;
    int stable_n = 0; /* ticks the duty has held within 1 % */
#if FC_JUMP_GUARD
    plateau plat = {{0}, 0, 0, 0, 0};
    int guard_on = 0;
#endif
#if FC_PLATEAU_HOLD
    plat_hold ph;
    plat_hold_reset(&ph);
    int plat_fast = 0; /* the plateau fan held last tick: poll the temp fast */
    int plat_on = FC_PLATEAU_DEF_ON, plat_pct = FC_PLATEAU_DEF_PCT;
    int plat_log = FC_PLATEAU_DEF_LOG;
#endif
    int retry_logged = 0;

    /* What the ICC holds before Breeze writes anything: the firmware's
     * stock target, unless another tool (or a killed Breeze) left one. */
    int boot = fan_target_c256();
    if (boot >= 0)
        fc_log("ctl: fan target at start %d.%02dC, stock %s %d.%02dC", boot / 256,
               (boot % 256) * 100 / 256, fan_stock_known() ? "learned" : "assumed",
               fan_stock_c256() / 256, (fan_stock_c256() % 256) * 100 / 256);

    while (g_running) {
#if FC_PLATEAU_HOLD
        if (plat_fast) {
            /* Plateau: only the temperature, FC_PLATEAU_FAST_HZ times a
             * second, for one second. At/over HI (the game resumed) the
             * remembered target goes back at once, before the ICC answers
             * the jump with a fan spike; the full tick below follows. */
            for (int i = 0; i < FC_PLATEAU_FAST_HZ && g_running; i++) {
                usleep(1000000 / FC_PLATEAU_FAST_HZ);
                int t = fan_read_temp_c();
                if (t < FC_PLATEAU_HI_C || ph.target < 0 || target == ph.target)
                    continue;
                int still_on, rc = 0;
                app_lock(st);
                still_on = st->cfg.enabled && !st->stopping;
                if (still_on) {
                    fc_lock_note_target(ph.target);
                    rc = fan_set_target_c256(ph.target);
                    st->current_setpoint = rc == 0 ? ph.target : -1;
                    if (rc == 0)
                        st->last_c256 = ph.target;
                    else
                        fc_lock_note_failed(st->last_c256);
                }
                app_unlock(st);
                if (still_on && rc == 0) {
                    target = ph.target;
                    PLOG(plat_log, "ctl: plateau resume at %dC, target back to %d.%02dC", t,
                         target / 256, (target % 256) * 100 / 256);
                }
                break;
            }
        } else
#endif
            sleep(1);
        if (!g_running)
            break;

        fan_sample s;
        fan_read(&s);

        int enabled;
        app_lock(st);
        st->sample = s;
        enabled = st->cfg.enabled;
#if FC_PLATEAU_HOLD
        plat_on = st->cfg.plateau;
        plat_pct = st->cfg.plateau_pct;
        plat_log = st->cfg.plateau_log;
#endif
        if (!enabled) {
            st->current_setpoint = -1;
            st->plateau_holding = 0;
        }
        int temp_raw = s.cpu_c >= 0 ? s.cpu_c : s.soc_c;
        /* Same "wants" the panel shows live (curve at the raw temp). */
        int hist_want = enabled && temp_raw > 0 ? fc_evaluate(&st->cfg, temp_raw)
                                                : -1;
        app_unlock(st);
        fc_hist_record(temp_raw, s.duty_pct, hist_want);
        if (++tick % 2 == 0)
            read_channels(st);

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
            app_unlock(st);
            if (seen == 2 && fan_stock_save(readback) == 0)
                fc_log("ctl: learned the stock fan target, %d.%02dC", readback / 256,
                       (readback % 256) * 100 / 256);
        }

        if (!enabled) {
            desired = -1;
            pending = -1;
            pending_n = 0;
            rewrite_tick = 0;
            target = -1;
            ema_x16 = -1;
            prev_duty = -1;
            cooldown = 0;
            duty_n = 0;
            dip_hold = 0;
#if FC_PLATEAU_HOLD
            plat_hold_reset(&ph);
            plat_fast = 0;
#endif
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
            plat_fast = 0;
#endif
            continue;
        }

        /* ~4 s time constant. Only used to ignore dips: the demand takes the
         * larger of raw and smoothed temperature, so a rise is seen at once
         * (a lagging demand left the fan at 100% while the curve said 25%)
         * while a falling temperature still decays slowly. */
        /* Kept in 1/16 C and rounded: the old whole-degree average
         * truncated, so after a climb it stalled up to 3 C under a steady
         * temp, and the rise gate (raw >= ema + 3) read "still rising" for
         * as long as that lasted, leaving the fan at the console's minimum. */
        ema_x16 = (ema_x16 < 0) ? temp_raw * 16
                                : ema_x16 + (temp_raw * 16 - ema_x16) / 4;
        int temp_ema = (ema_x16 + 8) / 16;
        int temp = temp_raw > temp_ema ? temp_raw : temp_ema;
#if FC_JUMP_GUARD
        plateau_add(&plat, temp_raw);
#endif

        /* Post-dip hold. A loading-screen dip (raw well under the EMA) drops
         * the ICC to its floor, and once the temp is back the ICC takes ~8-10
         * s to bring the duty back up at an unchanged target. Stepping the
         * target down during that recovery stacked on top of it: observed
         * 23% -> 50% with the curve at 34%. The hold re-arms every dip tick,
         * so it counts from the end of the dip. */
        if (temp_raw <= temp_ema - FC_DIP_C) {
            if (dip_hold == 0)
                fc_log("ctl: dip %dC (ema %dC), holding", temp_raw, temp_ema);
            dip_hold = FC_DIP_HOLD_TICKS;
        } else if (dip_hold > 0)
            dip_hold--;

#if FC_PLATEAU_HOLD
        /* Plateau (see curve.h). Switched off in the panel: forget it. */
        int was_holding = ph.holding;
        int plat_frozen = 0;
        if (plat_on) {
            plat_frozen = plat_hold_update(&ph, temp_raw, plat_log);
        } else {
            if (ph.held_n >= FC_PLATEAU_LOG_TICKS)
                PLOG(plat_log, "ctl: plateau switched off after %d s", ph.held_n);
            plat_hold_reset(&ph);
        }
        /* The game resumed and the fast poll did not catch it: the
         * remembered target goes back now. */
        if (was_holding && temp_raw >= FC_PLATEAU_HI_C && ph.target >= 0 && target >= 0 &&
            target != ph.target) {
            target = ph.target;
            PLOG(plat_log, "ctl: plateau resume at %dC, target back to %d.%02dC", temp_raw,
                 target / 256, (target % 256) * 100 / 256);
        }
        if (was_holding != plat_frozen) {
            app_lock(st);
            st->plateau_holding = plat_frozen;
            app_unlock(st);
        }
        plat_fast = plat_frozen;
#endif

        int want;
        app_lock(st);
        want = fc_evaluate(&st->cfg, temp);
        app_unlock(st);
#if FC_PLATEAU_HOLD
        /* When the plateau ends, the demand starts over from the curve. */
        if (!plat_frozen && was_holding)
            desired = -1;
#endif

        /* Desired duty: move up immediately, back off only when persistent.
         * Any run of 3 lower readings counts, not 3 identical ones: an
         * interpolated curve on a noisy sensor wobbles a few percent per
         * tick, and requiring exact repeats pinned desired at its peak. The
         * backoff lands on the highest reading of the run (conservative). */
        if (desired < 0) {
            desired = want;
        } else if (want > desired) {
            desired = want;
            pending = -1;
            pending_n = 0;
        } else if (want < desired) {
            if (want > pending)
                pending = want;
            pending_n++;
            if (pending_n >= 3) {
                desired = pending;
                pending = -1;
                pending_n = 0;
            }
        } else {
            pending = -1;
            pending_n = 0;
        }

#if FC_PLATEAU_HOLD
        /* On the plateau the duty to reach is the plateau fan, at once, not
         * the curve. */
        if (plat_frozen) {
            desired = plat_pct;
            pending = -1;
            pending_n = 0;
        }
#endif

        /* Control runs on the median of the last 7 duty samples, not the raw
         * reading (see median_duty). 7 covers excursions up to 3 s. */
        int duty_f = s.duty_pct;
        if (s.duty_pct >= 0) {
            duty_hist[duty_n % 7] = s.duty_pct;
            duty_n++;
            duty_f = median_duty(duty_hist, duty_n < 7 ? duty_n : 7);
        }
        int trend = (prev_duty >= 0) ? duty_f - prev_duty : 0;
        prev_duty = duty_f;
        stable_n = abs(trend) <= 1 ? stable_n + 1 : 0;

        /* Learn the gain from channel 0 as read this tick (every other tick),
         * only while the duty has settled: the response lags, so a moving
         * duty belongs to an earlier temperature than the one it is paired
         * with. */
        if (tick % 2 == 0 && stable_n >= 2 && s.duty_pct >= 0) {
            fan_channel c0;
            int floor_pct;
            app_lock(st);
            c0 = st->ch[0];
            floor_pct = st->console_min;
            app_unlock(st);
            int g = gain_sample_x16(&c0, s.duty_pct, floor_pct);
            if (g >= 0) {
                gain_x16 += (g - gain_x16) / 4;
                if (gain_x16 < FC_CTL_GAIN_MIN * 16)
                    gain_x16 = FC_CTL_GAIN_MIN * 16;
                if (gain_x16 > FC_CTL_GAIN_MAX * 16)
                    gain_x16 = FC_CTL_GAIN_MAX * 16;
                if (abs(gain_x16 - gain_logged) >= 16) {
                    fc_log("ctl: ICC gain %d.%d %%/C", gain_x16 / 16,
                           (gain_x16 % 16) * 10 / 16);
                    gain_logged = gain_x16;
                }
            }
        }

        /* Targets are in 1/256 C (the ICC takes 8.8 fixed point: byte 4 is
         * the fraction), so steps can be a fraction of a degree. */
        int new_target;
        if (temp_raw >= FC_SAFETY_TEMP_C) {
            new_target = C256(FC_SAFETY_TARGET_C);
#if FC_PLATEAU_HOLD
            /* The safety target is not a setting to come back to. */
            ph.target = -1;
#endif
        } else if (s.duty_pct < 0) {
            /* no duty feedback: park at stock instead of guessing */
            new_target = target < 0 ? fan_stock_c256() : target;
        } else {
            if (target < 0)
                target = fan_stock_c256();
            new_target = target;
            int err = desired - duty_f;
            /* Small corrections are cheap now (a fraction of a degree), so the
             * band is narrow on both sides. With whole degrees one step near
             * the console's floor jumped the duty ~20% and the band had to be
             * +4/-8% to stop a 15-35% breathing cycle. */
            int adje = err > FC_CTL_DEADBAND_UP_PCT
                           ? err
                           : (err < -FC_CTL_DEADBAND_PCT ? err : 0);
            /* Dead-zone skip: a target above the current temp is "no action",
             * so walking it down toward the temp changes nothing. When more
             * fan is needed, jump straight to just above the temp (still
             * no-op, so no kick and no cooldown) and let the next real step
             * start acting. Never during a dip (raw below the EMA): skipping
             * there would drag the target down after the falling temp, and
             * when the temp snaps back the target sits far below it. */
            /* Downward moves (more fan) wait out the post-dip hold; upward
             * steps and the escape below stay live so a surge is still cut.
             * Rise gate, same idea: while the temp is climbing fast and the
             * target is already below it, the ICC is about to spin up on its
             * own and the duty just hasn't caught up yet. */
            int rising = temp_raw >= temp_ema + FC_RISE_C;
            int hold_down = adje > 0 && (dip_hold > 0 ||
                                         (rising && new_target < C256(temp_raw)));
            /* Park: any shortfall pulls a wound-up target back to just above
             * the temp, unless the temp is dipping or climbing fast. */
            int short_by = err >= FC_CTL_PARK_PCT ||
                           (err >= 1 && new_target > C256(temp + FC_CTL_WOUND_C));
            int park = adje == 0 && short_by && dip_hold == 0 && !rising;
            int skip = ((adje > 0 && !hold_down) || park) &&
                       temp_raw >= temp_ema && new_target > C256(temp + 1);
            if (skip)
                new_target = C256(temp + 1);
            /* Fast escape: a target left at or below a spiky CPU temp makes
             * the ICC cool hard (observed 23% -> 80% with the curve at 28%).
             * When the fan is well over the curve, jump straight to where the
             * curve's duty is expected (below), ignoring the cooldown, then
             * let it settle. Raw duty, not the median, so it reacts on the
             * first sample. */
            /* Where the model says the target should be for the curve's duty:
             * the ICC adds about `gain` % per C the temp is over the target,
             * on top of the console's minimum. Without a measured minimum, or
             * when the curve is at/under it, that is just above the temp (no
             * action). */
            app_lock(st);
            int cmin = st->console_min;
            app_unlock(st);
            int ff_target = C256(temp + 1);
            if (cmin >= 0 && desired > cmin)
                ff_target = C256(temp) - (desired - cmin) * 256 * 16 / gain_x16;
            /* Escape only while the target is still below that point: once it
             * is there, the rest is the model's error, and the steps below
             * (which learn from it) correct it. Otherwise a small residual
             * re-fires the escape every tick and the steps never run. */
            int escape = desired - s.duty_pct < -FC_CTL_ESCAPE_PCT &&
                         new_target <= C256(temp) && new_target < ff_target;
            if (escape) {
                new_target = ff_target;
                cooldown = FC_CTL_COOLDOWN_TICKS;
            }
            if (escape) {
            } else if (cooldown > 0) {
                cooldown--;
            } else if (adje != 0 && !skip && !hold_down) {
                /* Proportional step, about half of what the error needs at the
                 * learned ICC gain (% of duty per C). */
                int step = abs(adje) * 128 * 16 / gain_x16;
                if (step < FC_CTL_FINE_MIN)
                    step = FC_CTL_FINE_MIN;
                if (step > FC_CTL_FINE_MAX)
                    step = FC_CTL_FINE_MAX;
                /* hold while the plant is already moving toward the target */
                int moving_our_way = adje > 0 ? trend >= 2 : trend <= -2;
                if (!moving_our_way || abs(adje) > 12) {
                    new_target += adje > 0 ? -step : step;
                    cooldown = FC_CTL_FINE_COOLDOWN_TICKS;
                }
            }
#if FC_PLATEAU_HOLD
            /* Entering the plateau: put the target where the model gives the
             * plateau fan at the temp as it is now (the smoothed temp still
             * remembers the game), then let the steps correct it. */
            if (plat_frozen && !was_holding) {
                int ffp = C256(temp_raw + 1);
                if (cmin >= 0 && plat_pct > cmin)
                    ffp = C256(temp_raw) - (plat_pct - cmin) * 256 * 16 / gain_x16;
                new_target = ffp;
                cooldown = FC_CTL_COOLDOWN_TICKS;
                PLOG(plat_log, "ctl: plateau fan %d%% (fan %d%%, temp %dC, console min %d%%)",
                     plat_pct, duty_f, temp_raw, cmin);
            }
#endif
            /* No temp-relative clamping: a target above the current temp is
             * already "no action" (quietest). Clamping it down to follow a
             * dipping temp would FORCE cooling during dips - exactly wrong. */
#if FC_JUMP_GUARD
            /* Jump guard (see curve.h): while the temp sits well under the
             * plateau it keeps coming back to, don't let the target go lower
             * than the one that gives the curve's duty at that plateau. A
             * jump back then lands on the curve instead of overshooting it
             * and falling back. */
            int plat_c = plateau_c(&plat);
            int guarded = plat_c > 0 && plat_c < FC_SAFETY_TEMP_C &&
                          temp_raw <= plat_c - FC_JUMP_MIN_C && cmin >= 0;
#if FC_PLATEAU_HOLD
            /* The plateau fan has its own landing (the remembered target). */
            if (plat_frozen)
                guarded = 0;
#endif
            if (guarded) {
                int want_p;
                app_lock(st);
                want_p = fc_evaluate(&st->cfg, plat_c);
                app_unlock(st);
                int cap = C256(plat_c + 1);
                if (want_p > cmin)
                    cap = C256(plat_c) - (want_p - cmin) * 256 * 16 / gain_x16;
                if (new_target < cap)
                    new_target = cap;
            }
            if (guarded != guard_on) {
                guard_on = guarded;
                fc_log("ctl: jump guard %s (temp %dC, plateau %dC)",
                       guarded ? "on" : "off", temp_raw, plat_c);
                /* Leaving it, the ICC is about to spin up on its own and the
                 * duty lags: stepping on that reading would undo the landing. */
                if (!guarded)
                    cooldown = FC_DIP_HOLD_TICKS;
            }
#endif
            /* up to the stock target: the quietest Breeze is stock */
            int tmax = fan_stock_c256() > C256(FC_TARGET_MAX_C) ? fan_stock_c256()
                                                                 : C256(FC_TARGET_MAX_C);
            if (new_target > tmax)
                new_target = tmax;
            if (new_target < C256(FC_TARGET_MIN_C))
                new_target = C256(FC_TARGET_MIN_C);
#if FC_PLATEAU_HOLD
            /* Plateau (see curve.h): remember the target while at/over HI,
             * to put it back when the temp returns there from the band. */
            if (plat_on && temp_raw >= FC_PLATEAU_HI_C)
                ph.target = new_target;
#endif
        }

        int changed = new_target != target;
        target = new_target;
        /* Rewrite when the target moves or the read-back differs (the
         * firmware reset it); without a read-back, every 2 s as before. */
        int stale = readback >= 0 ? readback != target : ++rewrite_tick >= 2;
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
                fc_lock_note_target(target);
                rc = fan_set_target_c256(target);
                st->current_setpoint = rc == 0 ? target : -1;
                if (rc == 0)
                    st->last_c256 = target;
                else
                    fc_lock_note_failed(st->last_c256);
            }
            app_unlock(st);
            if (!still_on) {
                target = -1;
            } else if (rc == 0) {
                if (changed)
                    fc_log("ctl: target %d.%02dC (fan %d%% -> want %d%%, temp %dC)",
                           target / 256, (target % 256) * 100 / 256, duty_f,
                           desired, temp_raw);
            } else {
                target = -1;
                fc_log("ctl: write failed");
            }
        }
    }
    return NULL;
}