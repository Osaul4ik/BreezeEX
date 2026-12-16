#pragma once

/* The fan controller's decision logic, without any I/O.
 *
 * control.c reads the sensors, takes the lock, talks to the ICC and sleeps;
 * ctl_tick() only turns one second of readings into the next channel-0
 * target. It has no locks, no syscalls and no clock, so the host tests
 * (tests/) run it against a model of the ICC servo and replay a game pause
 * or a loading screen in milliseconds.
 *
 * One tick, in order (each step is a static function in ctl_core.c):
 *
 *   track_temp      EMA of the CPU temp, the "demand" temp (the larger of
 *                   raw and EMA), the jump-guard history, the loading-screen
 *                   dip hold.
 *   plateau_stage   game-pause plateau: arm / hold / release (curve.h).
 *   pick_desired    the duty to reach: the curve at the demand temp, up at
 *                   once, down only after 3 lower readings; the plateau fan
 *                   instead of the curve while the plateau holds.
 *   filter_duty     median of the last 7 duty readings, its trend, how long
 *                   it has been settled.
 *   learn_gain      the ICC gain (% duty per C over the target) from channel
 *                   0, only while the duty is settled.
 *   steer           the new target, see the table below.
 *
 * steer(), first match wins for the outcome, later rules refine it:
 *
 *   raw temp >= FC_SAFETY_TEMP_C   target = FC_SAFETY_TARGET_C (full
 *                                  cooling); the plateau memory is dropped.
 *   no duty reading                keep the target (stock when none).
 *   otherwise, with err = desired - duty (median):
 *     adje        err outside the +-2 % dead band, else 0.
 *     hold_down   more fan wanted, but a loading-screen dip just ended, the
 *                 temp is climbing fast under the target, or the servo's
 *                 own (lagging) temp is still climbing: the ICC is about to
 *                 answer on its own, so do not step down yet.
 *     skip        more fan wanted (or a wound-up target to park) and the
 *                 target sits above the temp: moving it down changes
 *                 nothing, so jump to just above the temp.
 *     escape      fan more than 4 % over the curve with the target at/under
 *                 the temp: jump to where the model puts the curve's duty,
 *                 ignoring the cooldown.
 *     cooldown    after any move, wait before the next one.
 *     step        else, a proportional step (half of what err needs at the
 *                 learned gain), unless the duty is already moving our way.
 *     plateau     while the plateau holds, none of the rules above run:
 *                 steer_plateau() steers to the plateau fan, lowering the
 *                 target only gently (the ICC kicks the fan up when it
 *                 drops fast) and lifting it at once when the fan is over.
 *     jump guard  while the temp is well under the one the console keeps
 *                 coming back to, never go lower than the target that gives
 *                 the curve's duty at that temp.
 *     clamp       FC_TARGET_MIN_C .. max(FC_TARGET_MAX_C, stock).
 *     resume      after the plateau ends at/over its upper bound (the game
 *                 resumed), the remembered target goes back at once and
 *                 the fan is then steered to the curve's the plateau's
 *                 way, gently, until it is there (FC_PLATEAU_RESUME_TICKS).
 *   Last, at/over the plateau's upper bound the target is remembered for the
 *   resume (a settled one, see FC_PLATEAU_STABLE_TICKS). */

#include "curve.h"
#include "fan.h"

#define C256(c) ((c) * 256) /* whole degrees -> 1/256 C */

#if FC_JUMP_GUARD
/* The temp the console keeps jumping back to: the highest completed
 * per-minute mean in the ring, or the running one once it has enough
 * samples. */
typedef struct jump_hist {
    int ring[FC_JUMP_MINUTES];
    int filled, idx;
    int sum, n;
} jump_hist;
#endif

#if FC_PLATEAU_HOLD
/* Plateau hold state (see curve.h). */
typedef struct plateau_hold {
    int armed;  /* held HI for ARM_TICKS in a row, not left through the bottom since */
    int hi_n;   /* consecutive ticks at/over HI, capped at ARM_TICKS */
    int target; /* target to put back at resume, 1/256 C, -1 = none */
    int settled; /* target was held for STABLE ticks at/over HI (else: provisional) */
    int holding;
    int held_n; /* ticks of the current hold */
    int hi_run; /* consecutive ticks at/over HI while holding */
    int st_n;   /* ticks of the hold (log only) */
    int st_min; /* stats of the hold: ticks with the fan on the console minimum, */
    int st_peak; /* its highest fan, */
    int st_start; /* and the fan when it began (log only) */
    int lo_n;   /* consecutive ticks under HI - ENTRY_C (the start waits for START_TICKS) */
} plateau_hold;
#endif

typedef struct ctl_state {
    int desired;   /* duty to reach, %, -1 none */
    int pending;   /* highest of the current run of lower readings */
    int pending_n;
    int target;    /* last target decided, 1/256 C, -1 = not set */
    int ema_x16;   /* smoothed temp, 1/16 C, -1 none */
    int prev_duty; /* median duty of the previous tick */
    int duty_f;    /* median duty of this tick, -1 when none */
    int cooldown;
    int duty_hist[7];
    int duty_n;
    int dip_hold;
    int gain_x16; /* ICC gain, learned, 1/16 %/C */
    int gain_logged;
    int gain_p_x16; /* the same from samples with the servo 1.5 C or more over its target only:
                     * nearer the servo's own P gain (the one above drifts up at a steady fan,
                     * where the excess is small); the plateau band's offset uses it */
    int stable_n; /* ticks the duty has held within 1 % */
    int plat_log; /* log the plateau (the config's plateau_log), set by control.c */
    int servo_last;  /* channel 0's temp as last seen, 1/256 C, -1 none */
    int servo_tick;  /* the tick it was seen */
    int servo_rise;  /* how fast it climbed, 1/256 C per tick */
#if FC_JUMP_GUARD
    jump_hist jh;
    int guard_on;
#endif
#if FC_PLATEAU_HOLD
    plateau_hold ph;
    int plat_fast;  /* the plateau fan holds: control.c polls the temp fast */
    int tgt_still;  /* ticks the target has stayed the same */
    int hot_still;  /* ticks at/over HI with the target unchanged (the resume target's proof) */
    int plat_ts;    /* plateau: the servo's temp, smoothed, 1/256 C, -1 none */
    int plat_off;   /* plateau: the target's offset under it, 1/256 C */
    int resume_n;   /* ticks left of the post-resume hold, 0 = none */
    int land_low;   /* landing ticks with the fan on the minimum at a hot temp (log only) */
    int land_peak;  /* the landing's highest fan (log only) */
    int gain_hold;  /* ticks left without gain learning after a landing */
#endif
} ctl_state;

typedef struct ctl_input {
    int temp_raw;            /* CPU, else SoC sensor; >= 0 */
    int duty_pct;            /* -1 when unavailable */
    int tick;                /* control tick counter (about 1 s each) */
    int cmin;                /* the console's own minimum fan %, -1 unknown */
    fan_channel c0;          /* servo channel 0 as last read */
    int plat_on;             /* the plateau switch */
    int plat_pct;            /* fan % to hold on the plateau */
    const curve_config *cfg; /* the curve to follow */
} ctl_input;

void ctl_init(ctl_state *cs);

/* The curve is off: forget the per-session state. The learned gain, the
 * jump-guard history and the duty-settled count are kept. */
void ctl_reset(ctl_state *cs);

/* The console reset the fan target (a game started or closed): the target
 * remembered for a plateau resume belonged to the session before it. */
void ctl_forget_plateau(ctl_state *cs);
/* While the plateau holds and the temp is in the band at/over HI (the
 * hysteresis): the target to have in, a little over the temp so the ICC
 * answers the climb with the console minimum and not a spike, never over
 * the remembered target; -1 for none. */
int ctl_band_target(const ctl_state *cs, int temp_c);

/* One tick. Returns the target to write, 1/256 C. cs->target is not
 * updated: the caller sets it to the returned value once decided. */
int ctl_tick(ctl_state *cs, const ctl_input *in);