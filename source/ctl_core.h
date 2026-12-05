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
 *   pick_desired    the duty the curve wants (goal): the curve at the demand
 *                   temp, up at once, down only after 3 lower readings;
 *                   while the plateau holds, the larger of the plateau fan
 *                   and the curve at the raw temp. The duty to reach
 *                   (desired) follows it by 1 % per FC_RAMP_UP_TICKS up and
 *                   FC_RAMP_DOWN_TICKS down: the fan slides, it does not
 *                   jump with every wander of the temp.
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
 *                 answer on its own, so do not step down yet. Only while the
 *                 target is at/under that temp: over it the ICC answers
 *                 nothing, and waiting leaves the fan on the console
 *                 minimum.
 *     skip        more fan wanted (or a wound-up target to park) and the
 *                 target sits above the temp: moving it down changes
 *                 nothing, so jump to just above the temp; for more fan,
 *                 take the first step at once too (half of the way to
 *                 where the model puts the wanted duty), or the ICC would
 *                 not act for several cooldowns.
 *     escape      fan more than 4 % over the curve with the target at/under
 *                 the temp: jump to where the model puts the curve's duty,
 *                 ignoring the cooldown.
 *     cooldown    after any move, wait before the next one.
 *     step        else, a proportional step (half of what err needs at the
 *                 learned gain), unless the duty is already moving our way.
 *     plateau     while the plateau holds, none of the rules above run:
 *                 steer_plateau() steers to the plateau duty, lowering the
 *                 target only gently (the ICC kicks the fan up when it
 *                 drops fast), raising it gently too and never while the
 *                 fan is short, and lifting it at once when the fan is far
 *                 over.
 *     jump guard  while the temp is well under the one the console keeps
 *                 coming back to, never go lower than the target that gives
 *                 the curve's duty at that temp.
 *     clamp       FC_TARGET_MIN_C .. max(FC_TARGET_MAX_C, stock).
 *     resume      for a while after the plateau ends at/over its upper bound
 *                 (the game resumed), the remembered target is kept as it
 *                 is: the servo's own temp needs seconds to climb back, the
 *                 fan sits on the console minimum meanwhile, and stepping on
 *                 that reading overshoots once it has (see
 *                 FC_PLATEAU_RESUME_TICKS).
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
    int holding;
    int held_n; /* ticks of the current hold */
} plateau_hold;
#endif

typedef struct ctl_state {
    int goal;      /* duty the curve wants (plateau fan as the floor), %, -1 none */
    int desired;   /* duty to reach: goal, ramped (FC_RAMP_*_TICKS), %, -1 none */
    int ramp_n;    /* ticks since desired last moved */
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
    int stable_n; /* ticks the duty has held within 1 % */
    int plat_log; /* log the plateau (the config's plateau_log), set by control.c */
    int servo_last;  /* channel 0's temp as last seen, 1/256 C, -1 none */
    int servo_tick;  /* the tick it was seen */
    int servo_rise;  /* how fast it climbed, 1/256 C per tick */
#if FC_JUMP_GUARD
    jump_hist jh;
    int guard_on;
    int guard_n;  /* ticks the temp has been under the jump temp */
#endif
#if FC_PLATEAU_HOLD
    plateau_hold ph;
    int plat_fast;  /* the plateau fan holds: control.c polls the temp fast */
    int tgt_still;  /* ticks the target has stayed the same */
    int plat_ts;    /* plateau: the servo's temp, smoothed, 1/256 C, -1 none */
    int plat_off;   /* plateau: the target's offset under it, beyond the model's, 1/256 C */
    int plat_dn;    /* plateau: readings in a row far under the smoothed servo temp */
    int resume_n;   /* ticks left of the post-resume hold, 0 = none */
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

/* One tick. Returns the target to write, 1/256 C. cs->target is not
 * updated: the caller sets it to the returned value once decided. */
int ctl_tick(ctl_state *cs, const ctl_input *in);