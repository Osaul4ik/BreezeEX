#pragma once

#include <stdint.h>

#define FC_CURVE_MAX_POINTS 30
#define FC_TEMP_MIN_C 30
#define FC_TEMP_MAX_C 100
/* The console never runs the fan slower (its floor in the menus), so curve
 * points start here. */
#define FC_FAN_MIN_PCT 13
#define FC_DEFAULT_WEB_PORT 2878

/* ICC target used by the firmware's own curve (OnionHEN calls this the
 * automatic threshold). Writing it restores stock behavior. */

/* Past this temperature the controller is overridden regardless of points. */
#define FC_SAFETY_TEMP_C 88
#define FC_SAFETY_TARGET_C 33

/* Closed-loop target steering limits */
/* The ICC only adds fan while the temperature is above the target, so the
 * lowest target sets how much fan the curve can ask for at a given temp.
 * 33 C meant no extra fan at all at a 33 C idle; 20 C leaves room. */
#define FC_TARGET_MIN_C 20
#define FC_TARGET_MAX_C 90
#define FC_CTL_DEADBAND_PCT 2    /* fan over the curve by more -> less fan */
#define FC_CTL_DEADBAND_UP_PCT 2 /* fan under the curve by more -> more fan */
/* Fine steps (1/256 C): half of what the error needs at the ICC gain,
 * clamped, then a short settle. */
#ifndef FC_CTL_STEP_NUM
#define FC_CTL_STEP_NUM 128 /* a step is this/256 of the C the error needs at the learned gain */
#endif
#define FC_CTL_FINE_MIN 8   /* ~0.03 C */
#define FC_CTL_FINE_MAX 512 /* 2 C */
#define FC_CTL_FINE_COOLDOWN_TICKS 3
/* Fan under the curve by this much with the target far above the temp: park
 * the target just above the temp. A no-op for the fan, but it undoes the
 * wind-up from an idle the console keeps louder than the curve (target up at
 * 88 C while gaming at 74 C, fan held at 23% with the curve at 27%). */
#define FC_CTL_PARK_PCT 3
/* A target this far over the temp is wound up, not steering: any shortfall
 * at all parks it (in game the curve sits 1-2% over the console's minimum,
 * which a 3% threshold never saw, so the fan read as stuck). */
#define FC_CTL_WOUND_C 4
/* Ticks (1 s) to hold after a target step before the next one: the ICC's
 * duty response lags a few seconds and the 7-sample median adds ~3 more, so
 * stepping sooner acts on a duty reading that predates the last step. */
#define FC_CTL_COOLDOWN_TICKS 5
/* Fan this far over the curve with the target at/below the temp triggers an
 * immediate jump of the target (see fc_control_loop). Twice the deadband: the
 * deadband is the error the loop already tolerates, so this is the first
 * error it should stop walking toward. */
#define FC_CTL_ESCAPE_PCT (2 * FC_CTL_DEADBAND_PCT)
/* ICC gain: % of fan duty per C the servo's temperature is over its target.
 * Every step size and jump below is derived from it. It is measured on the
 * console (see learn_gain in control.c) and starts from the value the steps
 * were originally tuned for (~8 %/C near the operating point). */
#define FC_CTL_GAIN_DEF 8
#define FC_CTL_GAIN_MIN 3
#define FC_CTL_GAIN_MAX 25
/* Jump guard. Pausing a game or opening a menu drops the temp ~10 C and
 * leaving it jumps straight back. Whatever the target was in the pause, a
 * 12 C jump puts the temp that far over it and the ICC answers within a
 * second, before the loop can step. So Breeze remembers the temp it keeps
 * coming back to (the highest per-minute mean of the last FC_JUMP_MINUTES:
 * means, so a 1-2 s spike never counts) and, while the temp is at least
 * FC_JUMP_MIN_C under it, keeps the target where the ICC gives exactly the
 * curve's duty AT that temp. Cost: in the pause the fan sits at the console's
 * minimum, under the curve, instead of on it. 0 turns the guard off. */
#define FC_JUMP_GUARD 1
#define FC_JUMP_MINUTES 30
#define FC_JUMP_BUCKET_TICKS 60 /* one control tick is ~1 s */
#define FC_JUMP_MIN_C 8
/* The guard holds for this many ticks at most per stay under the jump temp.
 * A pause or a menu is over in seconds; a temp that stays down is a real
 * cooldown (the game got lighter), and the fan then slides down with it
 * (FC_RAMP_*) instead of sitting on the console minimum under the curve. */
#define FC_JUMP_HOLD_TICKS 20
/* Plateau. Pausing a game drops the temp from the gaming range into
 * FC_PLATEAU_LO_C..FC_PLATEAU_HI_C. Once the temp has held FC_PLATEAU_HI_C or
 * more for FC_PLATEAU_ARM_TICKS in a row (a single noisy reading never arms
 * it), the target (the ICC setting) written at that point is remembered. As
 * long as the temp then stays under HI, the fan is steered to a fixed
 * duty, the plateau fan (plateau_pct in the config, FC_PLATEAU_DEF_PCT by
 * default), instead of the curve. The moment the temp is back at/over HI
 * (resume), the remembered target is written again, so unpausing lands on
 * the same fan speed instead of overshooting.
 * While it holds, the temperature is read FC_PLATEAU_FAST_HZ times a second
 * (everything else stays at once a second) so the resume is seen within a
 * quarter of a second, before the ICC answers the jump with a fan spike.
 * It lets go when the temp is back at/over HI or falls under
 * LO - FC_PLATEAU_LO_HYST_C (a pause drops to ~64 C at once and slides to
 * ~56 C over two minutes, so 60 C ended every longer pause): an exit
 * exactly at LO would flap there. After the bottom exit it only arms again
 * from above. Reaching the band from below (50 -> 60 -> 70) never holds.
 * Switched on/off, the fan % and the logging are config settings (web panel,
 * breeze.conf: plateau, plateau_pct, plateau_log). FC_PLATEAU_HOLD 0 compiles
 * the feature out. */
#define FC_PLATEAU_HOLD 1
#define FC_PLATEAU_DEF_ON 1
#define FC_PLATEAU_DEF_PCT 28
#define FC_PLATEAU_DEF_LOG 1
/* The panel's Logging switch (config key log=): off writes nothing to
 * breeze.log or the console output. */
#define FC_LOG_DEF_ON 1
#ifndef FC_PLATEAU_FAST_HZ
#define FC_PLATEAU_FAST_HZ 10 /* temperature reads per second while holding */
#endif
#define FC_PLATEAU_HI_C 70
#define FC_PLATEAU_LO_C 55
#define FC_PLATEAU_LO_HYST_C 3
#define FC_PLATEAU_ARM_TICKS 3
#define FC_PLATEAU_LOG_TICKS 5 /* shorter holds are not logged */
/* Plateau steering (see steer_plateau). The ICC kicks the fan up when the
 * target drops fast (5 C/s: +30-45 %), so the target comes down at most
 * FC_PLATEAU_DOWN_C256 a tick (0.15 C, faster than a pause slides), or
 * FC_PLATEAU_SLEW_C256 (1 C) while it is still far over the servo's temp.
 * Its offset under that temp moves in steps on the settled fan: the error
 * over FC_PLATEAU_STEP_PCT_PER_C (% per C; 5 % short is 0.25 C), at most
 * FC_PLATEAU_STEP_MAX_C256 (0.3 C), within +-FC_PLATEAU_OFF_MAX_C. The fan
 * more than FC_PLATEAU_LIFT_PCT over the plateau fan puts the target over
 * the servo's temp at once.
 *
 * The plateau fan is a floor, not a fixed value: the duty to reach is the
 * larger of it and the curve at the raw temp, so a game that warms up again
 * under HI takes the fan up with it. The target starts from the model's
 * offset for that duty (FC_PLATEAU_FF_MAX_C at most) and the steps only
 * correct the rest. It is raised (less fan) at most FC_PLATEAU_UP_C256 a
 * tick, and not at all while the fan is short: a target that follows every
 * jump of the servo's noisy temp up and comes down slowly sits on the upper
 * swings, and a climbing temp then released the fan before it raised it. */
#define FC_PLATEAU_SLEW_C256 256
#define FC_PLATEAU_DOWN_C256 38
#define FC_PLATEAU_STEP_PCT_PER_C 20
#define FC_PLATEAU_STEP_MAX_C256 77
#define FC_PLATEAU_OFF_MAX_C 4
#define FC_PLATEAU_UP_C256 77
#define FC_PLATEAU_FF_MAX_C 6
/* The servo's temp is smoothed against noise, but a fall this big (C) that
 * shows in FC_PLATEAU_FALL_TICKS readings in a row is taken at once: the fall
 * at the start of a pause. A rise is never taken at once, and a single
 * reading under the average is noise. */
#define FC_PLATEAU_TS_SNAP_C 2
#define FC_PLATEAU_FALL_TICKS 2
#define FC_PLATEAU_LIFT_PCT 6
/* The target remembered for the resume is one that has stayed put for this
 * many ticks, not the last one written: a one-tick escape or a step in
 * progress when the game is paused is not where the fan was settled. The
 * first target at/over HI after a start or a console reset is taken at once,
 * so the hold always has something to put back. 0 = the last target, as
 * before. */
#ifndef FC_PLATEAU_STABLE_TICKS
#define FC_PLATEAU_STABLE_TICKS 5
#endif
/* After a resume the remembered target is held this many ticks at most,
 * with no steps: it gave the curve's fan at this temp before the pause, and
 * the fan reading only means something again once the servo's own (lagging)
 * temp has climbed back. The hold ends early once that temp has stopped
 * climbing (FC_PLATEAU_RESUME_SETTLED_C256 per tick or less) for a few
 * ticks. */
#define FC_PLATEAU_RESUME_TICKS 30
#define FC_PLATEAU_RESUME_MIN_TICKS 5
#define FC_PLATEAU_RESUME_SETTLED_C256 13 /* 0.05 C */
/* The console resetting the fan target (a game starting or closing, seen as
 * a real firmware reset, not another tool) ends the plateau: the remembered
 * target belonged to the session before it. 0 = keep it, as before. */
#ifndef FC_PLATEAU_RESET_CLEARS
#define FC_PLATEAU_RESET_CLEARS 1
#endif
/* The fan speed is ramped, not jumped. The duty the controller steers to
 * (ctl_state.desired) follows the curve's duty (ctl_state.goal) by 1 % per
 * FC_RAMP_UP_TICKS ticks upward and 1 % per FC_RAMP_DOWN_TICKS downward, so
 * a temp that wanders (75 C at 36 % -> 71 C at 31 % -> the plateau at 28 %)
 * brings the fan down in a slow slide instead of stepping through the values
 * as the temp wanders, and the fan does not keep going loud-quiet-loud. Up is
 * quicker: a warm game needs the cooling. From FC_RAMP_FAST_C up the ramp is
 * off going up (1 % a tick). Both are ticks (~1 s). */
#ifndef FC_RAMP_DOWN_TICKS
#define FC_RAMP_DOWN_TICKS 10
#endif
#ifndef FC_RAMP_UP_TICKS
#define FC_RAMP_UP_TICKS 2
#endif
#define FC_RAMP_FAST_C 80
/* Raw temp this far under the EMA counts as a dip (loading screens drop the
 * CPU ~10-15 C for a second or two). After it ends, steps that lower the
 * target wait this many ticks for the ICC duty to recover on its own. */
#define FC_DIP_C 5
#define FC_DIP_HOLD_TICKS 10
/* Raw temp this far over the EMA counts as a fast rise (rise gate). */
#define FC_RISE_C 3
/* The servo works from its own filtered temperature, which trails the
 * sensor by seconds: after a resume (or any jump) it is still climbing while
 * the fan sits on the console's minimum, and a step down then lands on top of
 * the ICC catching up (fan 23 % -> 44 % with the curve at 32 %). While it
 * climbs this fast (1/256 C per tick, 0.5 C/s) the loop asks for no more fan. */
#define FC_SERVO_RISE_C256 128

/* Web panel write token: hex chars, without the terminator. */
#define FC_TOKEN_LEN 32

typedef struct curve_point {
    int temp_c;  /* boundary */
    int fan_pct; /* desired fan duty at/above this boundary */
} curve_point;

#define FC_PRESET_NAME_MAX 40

typedef struct curve_config {
    int enabled;     /* custom curve active */
    int web_enabled; /* embedded web panel */
    int web_port;
    int plateau;     /* plateau fan on */
    int plateau_pct; /* fan duty held on the plateau, FC_FAN_MIN_PCT..100 */
    int plateau_log; /* log the plateau */
    int log;         /* write breeze.log at all (the panel's Logging switch) */
    int points_count;
    curve_point points[FC_CURVE_MAX_POINTS]; /* ascending by temp after sanitize */
    char token[FC_TOKEN_LEN + 1]; /* required on web panel POSTs */
    /* The active preset, the one an applied edit is saved into; "" for none. */
    char preset[FC_PRESET_NAME_MAX + 1];
} curve_config;

void fc_defaults(curve_config *c);

/* Clamp every field, sort points ascending, collapse duplicate boundaries. */
void fc_sanitize(curve_config *c);

/* Same point-level clamps for a bare count/array (used for presets). */
void fc_sanitize_points(int *count, curve_point *points);

/* Fan duty at a temperature, for sorted points with strictly increasing
 * temps: straight lines between the points, flat at the first/last point
 * outside their range. Integer math, truncated toward the left point; the
 * web panel and the Breeze app compute and draw the same values. */
int fc_eval_points(const curve_point *p, int n, int temp_c);

/* fc_eval_points with the config's points. */
int fc_evaluate(const curve_config *c, int temp_c);