#ifndef YAW_MOTION_H
#define YAW_MOTION_H

#include <math.h>
#include <stdint.h>

/* Fixed-rate position planner for the single yaw axis.
 *
 * Position is stored in millidegrees. Velocity is stored in millidegrees per
 * control tick. One tick is YAW_CTRL_TICK_MS milliseconds.
 *
 * Units are chosen so the hot control path needs no physical-unit conversion:
 *   maximum velocity per tick = deg/s * tick_ms
 *   acceleration per tick^2  = deg/s^2 * tick_ms^2 / 1000
 */
#define YAW_CTRL_TICK_MS       10u
#define YAW_POS_MDEG_PER_DEG   1000
#define YAW_MAX_SPEED_DPS        300
#define YAW_ACCEL_DPS2          2000
#define YAW_SAFE_MIN_DEG         0
#define YAW_SAFE_MAX_DEG       180
#define YAW_MIN_SPEED_DPS        1

typedef struct {
  int32_t pos_mdeg;
  int32_t target_mdeg;
  int32_t vel_mdeg_per_tick;
  int32_t max_vel_mdeg_per_tick;
  int32_t min_mdeg;
  int32_t max_mdeg;
} YawMotion;

static inline int32_t yaw_abs_i32(int32_t value) {
  return value < 0 ? -value : value;
}

static inline void yaw_motion_init(YawMotion* motion, int32_t start_deg) {
  motion->min_mdeg = YAW_SAFE_MIN_DEG * YAW_POS_MDEG_PER_DEG;
  motion->max_mdeg = YAW_SAFE_MAX_DEG * YAW_POS_MDEG_PER_DEG;
  int32_t start = start_deg * YAW_POS_MDEG_PER_DEG;
  if (start < motion->min_mdeg) {
    start = motion->min_mdeg;
  }
  if (start > motion->max_mdeg) {
    start = motion->max_mdeg;
  }
  motion->pos_mdeg = start;
  motion->target_mdeg = start;
  motion->vel_mdeg_per_tick = 0;
  motion->max_vel_mdeg_per_tick =
      YAW_MAX_SPEED_DPS * (int32_t)YAW_CTRL_TICK_MS;
}

static inline void yaw_motion_set_target_deg(YawMotion* motion,
                                             int32_t target_deg) {
  int32_t target = target_deg * YAW_POS_MDEG_PER_DEG;
  if (target < motion->min_mdeg) {
    target = motion->min_mdeg;
  }
  if (target > motion->max_mdeg) {
    target = motion->max_mdeg;
  }
  motion->target_mdeg = target;
}

/* Set the cruise limit for following moves. Accept 1..YAW_MAX_SPEED_DPS. */
static inline void yaw_motion_set_speed_dps(YawMotion* motion,
                                            int32_t speed_dps) {
  if (speed_dps < YAW_MIN_SPEED_DPS) {
    speed_dps = YAW_MIN_SPEED_DPS;
  }
  if (speed_dps > YAW_MAX_SPEED_DPS) {
    speed_dps = YAW_MAX_SPEED_DPS;
  }
  motion->max_vel_mdeg_per_tick = speed_dps * (int32_t)YAW_CTRL_TICK_MS;
}

/* Advance one 10 ms tick.
 *
 * Velocity is bounded to YAW_MAX_SPEED_DPS and changes by at most the
 * configured acceleration per tick. The speed requested at each tick is the
 * smaller of the cruise limit and sqrt(2*a*remaining distance), so the planner
 * starts braking early enough for a large target jump. On a retarget while
 * moving, the same formula brakes the old velocity before reversing.
 */
static inline void yaw_motion_step(YawMotion* motion) {
  const int32_t accel_per_tick2 = (int32_t)(
      ((int64_t)YAW_ACCEL_DPS2 * YAW_CTRL_TICK_MS * YAW_CTRL_TICK_MS) /
      1000);

  const int32_t error = motion->target_mdeg - motion->pos_mdeg;
  if (error == 0) {
    motion->vel_mdeg_per_tick = 0;
    return;
  }

  const int32_t direction = error > 0 ? 1 : -1;
  double speed_mag =
      sqrt(2.0 * (double)accel_per_tick2 * (double)yaw_abs_i32(error));
  if (speed_mag > (double)motion->max_vel_mdeg_per_tick) {
    speed_mag = (double)motion->max_vel_mdeg_per_tick;
  }
  const int32_t desired_vel =
      (int32_t)(direction > 0 ? speed_mag : -speed_mag);

  int32_t dv = desired_vel - motion->vel_mdeg_per_tick;
  if (dv > accel_per_tick2) {
    dv = accel_per_tick2;
  } else if (dv < -accel_per_tick2) {
    dv = -accel_per_tick2;
  }
  motion->vel_mdeg_per_tick += dv;

  int32_t next = motion->pos_mdeg + motion->vel_mdeg_per_tick;
  if ((error > 0 && next >= motion->target_mdeg) ||
      (error < 0 && next <= motion->target_mdeg)) {
    motion->pos_mdeg = motion->target_mdeg;
    motion->vel_mdeg_per_tick = 0;
    return;
  }

  /* Hard mechanical guard for a very late retarget or an unusual caller. */
  if (next > motion->max_mdeg) {
    next = motion->max_mdeg;
    motion->vel_mdeg_per_tick = 0;
  } else if (next < motion->min_mdeg) {
    next = motion->min_mdeg;
    motion->vel_mdeg_per_tick = 0;
  }
  motion->pos_mdeg = next;
}

/* Same nominal mapping as the earlier 500..2500 us SG90 helper, but now the
 * position is fractional degrees in millidegrees and rounded to nearest us. */
static inline uint32_t yaw_motion_pulse_us(const YawMotion* motion) {
  const int64_t numerator =
      (int64_t)motion->pos_mdeg * 2000 + 90000; /* + half of 180000 */
  return (uint32_t)(500 + numerator / 180000);
}

#endif /* YAW_MOTION_H */
