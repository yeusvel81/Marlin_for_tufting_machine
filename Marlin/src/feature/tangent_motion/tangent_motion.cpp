/**
 * @file tangent_motion.cpp
 * @brief Tangent Motion Feature Implementation
 */

#include "../../inc/MarlinConfig.h"
#include "../../module/planner.h"
#include "../../module/motion.h"
#include "../angle_utils.h"
#include "tangent_motion.h"

#if ENABLED(TANGENT_MOTION)

float TangentMotion::last_angle = 0.0f;
float TangentMotion::current_angle = 0.0f;
float TangentMotion::tangent_angle = 0.0f;
float TangentMotion::target_angle = 0.0f;

boolean is_tangent_motion_enabled = true;

static inline float radians_to_degrees(const float radians) {
  return radians * (180.0f / M_PI);
}

// Pick the equivalent rotation in [-180, 180] so a wrap at 0 degrees does not imply a full turn.
static inline float shortest_angular_delta(const float from_angle, const float to_angle) {
  float delta = to_angle - from_angle;
  while (delta > 180.0f) delta -= 360.0f;
  while (delta < -180.0f) delta += 360.0f;
  return delta;
}

TangentMotion tangent_motion;

float TangentMotion::tangent_angle_to_path(const xyze_pos_t &current_position, const xyze_pos_t &destination) {
  const float x1 = current_position[X_AXIS];
  const float y1 = current_position[Y_AXIS];
  const float x2 = destination[X_AXIS];
  const float y2 = destination[Y_AXIS];

  // A move with no XY displacement has no new path tangent.
  if (NEAR_ZERO(x2 - x1) && NEAR_ZERO(y2 - y1))
    return last_angle;

  current_angle = current_position[3];

  const float dx = x1 - x2;
  const float dy = y1 - y2;

  // This machine measures A = 0 along travel toward negative Y, not along positive X.
  tangent_angle = radians_to_degrees(atan2(dx, dy));
  target_angle = current_angle + shortest_angular_delta(current_angle, tangent_angle);
  last_angle = normalize_degrees(target_angle);

  #if ENABLED(DEBUG_TANGENT_MOTION)
    SERIAL_ECHO_MSG("current_angle: ");
    SERIAL_ECHOLN(current_angle);
    SERIAL_ECHO_MSG("tangent_angle: ");
    SERIAL_ECHOLN(tangent_angle);
    SERIAL_ECHO_MSG("target_angle: ");
    SERIAL_ECHOLN(target_angle);
  #endif

  return target_angle;
}

void TangentMotion::head_tangent_to_path(xyze_pos_t &current_position, xyze_pos_t &destination, const PlannerHints hints) {
  xyze_pos_t tangent_position = current_position;
  tangent_position[3] = tangent_angle_to_path(current_position, destination);

  tangent_motion.align_to_path(current_position, tangent_position, hints);
  planner.synchronize(); // Finish the prerotation before allowing the following XY move.

  // The subsequent XY move should keep the already reached A orientation.
  destination[3] = current_position[3];
}

void TangentMotion::align_to_path(xyze_pos_t &current_position, xyze_pos_t &destination, PlannerHints hints) {
  const float delta = destination[3] - current_position[3];
  if (NEAR_ZERO(delta)) return;

  const feedRate_t rotation_feedrate = A_rotation_feedrate_to_follow_tanget_motion;

  // Execute prerotation as a single compensated move. The standalone A move already
  // behaves correctly, so splitting it into many small blocks only introduces artifacts.
  planner.buffer_line(destination, rotation_feedrate, active_extruder, hints);
  planner.synchronize();
  current_position = destination;
  current_position[3] = normalize_degrees(current_position[3]);
  // Rebase the planner to the normalized A angle without rewriting its other axes.
  abce_pos_t machine_now = planner.get_axis_positions_mm();
  machine_now[3] = current_position[3];
  planner.set_machine_position_mm(machine_now);
}

#endif // TANGENT_MOTION





