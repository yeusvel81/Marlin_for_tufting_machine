#include "../../inc/MarlinConfig.h"
#include "../../module/planner.h"
#include "../angle_utils.h"

#if ENABLED(NEEDLE_ECCENTRIC_COMPENSATION_FEATURE)

#include "eccentric_compensation.h"

EccentricCompensation eccentric_compensation;

float phi_2 = 0.0f;

float phi_2_DEVIATION[2] = { 0.0f, 0.0f };

xyze_pos_t EccentricCompensation::eccentric_error(xyze_pos_t &current_position, const xyze_pos_t &cartesian_position) {
  UNUSED(current_position);
  xyze_pos_t cartesian_eccentric_correction = { 0.0f, 0.0f, 0.0f, 0.0f };

  // Skip the offset inside the 20 mm perimeter margin to avoid shifting a target at the travel boundary.
  const bool inside_safe_area =
    cartesian_position[X_AXIS] >= 20.0f && cartesian_position[X_AXIS] <= X_BED_SIZE - 20.0f
    && cartesian_position[Y_AXIS] >= 20.0f && cartesian_position[Y_AXIS] <= Y_BED_SIZE - 20.0f;

  if (!inside_safe_area || !is_eccentric_compensation_enabled)
    return cartesian_eccentric_correction;

  // Use the target A orientation for the needle offset before converting to motor coordinates.
  phi_2 = normalize_degrees(cartesian_position[3]);

  // The commanded cartesian target is the desired needle-tip position.
  // Tangent motion uses an angular convention where A=0 aligns with -Y,
  // so the eccentric offset vector must use the opposite cartesian signs.
  cartesian_eccentric_correction[X_AXIS] = -needle_deviation_from_center * sin(radians(phi_2));
  cartesian_eccentric_correction[Y_AXIS] = -needle_deviation_from_center * cos(radians(phi_2));

  #if ENABLED(DEBUG_NEEDLE_ECCENTRIC_COMPENSATION_FEATURE)
    SERIAL_ECHO_MSG("phi_2 : ");
    SERIAL_ECHOLN(phi_2);
    SERIAL_ECHO_MSG("cartesian_position X: ");
    SERIAL_ECHOLN(cartesian_position[X_AXIS]);
    SERIAL_ECHO_MSG("cartesian_position Y: ");
    SERIAL_ECHOLN(cartesian_position[Y_AXIS]);
    SERIAL_ECHO_MSG("cartesian_position Z: ");
    SERIAL_ECHOLN(cartesian_position[Z_AXIS]);
    SERIAL_ECHO_MSG("cartesian_position A: ");
    SERIAL_ECHOLN(cartesian_position[3]);
    SERIAL_ECHO_MSG("cartesian_eccentric_correction X: ");
    SERIAL_ECHOLN(cartesian_eccentric_correction[X_AXIS]);
    SERIAL_ECHO_MSG("cartesian_eccentric_correction Y: ");
    SERIAL_ECHOLN(cartesian_eccentric_correction[Y_AXIS]);
  #endif

  return cartesian_eccentric_correction;
}

#endif








