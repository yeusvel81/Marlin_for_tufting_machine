/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2020 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */
#include "../../inc/MarlinConfig.h"


#if ENABLED(TANGENT_MOTION)
#include "tangent_motion.h"
#include "src/gcode/gcode.h"



 
/**
 * G550 enables automatic A-axis alignment; G551 disables it.
 * This changes the runtime setting only. It does not enqueue a move.
 */
void GcodeSuite::G550_551(const bool state) {

  tangent_motion.is_tangent_motion_enabled = state;
  
}
 


/**
 * With alignment enabled, motion handlers orient the needle to the XY path.
 */


#endif // TANGENT_MOTION
