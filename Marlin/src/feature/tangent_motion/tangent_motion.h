#pragma once

/**
 * @file tangent_motion.h
 * @brief Tangent Motion Feature for Marlin
 */

#include "../../inc/MarlinConfig.h"
#include "../../module/planner.h"

#if ENABLED(TANGENT_MOTION)

class TangentMotion {
public:
    
   
    // Default runtime state; G550 and G551 override it without moving the head.
    boolean is_tangent_motion_enabled = true;

    // Prerotate, then make the pending XY destination retain the reached A angle.
    void head_tangent_to_path(xyze_pos_t &current_position, xyze_pos_t &destination, const PlannerHints hints =  PlannerHints());
    
    void align_to_path(xyze_pos_t &current_position, xyze_pos_t &destination, PlannerHints hints =  PlannerHints());

    static float tangent_angle_to_path(const xyze_pos_t &current_position, const xyze_pos_t &destination);
   
private:
    static float last_angle;
    static float current_angle;
    static float tangent_angle;
    static float target_angle;

    
    
    
};

extern TangentMotion tangent_motion;

#endif // TANGENT_MOTION