#pragma once

/**
 * @file eccentric_compensation.h
 * @brief Eccentric Compensation Feature for Marlin
 */

#include "../../inc/MarlinConfig.h"



#if ENABLED(NEEDLE_ECCENTRIC_COMPENSATION_FEATURE)

class EccentricCompensation {
public:
    
   
    // Compensation starts disabled; G552 and G553 control it at runtime.
    boolean is_eccentric_compensation_enabled = false;

    

   //xyze_pos_t deviation(xyze_pos_t current_position);

   //xyze_pos_t apply_cartesian_compensation(xyze_pos_t cartesian_position);

   xyze_pos_t eccentric_error(xyze_pos_t &current_position,const xyze_pos_t &cartesian_position);
   
private:

    xyze_pos_t cartesian_eccentric_correction = {0.0f, 0.0f, 0.0f, 0.0f };
    
    
};

extern EccentricCompensation eccentric_compensation;

#endif // EccentricCompensation