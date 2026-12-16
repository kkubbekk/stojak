#include "regulator.hpp"
#include <cmath>

    float Regulator::angle_pd_regulator(float speed_est, float angle, float angle_setpoint,float dt_sec)
    {
        float D =0;

        float error = std::remainderf((angle_setpoint - angle),360.0f);

        float P = KP * error;

        if(dt_sec > 0)
        {
            D = KD * (error - prev_error) / dt_sec;
        }
        
        prev_error = error;

        return P; /* + speed_est + D; */

        
    }


    // float Regulator::get_velocity()
// {

// }
