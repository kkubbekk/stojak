constexpr float KP = 10;
constexpr float KD = 0.05;

class Regulator
{
    float prev_error{};

    public:

    float angle_pd_regulator(float speed_est, float angle, float angle_setpoint,float dt_sec);
  
    
    
};