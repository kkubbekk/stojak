class TargetEstimator
{
     uint32_t prev_frame_time{0}; 
    float prev_frame_angle{0};
    bool first{true};
    float filtered_speed{}; 
    public:

    void estimate_speed_and_angle(uint32_t t_photo,float photo_angle,float *angle,float * speed)
    {
       
        if (first)
        {
            *angle = photo_angle;
            *speed = 0.0f;

            prev_frame_time = t_photo;
            prev_frame_angle = photo_angle;
            first = false;
            return;
        }

        if(t_photo <= prev_frame_time)
        {
          return;
        }  
        float dt =  static_cast<float>(t_photo - prev_frame_time)/1000.0f ;
        float raw_speed = (photo_angle - prev_frame_angle)/dt;
        filtered_speed = 0.7 * filtered_speed + 0.3 * raw_speed;
        *speed = filtered_speed;
        *angle = photo_angle;
        
       
        
        prev_frame_time = t_photo;
        prev_frame_angle = photo_angle;
    }

};