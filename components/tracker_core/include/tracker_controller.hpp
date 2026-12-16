
#pragma once

#include "Iaxis.hpp"
#include "gps.hpp"
#include "shared_data.hpp"
#include "angle_history.hpp"
#include "TargetEstimator.hpp"
#include "regulator.hpp"

#define DEADZONE 1
#define MOTOR_TASK_STACK_SIZE 4096
#define DEADZONE_X 1.1
#define DEADZONE_Y 1

#define YOLO_ERROR_GAIN_Y 0.5
#define YOLO_ERROR_GAIN_X 0.4
#define ERR_X_TEST 1


enum class stand_state_t : std::uint8_t
{
    WAIT_FOR_CALIB = 0, // czekamy na calib z yolo
    TRACKING,               // trackujemy
    LOST_VISSION,       // yolo stracilo wizje
    ERROR
};

class TRACKER
{
    volatile  float target_angle{0.0f};
    const char *TRACKER_TAG = "Tracker";
    SharedNavigationData &nav_data;
    stand_state_t stand_state{stand_state_t::WAIT_FOR_CALIB};
    volatile float curr_angle{};
    float latitude{};
    float longitude{};
    bool is_homed{false};
    HISTORY history;
    TargetEstimator esimator;
    Regulator pd_ff_reg;
    int32_t prev_update_ms{0};
    float angle_speed_est{};
    float angle_est{};

    float azimuth{}; // azymuth z yolo

    Iaxis &axis_x;
    Iaxis &axis_y;

    void stepper_motor_thread_loop();

    void home_initialization();

    bool is_connection_timeout(uint32_t data_last_timestamp, uint32_t data_now_timestamp);

    bool deadzone_x();

    bool deadzone_y();

    float gps_angle();


public:
    TRACKER(SharedNavigationData &shared_data, Iaxis &x, Iaxis &y) : nav_data(shared_data), axis_x(x), axis_y(y) {}

    void update(std::uint32_t now_ms);

    void handle_tracking(int32_t dt_ms);
    

    stand_state_t get_state() const
    {
        return stand_state;
    }
};
