#include "tracker_controller.hpp"
#include "shared_data.hpp"

#include <cmath>
#include <cstdio>

void TRACKER::handle_tracking(int32_t dt_ms)
{

  if (nav_data.new_yolo_data.exchange(false))
  {
    std::uint32_t delay_ms = nav_data.yolo_proc_time + CONST_LINK_DELAY_MS;
    std::uint32_t last_ts = nav_data.yolo_last_timestamp;
    std::uint32_t target_ts = (last_ts > delay_ms) ? (last_ts - delay_ms) : 0;
    float hist_angle = history.get_angle_at(target_ts);
    float err_x = nav_data.latest_yolo_error_x;
    target_angle = err_x * ERR_X_TEST + axis_x.get_axis_angle(); // tymczasowo zamiast hist_angle (test izolacji)
    

    esimator.estimate_speed_and_angle(target_ts, target_angle, &angle_est, &angle_speed_est);

    if (deadzone_y())
      axis_y.move_by_delta(YOLO_ERROR_GAIN_Y * nav_data.latest_yolo_error_y);

    if (deadzone_x())
      axis_x.move_to_angle(target_angle);
    std::printf("YOLO dt_ms=%lu curr=%.2f hist=%.2f err=%.2f tgt=%.2f proc=%lu\n",
                static_cast<unsigned long>(dt_ms),
                axis_x.get_axis_angle(),
                hist_angle,
                err_x,
                target_angle,
                static_cast<unsigned long>(nav_data.yolo_proc_time.load()));

                 float calculated_speed = pd_ff_reg.angle_pd_regulator(angle_speed_est, axis_x.get_axis_angle(),
                                                        angle_est, dt_ms/1000.0f);

                 std::printf("angle_speed_est: %f.2 , angle_est: %f.2\n",angle_speed_est,angle_est);

  }
   float calculated_speed = pd_ff_reg.angle_pd_regulator(angle_speed_est, axis_x.get_axis_angle(),
                                                        angle_est, dt_ms/1000.0f);

    // if (deadzone_x())
  axis_x.set_velocity(calculated_speed);
}

void TRACKER::home_initialization()
{
}

bool TRACKER::deadzone_x()
{
  if (std::abs(nav_data.latest_yolo_error_x) > DEADZONE_X)
  {
    return true;
  }
  return false;
}
bool TRACKER::deadzone_y()
{
  if (std::abs(nav_data.latest_yolo_error_y) > DEADZONE_Y)
  {
    return true;
  }
  return false;
}

bool TRACKER::is_connection_timeout(uint32_t data_last_timestamp, uint32_t data_now_timestamp)
{
  bool err{false};

  if (data_now_timestamp - data_last_timestamp > 500ULL)
  {
    // ESP_LOGI(TRACKER_TAG, "Wyjebalo sie komunikacja");
    err = true;
  }
  // pozniej dodamy naprzyklad timeout z gps esp nowczy tam lora

  return err;
}

float TRACKER::gps_angle()
{
  float d_lat = static_cast<float>(nav_data.target_gps_lat - nav_data.base_lat);
  float d_lon = static_cast<float>((nav_data.target_gps_lon - nav_data.base_lon) * cosf(nav_data.base_lat * 1e-7f * M_PI / 180.0f));

  return atan2f(d_lon, d_lat) * 180.0f / M_PI;
}

void TRACKER::update(std::uint32_t now_ms)
{
  float dt_ms = now_ms - prev_update_ms;
  prev_update_ms = now_ms;

  history.push(now_ms, axis_x.get_axis_angle());
  switch (stand_state)
  {
  case stand_state_t::WAIT_FOR_CALIB:
    if (nav_data.request_homing.exchange(false, std::memory_order_relaxed))
    {
      target_angle = nav_data.base_azimuth;
      nav_data.yolo_last_timestamp = now_ms;
      axis_x.set_current_pos_as_azimuth(nav_data.base_azimuth);
      history.clear();
      stand_state = stand_state_t::TRACKING;
      is_homed = true;
      angle_speed_est = 0.0f;
      angle_est = nav_data.base_azimuth;
    }
    break;

  case stand_state_t::TRACKING:
    if (!is_connection_timeout(nav_data.yolo_last_timestamp, now_ms))
    {
      if (nav_data.yolo_target_lost)
      {
        stand_state = stand_state_t::LOST_VISSION;
        break;
      }
      handle_tracking(dt_ms);
    }
    else
    {
      stand_state = stand_state_t::ERROR;
    }
    break;

  case stand_state_t::ERROR:
    axis_x.set_velocity(0.0f);
    if (!is_connection_timeout(nav_data.yolo_last_timestamp, now_ms) && is_homed) /*&& !is_connection_timeout(nav_data.gps_last_timestamp, now_ms)) */
    {
      stand_state = stand_state_t::TRACKING;
    }

    break;

  case stand_state_t::LOST_VISSION:
    if (!is_connection_timeout(nav_data.yolo_last_timestamp, now_ms) && nav_data.yolo_target_lost == false)
    {
      stand_state = stand_state_t::TRACKING;
      break;
    }
    if (is_connection_timeout(nav_data.gps_last_timestamp, now_ms))
    {
      stand_state = stand_state_t::ERROR;
    }
    if (nav_data.target_gps_lat != 0.0f && nav_data.target_gps_lon != 0.0f)
    {
      axis_x.move_to_angle(gps_angle());
    }

    // if(gps_timeout to tez sie doda pozniej nalora)
    // liczenie rzeczy z gpska

    break;

  default:
    break;
  }
}