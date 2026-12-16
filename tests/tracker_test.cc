#include <gtest/gtest.h>
#include "Iaxis.hpp"
#include "tracker_controller.hpp"
#include "TargetEstimator.hpp"
class mock_axis : public Iaxis
{
public:
  int move_by_delta_cnt{0};
  float last_delta{0.0f};
  int move_by_angle_cnt{0};
  float last_angle{0.0f};
  float azimuth_set{-1.0f};
  bool stopped{true};

  void move_to_angle(float angle) override
  {
    move_by_angle_cnt++;
    last_angle = angle;
  }

  void move_by_delta(float delta) override
  {
    move_by_delta_cnt++;
    last_delta = delta;
  }

  bool is_stopped() override
  {
    return stopped;
  }

  void set_current_pos_as_azimuth(float azimuth_deg) override
  {
    azimuth_set = azimuth_deg;
  }
  float get_axis_angle() override
  {
    return 0.0f;
  }
};

TEST(tracker_test, HomingSetsAzimuthAndGoesIdle)
{
  SharedNavigationData data;
  mock_axis x;
  mock_axis y;
  TRACKER mock_tracker(data, x, y);

  data.base_azimuth = 45.0f;
  data.request_homing = true;

  mock_tracker.update(100);

  EXPECT_EQ(mock_tracker.get_state(), stand_state_t::TRACKING);
  EXPECT_FLOAT_EQ(x.azimuth_set, data.base_azimuth);
}

TEST(tracker_test, NoConnectionGoesError)
{
  SharedNavigationData data;
  mock_axis x;
  mock_axis y;
  TRACKER mock_tracker(data, x, y);

  data.base_azimuth = 45.0f;
  data.request_homing = true;

  mock_tracker.update(100);
  mock_tracker.update(700);

  EXPECT_EQ(mock_tracker.get_state(), stand_state_t::ERROR);
}

TEST(tracker_test, NoYoloDataGoesGps)
{
  SharedNavigationData data;
  mock_axis x;
  mock_axis y;
  TRACKER mock_tracker(data, x, y);

  data.base_azimuth = 45.0f;
  data.request_homing = true;

  mock_tracker.update(300);
  data.yolo_target_lost = true;

  mock_tracker.update(301);
  EXPECT_EQ(mock_tracker.get_state(), stand_state_t::LOST_VISSION);
}

TEST(tracker_test, axis_test)
{
  SharedNavigationData data;
  mock_axis x;
  mock_axis y;
  TRACKER mock_tracker(data, x, y);

  data.base_azimuth = 45.0f;
  data.request_homing = true;

  mock_tracker.update(7);
  EXPECT_FLOAT_EQ(x.azimuth_set, 45.0f);

  data.yolo_target_lost = false;
  data.new_yolo_data = true;
  data.latest_yolo_error_x = 123.1f;
  data.latest_yolo_error_y = 10.0f;
  mock_tracker.update(10);
  mock_tracker.update(13);

  EXPECT_FLOAT_EQ(x.last_delta, 123.1f*YOLO_ERROR_GAIN_X);
  EXPECT_FLOAT_EQ(y.last_delta, 10.0f*YOLO_ERROR_GAIN_Y);
}

// ============================================================================
// OD TEJ LINIJKI TESTY WYGENEROWANE PRZEZ AI (LLM)
// ============================================================================

class TrackerTest : public ::testing::Test
{
protected:
  SharedNavigationData data;
  mock_axis x;
  mock_axis y;
  TRACKER tracker{data, x, y};

  void home_at(std::uint32_t now_ms, float azimuth = 45.0f)
  {
    data.base_azimuth = azimuth;
    data.request_homing = true;
    data.yolo_target_lost = false;
    data.gps_last_timestamp = now_ms;
    tracker.update(now_ms);
  }
};

TEST_F(TrackerTest, StartsInWaitForCalibAndIgnoresTimeout)
{
  EXPECT_EQ(tracker.get_state(), stand_state_t::WAIT_FOR_CALIB);

  data.new_yolo_data = true;
  data.latest_yolo_error_x = 15.0f;
  tracker.update(5000);

  EXPECT_EQ(tracker.get_state(), stand_state_t::WAIT_FOR_CALIB);
  EXPECT_EQ(x.move_by_delta_cnt, 0);
}

TEST_F(TrackerTest, Boundary500msDoesNotTimeout)
{
  home_at(100);

  tracker.update(600); // 600 - 100 == 500 (limit to > 500)

  EXPECT_EQ(tracker.get_state(), stand_state_t::TRACKING);
}

TEST_F(TrackerTest, MovesAxesWithNegativeErrors)
{
  home_at(100);

  data.latest_yolo_error_x = -5.0f;
  data.latest_yolo_error_y = -2.0f;
  data.new_yolo_data = true;
  tracker.update(120);

  EXPECT_EQ(x.move_by_delta_cnt, 1);
  EXPECT_EQ(y.move_by_delta_cnt, 1);
  EXPECT_FLOAT_EQ(x.last_delta, -5.0f*YOLO_ERROR_GAIN_X);
  EXPECT_FLOAT_EQ(y.last_delta, -2.0f*YOLO_ERROR_GAIN_Y);
}

TEST_F(TrackerTest, IgnoresErrorsInsideAndAtDeadzoneBoundary)
{
  home_at(100);

  // Ponizej strefy martwej
  data.latest_yolo_error_x = DEADZONE_X - 0.1f;
  data.latest_yolo_error_y = DEADZONE_Y - 0.1f;
  data.new_yolo_data = true;
  tracker.update(110);

  EXPECT_EQ(x.move_by_delta_cnt, 0);
  EXPECT_EQ(y.move_by_delta_cnt, 0);

  // Dokladnie na granicy (warunek w kodzie to '>')
  data.latest_yolo_error_x = static_cast<float>(DEADZONE_X);
  data.latest_yolo_error_y = static_cast<float>(DEADZONE_Y);
  data.new_yolo_data = true;
  tracker.update(120);

  EXPECT_EQ(x.move_by_delta_cnt, 0);
  EXPECT_EQ(y.move_by_delta_cnt, 0);

  // Tuz powyzej strefy martwej
  data.latest_yolo_error_x = DEADZONE_X + 0.1f;
  data.latest_yolo_error_y = DEADZONE_Y + 0.1f;
  data.new_yolo_data = true;
  tracker.update(130);

  EXPECT_EQ(x.move_by_delta_cnt, 1);
  EXPECT_EQ(y.move_by_delta_cnt, 1);
  EXPECT_FLOAT_EQ(x.last_delta, static_cast<float>(YOLO_ERROR_GAIN_X * (DEADZONE_X + 0.1f)));
  EXPECT_FLOAT_EQ(y.last_delta, static_cast<float>(YOLO_ERROR_GAIN_Y * (DEADZONE_Y + 0.1f)));
}

TEST_F(TrackerTest, ConsumesNewYoloDataOnlyOnce)
{
  home_at(100);

  data.latest_yolo_error_x = 4.0f;
  data.new_yolo_data = true;
  tracker.update(110);
  tracker.update(120); // brak nowej paczki danych

  EXPECT_EQ(x.move_by_delta_cnt, 1);
  EXPECT_FALSE(data.new_yolo_data.load());
}

TEST_F(TrackerTest, MovingStaysMovingUntilAxisStops)
{
  home_at(100);

  x.stopped = false;
  data.latest_yolo_error_x = 8.0f;
  data.new_yolo_data = true;
  tracker.update(110);
  EXPECT_EQ(tracker.get_state(), stand_state_t::TRACKING);

  tracker.update(130);
  EXPECT_EQ(tracker.get_state(), stand_state_t::TRACKING);

  x.stopped = true;
  tracker.update(150);
  EXPECT_EQ(tracker.get_state(), stand_state_t::TRACKING);
}

TEST_F(TrackerTest, TargetLostSwitchesToLostVisionAndTracksGps)
{
  home_at(100);

  data.base_lat = 50.0f;
  data.base_lon = 20.0f;
  data.target_gps_lat = 51.0f; // dokladnie na polnoc -> azymut ~0 deg
  data.target_gps_lon = 20.0f;
  data.yolo_target_lost = true;

  tracker.update(120); // IDLE -> LOST_VISSION
  EXPECT_EQ(tracker.get_state(), stand_state_t::LOST_VISSION);

  tracker.update(140); // oblicza kat GPS

  EXPECT_EQ(x.move_by_angle_cnt, 1);
  EXPECT_NEAR(x.last_angle, 0.0f, 0.1f);

  // Cel na wschod -> azymut ~90 deg
  data.target_gps_lat = 50.0f;
  data.target_gps_lon = 21.0f;
  tracker.update(160);
  EXPECT_NEAR(x.last_angle, 90.0f, 0.1f);
}

TEST_F(TrackerTest, LostVisionIgnoresZeroGpsCoordinates)
{
  home_at(100);
  data.yolo_target_lost = true;
  tracker.update(120); // wejscie w LOST_VISSION

  data.target_gps_lat = 0.0f;
  data.target_gps_lon = 0.0f;
  tracker.update(140);

  EXPECT_EQ(x.move_by_angle_cnt, 0);
}

TEST_F(TrackerTest, LostVisionGpsTimeoutGoesError)
{
  home_at(100);
  data.yolo_target_lost = true;
  tracker.update(120); // wejscie w LOST_VISSION

  tracker.update(650); // gps_last_timestamp = 100 -> 650 - 100 > 500

  EXPECT_EQ(tracker.get_state(), stand_state_t::ERROR);
}

TEST_F(TrackerTest, LostVisionReturnsToIdleWhenTargetFoundAgain)
{
  home_at(100);
  data.yolo_target_lost = true;
  tracker.update(120);
  ASSERT_EQ(tracker.get_state(), stand_state_t::LOST_VISSION);

  data.yolo_last_timestamp = 140;
  data.yolo_target_lost = false;
  tracker.update(150);

  EXPECT_EQ(tracker.get_state(), stand_state_t::TRACKING);
}
TEST(TrackerTest, estimator_test)
{
    TargetEstimator stary;

    float angle, speed;

    stary.estimate_speed_and_angle(0, 100, &angle, &speed);

    EXPECT_FLOAT_EQ(angle, 100.0f);
    EXPECT_FLOAT_EQ(speed, 0.0f);

    stary.estimate_speed_and_angle(100, 1150, &angle, &speed);

    EXPECT_FLOAT_EQ(angle, 1150.0f);
    EXPECT_FLOAT_EQ(speed, 10500.0f);
}