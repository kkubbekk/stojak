
#include "ble.hpp"
#include "driver/gpio.h"
#include "stepper_motor.hpp"
#include "tracker_controller.hpp"
#include "shared_data.hpp"
#include "servo.hpp"
#include <math.h>

const char *main_tag = "MAIN";

extern "C" void app_main(void)
{
    static SharedNavigationData shared_data;
    static BLE ble_module(shared_data, "hihi");
   

    static STEPPER_MOTOR motor_x;

    motor_x.motor_init(16, 100, 100);

    static Servo servo_y;

    static TRACKER tracker(shared_data, motor_x, servo_y);

    //   xTaskCreatePinnedToCore(tracker_trhea, "TASK MOTUR", MOTOR_TASK_STACK_SIZE, this, 5, &MOTOR_TASK_HANDLE, 0);

    ble_module.ble_init();
    

    for (;;)
    {
        std::uint32_t now_time_ms = static_cast<std::uint32_t>(esp_timer_get_time()/1000ULL);

        tracker.update(now_time_ms);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
