#include <AP_gtest.h>

#include <SITL/SIM_Battery.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

using namespace SITL;

TEST(SimBattery, small_discharge_steps)
{
    Battery battery{};
    battery.setup(39, 0, 50.4f);
    battery.init_voltage(50.4f);
    // 10 A at 2 kHz uses less than half a float ULP at 39 Ah.
    hal.scheduler->stop_clock(1000000);
    battery.set_current(0);
    for (uint32_t i = 1; i <= 2000; i++) {
        hal.scheduler->stop_clock(1000000 + i * 500);
        battery.set_current(10);
    }
    EXPECT_NEAR(battery.get_remaining_Ah(), 39.0f - 10.0f / 3600, 0.00001f);
}

AP_GTEST_MAIN()
