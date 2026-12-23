#include <AP_gtest.h>

#include <SITL/SIM_Battery.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

using namespace SITL;

TEST(SimBattery, default_curve)
{
    Battery battery{};
    battery.setup(10, 0, 50.4f);
    const float half_voltage = 3.742f / 4.173f * 50.4f;
    EXPECT_NEAR(battery.get_resting_voltage(50), half_voltage, 0.001f);
    battery.init_voltage(half_voltage);
    EXPECT_NEAR(battery.get_remaining_Ah(), 5, 0.001f);
}

TEST(SimBattery, custom_curve)
{
    Battery battery{};
    battery.setup(10, 0, 50);
    const Battery::Point curve[] = {{50, 100}, {46, 60}, {36, 10}, {1, 0}};
    ASSERT_TRUE(battery.set_discharge_curve(curve, ARRAY_SIZE(curve)));
    EXPECT_NEAR(battery.get_resting_voltage(35), 41, 0.001f);
    battery.init_voltage(41);
    EXPECT_NEAR(battery.get_remaining_Ah(), 3.5f, 0.001f);
    battery.init_capacity(20);
    EXPECT_NEAR(battery.get_remaining_Ah(), 7, 0.001f);
    for (const auto &point : curve) {
        EXPECT_NEAR(battery.get_resting_voltage(point.soc_pct), point.voltage, 0.001f);
        battery.init_voltage(point.voltage);
        EXPECT_NEAR(battery.get_remaining_Ah(), point.soc_pct * 0.2f, 0.001f);
    }
}

TEST(SimBattery, invalid_curve)
{
    Battery battery{};
    Battery::Point curve[] = {{50, 100}, {46, 60}, {36, 0}};
    EXPECT_FALSE(battery.set_discharge_curve(curve, 1));
    EXPECT_FALSE(battery.set_discharge_curve(curve, 2));
    EXPECT_FALSE(battery.set_discharge_curve(curve, Battery::MAX_POINTS + 1));
    curve[1] = {50, 60};
    EXPECT_FALSE(battery.set_discharge_curve(curve, ARRAY_SIZE(curve)));
    curve[1] = {46, 0};
    EXPECT_FALSE(battery.set_discharge_curve(curve, ARRAY_SIZE(curve)));
    curve[1] = {NAN, 60};
    EXPECT_FALSE(battery.set_discharge_curve(curve, ARRAY_SIZE(curve)));
}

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
