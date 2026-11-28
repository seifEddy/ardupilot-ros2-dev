#include <gtest/gtest.h>
#include "tethered_drone/winch_controller.hpp"
#include "tethered_drone/pid.hpp"

TEST(WinchController, FeedforwardAndTensionSigns)
{
    WinchController c; WinchController::Parameters p;
    EXPECT_DOUBLE_EQ(c.update(p, p.tension_reference, 1, 1, false, 0).command, 1);
    c.reset(); EXPECT_GT(c.update(p, 1, 0, 0, false, 0).command, 0);
    c.reset(); EXPECT_LT(c.update(p, 0, 0, 0, false, 0).command, 0);
}
TEST(WinchController, RateAndMotorAntiwindup)
{
    WinchController c; WinchController::Parameters p;
    for (int i = 0; i < 1000; ++i)
        EXPECT_DOUBLE_EQ(c.update(p, 10, 0, 0, false, .02).command, 2);
    EXPECT_DOUBLE_EQ(c.output().integral, 0);
    c.reset(); c.update(p, 1, 0, 0, false, .02);
    const double integral = c.output().integral;
    for (int i = 0; i < 1000; ++i) c.update(p, 1, 0, 0, true, .02);
    EXPECT_DOUBLE_EQ(c.output().integral, integral);
    c.reset(); EXPECT_DOUBLE_EQ(c.output().command, 0);
    p.kp = 0; p.ki = 1; p.integral_limit = 10;
    const auto output = c.update(p, 1.4, 1.99, 1.99, false, .02);
    EXPECT_DOUBLE_EQ(output.integral, 0);
    EXPECT_TRUE(output.limited); // Also report integration blocked just below the rate limit.
}
TEST(WinchController, FilteringAndInvalidInput)
{
    WinchController c; WinchController::Parameters p;
    c.update(p, 0, 0, 0, false, 0);
    EXPECT_NEAR(c.update(p, 1, 0, 0, false, .02).tension, 1.0 / 3.0, 1e-12);
    EXPECT_DOUBLE_EQ(c.update(p, NAN, 0, 0, false, .02).command, 0);
    p.tension_reference = 0; EXPECT_FALSE(WinchController::valid(p));
}
TEST(AircraftPID, FeedforwardUsesAircraftLimitsAndAntiwindup)
{
    PID c; PID::Parameters p{1, 1, 0, -5, 5, 1, .2};
    ASSERT_TRUE(c.set_parameters(p));
    EXPECT_DOUBLE_EQ(c.update(0, 0, 0, 3), 3); // Exceeds winch speed without a guard.
    for (int i = 0; i < 1000; ++i) EXPECT_DOUBLE_EQ(c.update(1, 0, .02, 5), 5);
    EXPECT_DOUBLE_EQ(c.update(0, 0, .02, 0), 0);
}
