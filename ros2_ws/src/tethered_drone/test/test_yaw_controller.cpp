#include <gtest/gtest.h>
#include <limits>
#include "tethered_drone/yaw_controller.hpp"

namespace
{
constexpr double pi = 3.14159265358979323846;
const YawController::Parameters defaults;
}

TEST(YawController, AlignmentSignAndShortestTurn)
{
    YawController controller;
    auto output = controller.update(defaults, .2, 0, 0);
    ASSERT_TRUE(output);
    EXPECT_NEAR(output->rate, defaults.kp * .2, 1e-12);
    controller.reset();
    output = controller.update(defaults, -179 * pi / 180, 179 * pi / 180, 0);
    ASSERT_TRUE(output);
    EXPECT_NEAR(output->error, 2 * pi / 180, 1e-12);
    EXPECT_GT(output->rate, 0);
    controller.reset();
    output = controller.update(defaults, 179 * pi / 180, -179 * pi / 180, 0);
    EXPECT_LT(output->rate, 0);
    controller.reset();
    EXPECT_NEAR(controller.update(defaults, 4 * pi + .1, .1, 0)->rate, 0, 1e-12);
}

TEST(YawController, DerivativeWrapsMeasuredAnglesAndFiltersRate)
{
    YawController controller;
    YawController::Parameters p{0, 0, 1, 10, .2, 0};
    controller.update(p, 0, 179 * pi / 180, 0);
    auto output = controller.update(p, 0, -179 * pi / 180, .1);
    ASSERT_TRUE(output);
    EXPECT_NEAR(output->derivative, -2 * pi / 180 / .1, 1e-12);
    controller.reset(); p.derivative_tau = .2;
    controller.update(p, 0, 0, 0);
    output = controller.update(p, 0, .1, .1);
    EXPECT_NEAR(output->derivative, -1.0 / 3.0, 1e-12);
}

TEST(YawController, ReferenceStepDoesNotKickDerivative)
{
    YawController controller;
    controller.update(defaults, 0, 0, 0);
    const auto output = controller.update(defaults, .2, 0, .1);
    ASSERT_TRUE(output);
    EXPECT_DOUBLE_EQ(output->derivative, 0);
    EXPECT_NEAR(output->integral, defaults.ki * .2 * .1, 1e-12);
}

TEST(YawController, IntegralLimitLiveChangesAndDisable)
{
    YawController controller;
    YawController::Parameters p{.5, .5, 0, 1, .2, .2};
    for (int i = 0; i < 100; ++i) controller.update(p, .1, 0, .1);
    auto output = controller.update(p, .1, 0, .1);
    EXPECT_DOUBLE_EQ(output->integral, .2);
    p.integral_limit = .05;
    EXPECT_DOUBLE_EQ(controller.update(p, .1, 0, 0)->integral, .05);
    p.ki = 0;
    EXPECT_DOUBLE_EQ(controller.update(p, .1, 0, .1)->integral, 0);
    p.kp = 2;
    EXPECT_NEAR(controller.update(p, .1, 0, .1)->proportional, .2, 1e-12);
}

TEST(YawController, FeedforwardParticipatesInAntiwindup)
{
    YawController controller;
    YawController::Parameters p{1, 1, 0, .8, .2, .2};
    for (int i = 0; i < 100; ++i)
    {
        const auto output = controller.update(p, .1, 0, .1, .8);
        EXPECT_DOUBLE_EQ(output->rate, .8);
        EXPECT_DOUBLE_EQ(output->integral, 0);
        EXPECT_TRUE(output->limited);
    }
    controller.reset();
    for (int i = 0; i < 100; ++i)
        EXPECT_DOUBLE_EQ(controller.update(p, -.1, 0, .1, -.8)->integral, 0);
    controller.reset();
    for (int i = 0; i < 10; ++i) controller.update(p, .1, 0, .1);
    const auto output = controller.update(p, -.1, 0, .1, 1);
    EXPECT_LT(output->integral, .1); // Unwind even while positive feed-forward saturates.
}

TEST(YawController, PauseResetAndInvalidInputs)
{
    YawController controller;
    auto before = controller.update(defaults, .2, 0, .1);
    auto paused = controller.update(defaults, .2, 0, 0);
    EXPECT_DOUBLE_EQ(paused->integral, before->integral);
    EXPECT_DOUBLE_EQ(paused->derivative, before->derivative);
    EXPECT_FALSE(controller.update(defaults, .2, 0, -.1));
    EXPECT_DOUBLE_EQ(controller.update(defaults, .2, 0, 0)->integral, 0);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(controller.update(defaults, nan, 0, .1));
    EXPECT_FALSE(controller.update(defaults, 0, nan, .1));
    EXPECT_FALSE(controller.update(defaults, 0, 0, .1, nan));
    EXPECT_FALSE(controller.update(defaults, 0, 0, nan));
    auto p = defaults; p.kd = -1; EXPECT_FALSE(YawController::valid(p));
    p = defaults; p.integral_limit = -1; EXPECT_FALSE(YawController::valid(p));
    p = defaults; p.derivative_tau = nan; EXPECT_FALSE(YawController::valid(p));
    controller.reset();
    const auto output = controller.update(defaults, .4, .4, 0, .2);
    EXPECT_DOUBLE_EQ(output->rate, .2);
    EXPECT_DOUBLE_EQ(output->integral, 0);
    EXPECT_DOUBLE_EQ(output->derivative, 0);
}

TEST(YawController, RateLimitAndResetHaveNoStoredWindup)
{
    YawController controller;
    for (int i = 0; i < 1000; ++i)
    {
        const auto output = controller.update(defaults, 2, 0, .1);
        EXPECT_DOUBLE_EQ(output->rate, defaults.max_rate);
        EXPECT_DOUBLE_EQ(output->integral, 0);
    }
    controller.reset();
    const auto aligned = controller.update(defaults, .5, .5, 0);
    EXPECT_DOUBLE_EQ(aligned->rate, 0);
}

TEST(YawController, InnerRateSurrogateRejectsConstantDisturbance)
{
    YawController controller;
    double yaw = -.5, rate = 0, command = 0;
    // Long-horizon bias-rejection check for the conservative I gain.
    // 10 Hz outer PID, 100 Hz first-order rate plant; not a flight test.
    for (int k = 0; k < 20000; ++k)
    {
        if (k % 10 == 0)
        {
            const auto output = controller.update(defaults, .5, yaw, k == 0 ? 0 : .1);
            ASSERT_TRUE(output);
            command = output->rate;
        }
        rate += .01 / .25 * (command + .06 - rate);
        yaw += .01 * rate;
    }
    EXPECT_NEAR(yaw, .5, .005);
}

TEST(YawController, MatchingTurnRatesDoNotCreateDerivativeDrag)
{
    YawController controller;
    const YawController::Parameters p{0, 0, 1, 10, .2, 0};
    controller.update(p, 0, 0, 0, .2);
    const auto output = controller.update(p, .02, .02, .1, .2);
    ASSERT_TRUE(output);
    EXPECT_NEAR(output->derivative, 0, 1e-12);
    EXPECT_NEAR(output->rate, .2, 1e-12);
}

TEST(YawController, AccelerationFeedforwardIsFilteredAndReset)
{
    YawController controller;
    const YawController::Parameters p{0, 0, 0, 10, .2, .2, .8};
    controller.update(p, 0, 0, 0, 0);
    const auto accelerating = controller.update(p, 0, 0, .1, .1);
    ASSERT_TRUE(accelerating);
    EXPECT_NEAR(accelerating->reference_acceleration, 1.0 / 3.0, 1e-12);
    EXPECT_NEAR(accelerating->feedforward, .1 + .8 / 3.0, 1e-12);
    controller.reset();
    EXPECT_NEAR(controller.update(p, 0, 0, 0, .1)->feedforward, .1, 1e-12);
    auto invalid = p; invalid.acceleration_feedforward = -1;
    EXPECT_FALSE(YawController::valid(invalid));
}
