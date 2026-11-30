// Exploratory surrogate search. Current defaults are selected using headless
// Gazebo/SITL data, not this simplified plant.
// This is not an identified ArduPilot model or a Gazebo/SITL flight test.
#include <algorithm>
#include <cmath>
#include <deque>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include "tethered_drone/yaw_controller.hpp"

struct Metrics
{
    double score{0}, iae{0}, rms{0}, bias{0}, overshoot{0}, worst_overshoot{0};
};

Metrics evaluate(const YawController::Parameters &p)
{
    Metrics total;
    int cases = 0;
    for (double tau : {.1, .25, .4})
    for (double delay : {0., .1, .2})
    for (double gain : {.85, 1., 1.15})
    for (int scenario = 0; scenario < 3; ++scenario)
    {
        YawController controller;
        std::mt19937 generator(42);
        std::normal_distribution<double> noise(0, .00349); // 0.2 deg yaw noise.
        constexpr double dt = .01;
        const int delay_steps = static_cast<int>(std::lround(delay / dt));
        std::deque<double> commands(delay_steps, 0.0);
        double yaw = scenario == 1 ? 3.0 : 0.0, rate = 0, command = 0;
        double previous_command = 0, iae = 0, squared_error = 0, variation = 0;
        double bias = 0, overshoot = 0;
        int rms_samples = 0, bias_samples = 0;
        for (int k = 0; k < 2000; ++k)
        {
            const double time = k * dt;
            double reference = time < 1 ? 0 : (time < 11 ? 1.0 : -.5);
            double reference_rate = 0;
            if (scenario == 1)
            {
                reference = 3.0;
                if (time >= 1 && time < 8) { reference += .25 * (time - 1); reference_rate = .25; }
                if (time >= 8 && time < 15) { reference += 1.75 - .25 * (time - 8); reference_rate = -.25; }
            }
            if (scenario == 2) reference = time < 1 ? 0 : .4;
            if (k % 10 == 0)
            {
                const auto output = controller.update(p, YawController::wrap(reference),
                    YawController::wrap(yaw + noise(generator)), k == 0 ? 0.0 : .1, reference_rate);
                command = output->rate;
                variation += std::abs(command - previous_command);
                previous_command = command;
            }
            commands.push_back(command);
            const double applied = commands.front(); commands.pop_front();
            const double disturbance = scenario == 2 && time >= 6 ? .06 : 0;
            rate += dt / tau * (gain * applied + disturbance - rate);
            yaw += dt * rate;
            const double error = YawController::wrap(reference - yaw);
            if (time >= 1) iae += std::abs(error) * dt;
            if (time >= 5) { squared_error += error * error; ++rms_samples; }
            if (scenario == 2 && time >= 16) { bias += std::abs(error); ++bias_samples; }
            if (scenario == 0 && time >= 1 && time < 11) overshoot = std::max(overshoot, yaw - reference);
        }
        const double rms = std::sqrt(squared_error / rms_samples);
        total.score += iae + .02 * variation + 4 * overshoot;
        total.iae += iae;
        total.rms += rms;
        total.bias += bias_samples ? bias / bias_samples : 0;
        total.overshoot += overshoot;
        total.worst_overshoot = std::max(total.worst_overshoot, overshoot);
        ++cases;
    }
    total.score /= cases; total.iae /= cases; total.rms /= cases;
    total.bias /= cases / 3; total.overshoot /= cases / 3;
    return total;
}

void report(const char *label, const YawController::Parameters &p, const Metrics &m)
{
    std::cout << std::fixed << std::setprecision(6) << label
        << " kp=" << p.kp << " ki=" << p.ki << " kd=" << p.kd << " tau=" << p.derivative_tau
        << " score=" << m.score << " mean_IAE_rad_s=" << m.iae
        << " mean_RMS_rad=" << m.rms << " late_bias_rad=" << m.bias
        << " mean_step_overshoot_rad=" << m.overshoot
        << " worst_step_overshoot_rad=" << m.worst_overshoot << '\n';
}

int main()
{
    YawController::Parameters baseline{.5, 0, 0, .8, .2, .2};
    report("previous_P", baseline, evaluate(baseline));
    auto best = baseline;
    Metrics best_metrics;
    best_metrics.score = std::numeric_limits<double>::infinity();
    for (double kp : {.8, 1.2, 1.6, 2., 2.4, 2.8})
    for (double ki : {.04, .08, .12, .2})
    for (double kd : {.03, .08, .15, .25})
    for (double filter : {.1, .2, .3})
    {
        YawController::Parameters candidate{kp, ki, kd, .8, .2, filter};
        const auto metrics = evaluate(candidate);
        // Reject any candidate exceeding 5 deg overshoot in any modeled step.
        if (metrics.worst_overshoot <= .0872664626 && metrics.score < best_metrics.score) { best = candidate; best_metrics = metrics; }
    }
    report("best_PID", best, best_metrics);
    const YawController::Parameters defaults;
    report("configured_PID", defaults, evaluate(defaults));
}
