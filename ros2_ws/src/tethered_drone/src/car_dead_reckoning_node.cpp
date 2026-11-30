#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include "tethered_drone/car_dead_reckoning.hpp"

class CarDeadReckoningNode : public rclcpp::Node
{
    public:
        CarDeadReckoningNode() : Node("car_dead_reckoning")
        {
            rcl_interfaces::msg::ParameterDescriptor startup;
            startup.read_only = true;
            const auto input = declare_parameter<std::string>("input_topic", "/car/state_raw", startup);
            const auto output = declare_parameter<std::string>("output_topic", "/car/state", startup);
            publisher_ = create_publisher<nav_msgs::msg::Odometry>(output, 10);
            subscription_ = create_subscription<nav_msgs::msg::Odometry>(input, 10,
                [this](nav_msgs::msg::Odometry::ConstSharedPtr sample)
                {
                    const auto state = odometry_.update(*sample);
                    if (state)
                        publisher_->publish(*state);
                });
            RCLCPP_INFO(get_logger(), "Integrating noisy car velocity: %s -> %s", input.c_str(), output.c_str());
        }

    private:
        CarDeadReckoning odometry_;
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CarDeadReckoningNode>());
    rclcpp::shutdown();
    return 0;
}
