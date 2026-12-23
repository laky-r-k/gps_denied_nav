#include <memory>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

class cam_reader : public rclcpp::Node
{
public:
    cam_reader() : Node("cam_reader")
    {
        subscription_ =
            this->create_subscription<sensor_msgs::msg::Image>(
                "/cessna/camera/image_raw",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &cam_reader::topic_callback,
                    this,
                    std::placeholders::_1
                )
            );
    }

private:
    void topic_callback(
        const sensor_msgs::msg::Image::ConstSharedPtr msg)
    {
        RCLCPP_INFO(
            this->get_logger(),
            "Image received: %u x %u",
            msg->width,
            msg->height
        );
    }

    rclcpp::Subscription<
        sensor_msgs::msg::Image
    >::SharedPtr subscription_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(std::make_shared<cam_reader>());

    rclcpp::shutdown();

    return 0;
}
