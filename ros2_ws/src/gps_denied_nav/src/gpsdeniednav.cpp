
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <functional>
#include <cmath>
#include <memory>

class ImuDeadReckoning : public rclcpp::Node
{
public:
    ImuDeadReckoning()
        : Node("imu_dead_reckoning"),
          position_(Eigen::Vector3d::Zero()),
          velocity_(Eigen::Vector3d::Zero())
    {
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/world/default/model/rc_cessna_0/link/base_link/"
            "sensor/imu_sensor/imu",
            rclcpp::SensorDataQoS(),
            std::bind(
                &ImuDeadReckoning::imuCallback,
                this,
                std::placeholders::_1
            )
        );

        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "/ins/odometry", 10
        );

        RCLCPP_INFO(
            get_logger(),
            "IMU dead reckoning started. Keep aircraft stationary "
            "during calibration."
        );
    }

private:
    static constexpr double GRAVITY = 9.80665;
    static constexpr int CALIBRATION_COUNT = 500;

    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        rclcpp::Time current_time(msg->header.stamp);

        // Validate IMU orientation.
        if (msg->orientation_covariance[0] < 0.0) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "IMU orientation unavailable"
            );
            return;
        }

        Eigen::Quaterniond q(
            msg->orientation.w,
            msg->orientation.x,
            msg->orientation.y,
            msg->orientation.z
        );

        if (!q.coeffs().allFinite() || q.norm() < 1e-6) {
            return;
        }

        q.normalize();

        // IMU acceleration in the sensor/body frame.
        Eigen::Vector3d f_body(
            msg->linear_acceleration.x,
            msg->linear_acceleration.y,
            msg->linear_acceleration.z
        );

        if (!f_body.allFinite()) {
            return;
        }

        // Transform specific force into world frame.
        Eigen::Vector3d f_world = q * f_body;

        // Compensate gravity (assumes Z-up world coordinates).
        Eigen::Vector3d gravity(0.0, 0.0, -GRAVITY);
        Eigen::Vector3d acceleration = f_world + gravity;

        // --------------------------------------------------
        // CALIBRATION
        // --------------------------------------------------
        // Assume the aircraft is stationary at startup.
        // Average residual acceleration to estimate offset.

        if (!calibrated_) {
            bias_sum_ += acceleration;
            calibration_samples_++;

            if (calibration_samples_ >= CALIBRATION_COUNT) {
                accel_bias_ = bias_sum_ /
                              static_cast<double>(calibration_samples_);

                calibrated_ = true;

                position_.setZero();
                velocity_.setZero();

                last_time_ = current_time;
                initialized_ = true;

                RCLCPP_INFO(
                    get_logger(),
                    "Calibration complete. "
                    "Bias: x=%.6f y=%.6f z=%.6f m/s^2",
                    accel_bias_.x(),
                    accel_bias_.y(),
                    accel_bias_.z()
                );
            } else if (calibration_samples_ % 100 == 0) {
                RCLCPP_INFO(
                    get_logger(),
                    "Calibrating IMU: %d/%d samples",
                    calibration_samples_,
                    CALIBRATION_COUNT
                );
            }

            return;
        }

        // --------------------------------------------------
        // TIME INTEGRATION
        // --------------------------------------------------
        if (!initialized_) {
            last_time_ = current_time;
            initialized_ = true;
            return;
        }

        double dt = (current_time - last_time_).seconds();
        last_time_ = current_time;

        if (dt <= 0.0 || dt > 0.1) {
            return;
        }

        // Remove calibrated acceleration offset.
        acceleration -= accel_bias_;

        // --------------------------------------------------
        // POSITION AND VELOCITY ESTIMATION
        // --------------------------------------------------
        position_ += velocity_ * dt
                   + 0.5 * acceleration * dt * dt;

        velocity_ += acceleration * dt;

        // --------------------------------------------------
        // PUBLISH ODOMETRY
        // --------------------------------------------------
        nav_msgs::msg::Odometry odom;

        odom.header.stamp = msg->header.stamp;
        odom.header.frame_id = "world";
        odom.child_frame_id = "base_link";

        odom.pose.pose.position.x = position_.x();
        odom.pose.pose.position.y = position_.y();
        odom.pose.pose.position.z = position_.z();

        odom.pose.pose.orientation = msg->orientation;

        // Odometry twist uses the child frame.
        // Convert world velocity to body coordinates.
        Eigen::Vector3d v_body = q.conjugate() * velocity_;

        odom.twist.twist.linear.x = v_body.x();
        odom.twist.twist.linear.y = v_body.y();
        odom.twist.twist.linear.z = v_body.z();

        // Angular velocity is already in the IMU frame.
        // Assumes IMU frame aligns with base_link.
        odom.twist.twist.angular = msg->angular_velocity;

        odom_pub_->publish(odom);

        // --------------------------------------------------
        // DEBUG LOGGING
        // --------------------------------------------------
        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Corrected acceleration: "
            "x=%.5f y=%.5f z=%.5f m/s^2",
            acceleration.x(),
            acceleration.y(),
            acceleration.z()
        );

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Estimated position: x=%.3f y=%.3f z=%.3f m",
            position_.x(),
            position_.y(),
            position_.z()
        );
    }

    // ROS 2 interfaces.
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

    // Navigation state.
    Eigen::Vector3d position_;
    Eigen::Vector3d velocity_;

    // Calibration state.
    Eigen::Vector3d bias_sum_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d accel_bias_ = Eigen::Vector3d::Zero();

    int calibration_samples_ = 0;
    bool calibrated_ = false;

    // Integration state.
    rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
    bool initialized_ = false;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<ImuDeadReckoning>()
    );

    rclcpp::shutdown();
    return 0;
}

