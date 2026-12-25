// Direct Gazebo Transport subscription preserves entity names and simulation stamps.
#include <functional>
// Only the survey recorder and evaluation node consume this stream.
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <gz/transport/Node.hh>
#include <gz/msgs/pose_v.pb.h>
#include <string>
#include <memory>
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);
    auto node=std::make_shared<rclcpp::Node>("truth_reader");
    auto model=node->declare_parameter<std::string>("model","rc_cessna_camera_0");
    auto pub=node->create_publisher<geometry_msgs::msg::PoseStamped>("/survey/truth",30);
    {
        gz::transport::Node gznode;
        std::function<void(const gz::msgs::Pose_V &)> cb =
          [node,pub,model](const gz::msgs::Pose_V &v) {
            for (const auto &p:v.pose()) {
                if (p.name()!=model) continue;
                const auto &t=v.header().has_stamp()?v.header().stamp():p.header().stamp();
                geometry_msgs::msg::PoseStamped m;
                m.header.frame_id="world";
                m.header.stamp.sec=t.sec();
                m.header.stamp.nanosec=t.nsec();
                m.pose.position.x=p.position().x();
                m.pose.position.y=p.position().y();
                m.pose.position.z=p.position().z();
                m.pose.orientation.x=p.orientation().x();
                m.pose.orientation.y=p.orientation().y();
                m.pose.orientation.z=p.orientation().z();
                m.pose.orientation.w=p.orientation().w();
                if (rclcpp::ok()) pub->publish(m);
                return;
            }
            RCLCPP_WARN_THROTTLE(node->get_logger(),*node->get_clock(),5000,
                                 "No model named %s in dynamic poses",model.c_str());
        };
        if (!gznode.Subscribe<gz::msgs::Pose_V>("/world/baylands/dynamic_pose/info",cb))
            return 1;
        rclcpp::spin(node);
    }
    rclcpp::shutdown();
    return 0;
}
