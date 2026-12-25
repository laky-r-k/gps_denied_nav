#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64.hpp>
#include <deque>
#include <cmath>
using Pose=geometry_msgs::msg::PoseStamped;
using Odom=nav_msgs::msg::Odometry;
using Scalar=std_msgs::msg::Float64;
double stamp(const Pose &p){return rclcpp::Time(p.header.stamp).seconds();}
class Evaluation:public rclcpp::Node {
    std::deque<Pose> truth;
    rclcpp::Subscription<Pose>::SharedPtr gt;
    rclcpp::Subscription<Odom>::SharedPtr est;
    rclcpp::Publisher<Scalar>::SharedPtr score;
    double sum=0;
    size_t n=0;
public:
    Evaluation():Node("evaluation") {
        score=create_publisher<Scalar>("/evaluation/horizontal_rmse_m",10);
        gt=create_subscription<Pose>("/survey/truth",100,[this](Pose::ConstSharedPtr p){
            truth.push_back(*p);
            while(!truth.empty() && stamp(truth.front())<stamp(*p)-5) truth.pop_front();
        });
        est=create_subscription<Odom>("/nav/odometry",50,[this](Odom::ConstSharedPtr m){
            double t=rclcpp::Time(m->header.stamp).seconds();
            while(truth.size()>1 && stamp(truth[1])<=t) truth.pop_front();
            if(truth.size()<2 || stamp(truth[0])>t) return;
            double dt=stamp(truth[1])-stamp(truth[0]);
            if(dt<=0 || dt>0.1) return;
            double f=(t-stamp(truth[0]))/dt;
            auto &a=truth[0].pose.position;auto &b=truth[1].pose.position;
            auto &p=m->pose.pose.position;
            double e=std::hypot(p.x-a.x-f*(b.x-a.x),p.y-a.y-f*(b.y-a.y));
            sum+=e*e;++n;
            Scalar out; out.data=std::sqrt(sum/n);score->publish(out);
            RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),2000,"XY error %.2f m, RMSE %.2f m (%zu)",e,out.data,n);
        });
    }
};
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Evaluation>());rclcpp::shutdown();
}
