// ROS 2 Humble / OpenCV 4. Downward camera, flat terrain, nearly level flight.
// No GPS, PX4 pose or simulator ground truth is used. No flight control outputs.
// /vo/flow_px: terrain displacement at the image centre per accepted image pair
// (x right, y down, pixels). /vo/tracks: debug image. /vo/tracking: pair accepted.
// /vo/odometry: optional planar estimate in metres, enabled with height_agl_m > 0.
// Each new segment has its own origin. Never join different frame IDs as one path.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

struct Pose2D { double x=0, y=0, yaw=0; };

// The camera's image top points forward, image right points to aircraft right.
// Invert the observed terrain transform before accumulating camera motion.
// Output axes at segment start: x forward, y left, z up. Positive yaw turns left.
static void integrate(Pose2D &p, double du, double dv, double angle,
                      double scale, double metres_per_pixel)
{
    const double c=std::cos(angle), s=std::sin(angle);
    const double forward=(-s*du+c*dv)*metres_per_pixel/scale;
    const double left=(c*du+s*dv)*metres_per_pixel/scale;
    p.x += std::cos(p.yaw)*forward - std::sin(p.yaw)*left;
    p.y += std::sin(p.yaw)*forward + std::cos(p.yaw)*left;
    p.yaw=std::atan2(std::sin(p.yaw+angle),std::cos(p.yaw+angle));
}

class VisualOdometry final : public rclcpp::Node {
    using Image=sensor_msgs::msg::Image;
    using Odom=nav_msgs::msg::Odometry;
    using Flow=geometry_msgs::msg::Vector3Stamped;
    using Status=std_msgs::msg::Bool;
    using Point=cv::Point2f;
    using Points=std::vector<Point>;
    rclcpp::Subscription<Image>::SharedPtr sub_;
    rclcpp::Publisher<Image>::SharedPtr debug_;
    rclcpp::Publisher<Flow>::SharedPtr flow_;
    rclcpp::Publisher<Odom>::SharedPtr odom_;
    rclcpp::Publisher<Status>::SharedPtr status_;
    cv::Mat previous_;
    int64_t last_ns_=0;
    double height_,hfov_;
    Pose2D pose_;
    unsigned segment_=0;
    bool active_=false;

public:
    VisualOdometry(): Node("visual_odometry") {
        height_=declare_parameter<double>("height_agl_m",0.0);
        hfov_=declare_parameter<double>("hfov_deg",90.0);
        if (!std::isfinite(height_) || height_<0 || !(hfov_>0 && hfov_<180))
            throw std::invalid_argument("Require finite height >= 0 and 0 < hfov_deg < 180");
        auto topic=declare_parameter<std::string>("image_topic","/cessna/camera/image_raw");
        debug_=create_publisher<Image>("/vo/tracks",1);
        flow_=create_publisher<Flow>("/vo/flow_px",10);
        odom_=create_publisher<Odom>("/vo/odometry",10);
        status_=create_publisher<Status>("/vo/tracking",10);
        sub_=create_subscription<Image>(topic,rclcpp::SensorDataQoS().keep_last(2),
            std::bind(&VisualOdometry::image,this,std::placeholders::_1));
        RCLCPP_INFO(get_logger(),"Listening on %s. Fixed camera AGL %.2f m (0 = pixels only)",
                    topic.c_str(),height_);
    }

private:
    void setTracking(bool good) {
        Status msg;
        msg.data=good;
        status_->publish(msg);
        if (!good && active_) {
            ++segment_;
            pose_=Pose2D{};
            RCLCPP_WARN(get_logger(),"Tracking interrupted. Next segment: %u",segment_);
        }
        active_=good;
    }

    void image(Image::ConstSharedPtr msg) {
        try {
            const auto view=cv_bridge::toCvShare(msg,sensor_msgs::image_encodings::MONO8);
            const cv::Mat &gray=view->image;
            if (gray.empty()) throw std::runtime_error("Empty image");
            const auto stamp=rclcpp::Time(msg->header.stamp).nanoseconds();
            const double dt=(stamp-last_ns_)*1e-9;
            cv::Mat overlay;
            if (debug_->get_subscription_count()>0)
                cv::cvtColor(gray,overlay,cv::COLOR_GRAY2BGR);
            std::string label="Initializing";
            bool good=false;
            if (!previous_.empty()) {
                if (previous_.size()!=gray.size() || dt<=0 || dt>0.25)
                    label="Reset: timestamp gap or size change";
                else
                    good=track(gray,*msg,overlay,label);
            }
            setTracking(good);
            previous_=gray.clone();  // Retain pixels after the ROS callback returns.
            last_ns_=stamp;
            if (!overlay.empty()) {
                cv::putText(overlay,label,{8,24},cv::FONT_HERSHEY_SIMPLEX,0.52,
                            good?cv::Scalar(0,255,0):cv::Scalar(0,140,255),2);
                auto out=cv_bridge::CvImage(msg->header,"bgr8",overlay).toImageMsg();
                debug_->publish(*out);
            }
            RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,"%s",label.c_str());
        } catch (const std::exception &e) {
            previous_.release();
            setTracking(false);
            RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());
        }
    }

    bool track(const cv::Mat &gray,const Image &msg,cv::Mat &overlay,std::string &label) {
        Points a,b,back,src,dst;
        cv::goodFeaturesToTrack(previous_,a,400,0.01,10);
        label="Low texture: "+std::to_string(a.size())+" corners";
        if (a.size()<20) return false;

        std::vector<unsigned char> ok,reverse_ok;
        std::vector<float> error;
        cv::calcOpticalFlowPyrLK(previous_,gray,a,b,ok,error,cv::Size(21,21),3);
        cv::calcOpticalFlowPyrLK(gray,previous_,b,back,reverse_ok,error,cv::Size(21,21),3);
        for (size_t k=0;k<a.size();++k) {
            if (!ok[k] || !reverse_ok[k] || cv::norm(a[k]-back[k])>1.0) continue;
            if (b[k].x<0 || b[k].x>=gray.cols || b[k].y<0 || b[k].y>=gray.rows) continue;
            src.push_back(a[k]);
            dst.push_back(b[k]);
        }
        label="Too few tracks: "+std::to_string(src.size());
        if (src.size()<20) return false;

        // Similarity model: translation, in-plane rotation and uniform scale.
        cv::Mat mask;
        const auto M=cv::estimateAffinePartial2D(src,dst,mask,cv::RANSAC,2.0);
        label="No reliable motion model";
        if (M.empty() || !cv::checkRange(M)) return false;
        const int n=cv::countNonZero(mask);
        Points inliers;
        for (size_t k=0;k<src.size();++k) {
            if (!mask.at<unsigned char>(static_cast<int>(k))) continue;
            inliers.push_back(src[k]);
            if (!overlay.empty()) {
                cv::line(overlay,src[k],dst[k],cv::Scalar(0,220,255),1);
                cv::circle(overlay,dst[k],2,cv::Scalar(0,255,0),-1);
            }
        }
        label="Weak fit: "+std::to_string(n)+"/"+std::to_string(src.size());
        if (n<15 || n<0.55*src.size()) return false;
        const auto box=cv::boundingRect(inliers);
        if (box.width<0.2*gray.cols || box.height<0.2*gray.rows) return false;
        const double a00=M.at<double>(0,0), a10=M.at<double>(1,0);
        const double scale=std::hypot(a00,a10);
        const double angle=std::atan2(a10,a00);
        label="Scale change too large";
        if (scale<0.95 || scale>1.05) return false;
        const double cx=(gray.cols-1)*0.5, cy=(gray.rows-1)*0.5;
        const double du=(a00-1)*cx-a10*cy+M.at<double>(0,2);
        const double dv=a10*cx+(a00-1)*cy+M.at<double>(1,2);

        Flow flow;
        flow.header=msg.header;
        flow.vector.x=du;
        flow.vector.y=dv;
        flow_->publish(flow);
        label=cv::format("%d inliers | flow %.2f %.2f px",n,du,dv);
        if (height_>0) {
            const double fx=gray.cols/(2.0*std::tan(hfov_*CV_PI/360.0));
            integrate(pose_,du,dv,angle,scale,height_/fx);
            Odom out;
            out.header.stamp=msg.header.stamp;
            out.header.frame_id="vo_odom_"+std::to_string(segment_);
            out.child_frame_id="vo_camera_flu";
            out.pose.pose.position.x=pose_.x;
            out.pose.pose.position.y=pose_.y;
            out.pose.pose.orientation.z=std::sin(pose_.yaw/2);
            out.pose.pose.orientation.w=std::cos(pose_.yaw/2);
            // Pose-only diagnostic. No calibrated uncertainty or twist estimate.
            for (int k=0;k<6;++k) {
                out.pose.covariance[k*7]=1e9;
                out.twist.covariance[k*7]=1e9;
            }
            odom_->publish(out);
            label+=cv::format(" | x %.1f y %.1f m",pose_.x,pose_.y);
        }
        return true;
    }
};

int main(int argc,char **argv) {
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<VisualOdometry>());
    rclcpp::shutdown();
    return 0;
}
