#include "nav_math.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <map>
#include <functional>
#include <string>
using namespace nav;
using Imu=sensor_msgs::msg::Imu;
using Baro=sensor_msgs::msg::FluidPressure;
using Flow=geometry_msgs::msg::Vector3Stamped;
using Fix=geometry_msgs::msg::PointStamped;
using Odom=nav_msgs::msg::Odometry;
using NodeBase=rclcpp::Node;
template<typename M> double timeOf(const M &m){return rclcpp::Time(m.header.stamp).seconds();}

class Fusion:public NodeBase {
    rclcpp::Subscription<Imu>::SharedPtr imu;
    rclcpp::Subscription<Baro>::SharedPtr baro;
    rclcpp::Subscription<Flow>::SharedPtr flow;
    rclcpp::Subscription<Fix>::SharedPtr fixes;
    rclcpp::Publisher<Odom>::SharedPtr pub;
    std::multimap<double,std::function<void()>> pending;
    double newest=-1,processed=-1,last=-1,pressure=0,pressureTime=-1,p0=0;
    int samples=0;
    bool ready=false,stopped=false;
    Q q=Q::Identity(),oldQ=Q::Identity();
    double prev=-1,oldH=0,lastPublish=-1;
    V3 bias=V3::Zero();
    Axis axis[3];
    void stop(const char *why) {
        if (!stopped) RCLCPP_ERROR(get_logger(),"%s. Restart on the ground.",why);
        stopped=true;
        pending.clear();
    }
    // Process late-arriving camera observations in simulation timestamp order.
    void queue(double t,std::function<void()> fn) {
        if(stopped) return;
        if(t<processed) {
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Late measurement dropped");
            return;
        }
        pending.emplace(t,std::move(fn));
        while(!pending.empty() && pending.begin()->first<=newest-0.5) {
            auto item=pending.extract(pending.begin());
            processed=item.key();
            item.mapped()();
        }
        if(pending.size()>3000) stop("No advancing IMU clock");
    }
    void pressureUpdate(const Baro &m) {
        if(!(m.fluid_pressure>20000 && m.fluid_pressure<120000)) return;
        pressure=m.fluid_pressure;
        pressureTime=timeOf(m);
        if(ready) {
            double h=height(pressure,p0);
            if(axis[2].accepts(0,h,0.25)) axis[2].update(0,h,0.25);
        }
    }
    void predict(const Imu &m) {
        const double t=timeOf(m),dt=t-last;
        if(last>=0 && dt<=0) return;
        if(ready && dt>0.1) {stop("IMU gap over 100 ms");return;}
        const auto &r=m.orientation;
        q=Q(r.w,r.x,r.y,r.z);
        const auto &a=m.linear_acceleration;
        V3 f(a.x,a.y,a.z);
        if(m.orientation_covariance[0]<0 || !q.coeffs().allFinite() ||
           q.norm()<0.5 || !f.allFinite()) {stop("Invalid IMU data");return;}
        q.normalize();
        last=t;
        if(!ready) {
            const auto &w=m.angular_velocity;
            if(pressure<=0 || t-pressureTime>0.2 || V3(w.x,w.y,w.z).norm()>0.06 ||
               std::abs(f.norm()-9.8)>0.6) {
                samples=0; bias.setZero(); p0=0; return;
            }
            bias+=f-q.conjugate()*V3(0,0,9.8);
            p0+=pressure;
            if(++samples==500) {
                bias/=samples; p0/=samples; ready=true;
                RCLCPP_INFO(get_logger(),"Calibrated. Ready for simulated takeoff");
            }
            return;
        }
        V3 acc=q*(f-bias)-V3(0,0,9.8);
        for(int k=0;k<3;++k) axis[k].predict(acc(k),dt);
        if(t-lastPublish<0.019) return;
        lastPublish=t;
        Odom out;
        out.header=m.header; out.header.frame_id="map"; out.child_frame_id="base_link";
        auto &p=out.pose.pose.position;
        p.x=axis[0].x(0);p.y=axis[1].x(0);p.z=axis[2].x(0);
        out.pose.pose.orientation=m.orientation;
        V3 v=q.conjugate()*V3(axis[0].x(1),axis[1].x(1),axis[2].x(1));
        auto &b=out.twist.twist.linear;
        b.x = v.x();
	b.y = v.y();
	b.z = v.z();

	out.twist.twist.angular = m.angular_velocity;
        for(int k=0;k<6;++k) {
            out.pose.covariance[7*k]=k<3?axis[k].P(0,0):1e6;
            out.twist.covariance[7*k]=1e6;
        }
        pub->publish(out);
    }
    void horizontal(int k,V2 z,double variance) {
        if(!axis[0].accepts(k,z.x(),variance)||!axis[1].accepts(k,z.y(),variance)) return;
        for(int j=0;j<2;++j) axis[j].update(k,z(j),variance);
    }
    bool valid(double t) const {
        return ready && t-last<0.02 && t-pressureTime<0.2 && axis[2].x(0)>5;
    }
    void vision(const Flow &m) {
        double t=timeOf(m),dt=t-prev,h=axis[2].x(0);
        if(!valid(t)){prev=-1;return;}
        // First accepted flow after any gap only initializes the reference.
        if(prev>=0 && dt>0.025 && dt<0.075 && oldQ.angularDistance(q)<0.12) {
            try {
                V2 d=ground(oldQ,oldH)-ground(q,h,m.vector.x,m.vector.y);
                horizontal(1,d/dt,2.25);
            } catch(const std::domain_error &) {}
        }
        oldQ=q;oldH=h;prev=t;
    }
public:
    Fusion():NodeBase("sensor_fusion") {
        axis[0].x(0)=declare_parameter<double>("start_x",0.0);
        axis[1].x(0)=declare_parameter<double>("start_y",0.0);
        pub=create_publisher<Odom>("/nav/odometry",30);
        const auto qos=rclcpp::SensorDataQoS().keep_last(100);
        imu=create_subscription<Imu>("/nav/imu",qos,[this](Imu::ConstSharedPtr m){
            double t=timeOf(*m);
            if(t<newest-0.1) {stop("Time reversed");return;}
            newest=std::max(t,newest);
            queue(t,[this,m]{predict(*m);});
        });
        baro=create_subscription<Baro>("/nav/pressure",qos,[this](Baro::ConstSharedPtr m){
            queue(timeOf(*m),[this,m]{pressureUpdate(*m);});
        });
        flow=create_subscription<Flow>("/vo/flow_px",20,[this](Flow::ConstSharedPtr m){
            queue(timeOf(*m),[this,m]{vision(*m);});
        });
        fixes=create_subscription<Fix>("/terrain/centre",10,[this](Fix::ConstSharedPtr m){
            queue(timeOf(*m),[this,m]{
                if(!valid(timeOf(*m)) || m->header.frame_id!="map") return;
                try {
                    V2 z=V2(m->point.x,m->point.y)-ground(q,axis[2].x(0));
                    horizontal(0,z,9.);
                } catch(const std::domain_error &) {}
            });
        });
        RCLCPP_INFO(get_logger(),"Keep still until 500 IMU samples and pressure are available");
    }
};
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<Fusion>());
    rclcpp::shutdown();
}
