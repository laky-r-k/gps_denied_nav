#include "map_math.hpp"
#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <opencv2/imgcodecs.hpp>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <deque>
using namespace nav;
namespace fs=std::filesystem;
using Image=sensor_msgs::msg::Image;
using Truth=geometry_msgs::msg::PoseStamped;
using Fix=geometry_msgs::msg::PointStamped;
class Terrain: public rclcpp::Node {
    bool survey;
    fs::path dir;
    std::vector<Tile> tiles;
    std::deque<Truth> poses;
    std::ofstream index;
    double last=-1,z0=0;
    bool origin=false;
    rclcpp::Subscription<Truth>::SharedPtr truth;
    rclcpp::Subscription<Image>::SharedPtr camera;
    rclcpp::Publisher<Fix>::SharedPtr publisher;
    void save(const cv::Mat &gray,double t) {
        if(poses.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Waiting for /survey/truth");return;
        }
        const Truth *near=nullptr;
        double best=0.04;
        for(auto &p:poses) {
            double dt=std::abs(rclcpp::Time(p.header.stamp).seconds()-t);
            if(dt<best){near=&p;best=dt;}
        }
        if(!near) {RCLCPP_WARN(get_logger(),"No truth within 40 ms");return;}
        auto &p=near->pose.position;
        auto &r=near->pose.orientation;
        Tile ref;
        ref.pos=V3(p.x,p.y,p.z-z0);
        ref.rot=Q(r.w,r.x,r.y,r.z);
        if(ref.pos.z()<15 || ref.rot.toRotationMatrix()(2,2)<0.96) return;
        for(auto &a:tiles) if((a.pos-ref.pos).norm()<ref.pos.z()*0.35) return;
        if(!ref.extract(gray)) return;
        std::string file="view_"+std::to_string(tiles.size())+".png";
        if(!cv::imwrite((dir/file).string(),gray)) throw std::runtime_error("Cannot save image");
        index<<std::setprecision(16)<<file<<" "<<ref.pos.transpose()<<" "
             <<r.w<<" "<<r.x<<" "<<r.y<<" "<<r.z<<std::endl;
        if(!index) throw std::runtime_error("Cannot write map index");
        tiles.push_back(ref);
        RCLCPP_INFO(get_logger(),"Survey saved %s",file.c_str());
    }
    void locate(const cv::Mat &gray,const Image &m) {
        Tile query;
        if(!query.extract(gray)) return;
        int best=0;
        V2 hit=V2::Zero();
        std::vector<std::pair<int,V2>> candidates;
        for(auto &tile:tiles) {
            V2 z;
            int score=match(query,tile,z);
            if(score>0) candidates.emplace_back(score,z);
            if(score>best) {best=score;hit=z;}
        }
        if(!best) {RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),3000,"No reliable map match");return;}
        for(auto &other:candidates)
            if(other.first>=0.8*best && (other.second-hit).norm()>8.) return;
        Fix out;out.header=m.header;out.header.frame_id="map";
        out.point.x=hit.x();out.point.y=hit.y();publisher->publish(out);
        RCLCPP_INFO(get_logger(),"Map centre %.1f %.1f (%d inliers)",hit.x(),hit.y(),best);
    }
public:
    Terrain():Node("terrain_matching") {
        survey=declare_parameter<bool>("survey",false);
        dir=declare_parameter<std::string>("map_dir","maps/baylands");
        auto path=dir/"index.txt";
        if(survey) {
            if(fs::exists(path)) throw std::runtime_error("Map exists. Choose a new map_dir.");
            fs::create_directories(dir);
            index.open(path);
            if(!index) throw std::runtime_error("Cannot create index");
            truth=create_subscription<Truth>("/survey/truth",100,[this](Truth::ConstSharedPtr p){
                if(!origin){z0=p->pose.position.z;origin=true;}
                poses.push_back(*p);if(poses.size()>300) poses.pop_front();
            });
        } else {
            std::ifstream input(path);
            std::string file;
            double x,y,h,w,i,j,k;
            while(input>>file>>x>>y>>h>>w>>i>>j>>k) {
                Tile tile;tile.pos=V3(x,y,h);tile.rot=Q(w,i,j,k);
                auto gray=cv::imread((dir/file).string(),cv::IMREAD_GRAYSCALE);
                if(gray.size()==cv::Size(640,480) && tile.extract(gray)) tiles.push_back(tile);
            }
            if(tiles.empty()) throw std::runtime_error("No reference views. Run survey first.");
            publisher=create_publisher<Fix>("/terrain/centre",10);
        }
        camera=create_subscription<Image>("/cessna/camera/image_raw",
            rclcpp::SensorDataQoS().keep_last(1),[this](Image::ConstSharedPtr m){
                double t=rclcpp::Time(m->header.stamp).seconds();
                if(t-last<0.45) return;
                last=t;
                if(m->width!=640 || m->height!=480) {RCLCPP_ERROR(get_logger(),"Expected 640 x 480");return;}
                try {
                    auto view=cv_bridge::toCvShare(m,"mono8");
                    if(survey) save(view->image,t);else locate(view->image,*m);
                } catch(const std::exception &e) {RCLCPP_ERROR(get_logger(),"%s",e.what());}
            });
    }
};
int main(int argc,char **argv) {
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<Terrain>());
    rclcpp::shutdown();
}
