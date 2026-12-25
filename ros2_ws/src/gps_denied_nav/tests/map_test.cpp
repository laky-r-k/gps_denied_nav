#include "../src/map_math.hpp"
#include <iostream>
using namespace nav;
int main(){
    cv::Mat a(480,640,CV_8U),b;
    cv::RNG rng(87);
    rng.fill(a,cv::RNG::UNIFORM,0,256);
    cv::GaussianBlur(a,a,cv::Size(3,3),0);
    cv::Mat shift=(cv::Mat_<double>(2,3)<<1,0,32,0,1,0);
    cv::warpAffine(a,b,shift,a.size());
    Tile ref,query;
    ref.pos=V3(20,30,100.05);ref.rot=Q::Identity();
    V2 hit;
    if(!ref.extract(a)||!query.extract(b)||!match(query,ref,hit))return 1;
    if((hit-V2(20,40)).norm()>0.5)return 2;
    rng.fill(b,cv::RNG::UNIFORM,0,256);
    if(query.extract(b)&&match(query,ref,hit))return 3;
    std::cout<<"PASS translated reference and unrelated frame\n";
}
