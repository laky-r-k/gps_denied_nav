#pragma once
#include "nav_math.hpp"
#include <opencv2/features2d.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
namespace nav {
struct Tile {
    V3 pos;
    Q rot;
    std::vector<cv::Point2f> points;
    cv::Mat desc;
    bool extract(const cv::Mat &gray) {
        std::vector<cv::KeyPoint> keys;
        cv::ORB::create(900)->detectAndCompute(gray,cv::noArray(),keys,desc);
        cv::KeyPoint::convert(keys,points);
        return points.size()>=25;
    }
};
// Map the query centre to a surveyed view. Reject poorly distributed matches.
inline int match(const Tile &query,const Tile &ref,V2 &result) {
    std::vector<std::vector<cv::DMatch>> pairs;
    cv::BFMatcher(cv::NORM_HAMMING).knnMatch(query.desc,ref.desc,pairs,2);
    std::vector<cv::Point2f> a,b;
    for(auto &v:pairs) {
        if(v.size()!=2 || v[0].distance>=0.75*v[1].distance) continue;
        a.push_back(query.points[v[0].queryIdx]);b.push_back(ref.points[v[0].trainIdx]);
    }
    if(a.size()<18) return 0;
    cv::Mat mask;
    auto H=cv::findHomography(a,b,cv::RANSAC,3.,mask,800,0.995);
    if(H.empty() || !cv::checkRange(H)) return 0;
    std::vector<cv::Point2f> in,hull;
    for(size_t j=0;j<a.size();++j) if(mask.at<unsigned char>(int(j))) in.push_back(a[j]);
    if(in.size()<15 || in.size()<a.size()*0.55) return 0;
    cv::convexHull(in,hull);
    if(cv::contourArea(hull)<12000 || cv::pointPolygonTest(hull,{319.5f,239.5f},false)<0) return 0;
    std::vector<cv::Point2f> src{{319.5f,239.5f},{339.5f,239.5f},{319.5f,259.5f}},p;
    cv::perspectiveTransform(src,p,H);
    if(!(p[0].x>=0 && p[0].x<640 && p[0].y>=0 && p[0].y<480)) return 0;
    double area=(p[1]-p[0]).cross(p[2]-p[0]);
    if(!(area>50 && area<3200)) return 0;
    try {
        result=ref.pos.head<2>()+ground(ref.rot,ref.pos.z(),p[0].x-319.5,p[0].y-239.5);
    } catch(const std::domain_error &) {return 0;}
    return int(in.size());
}
}
