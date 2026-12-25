#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace nav {
using V2=Eigen::Vector2d;
using V3=Eigen::Vector3d;
using Q=Eigen::Quaterniond;

// The SDF camera is at (0,0,-0.05) with +90 deg pitch in FLU.
// Pixel right = -body Y, pixel down = -body X, optical axis = -body Z.
// Return the horizontal offset from the aircraft to the point on a flat plane.
inline V2 ground(Q q,double h,double du=0,double dv=0) {
    if (!std::isfinite(h) || h<5 || !q.coeffs().allFinite() || q.norm()<0.5)
        throw std::domain_error("Invalid height or attitude");
    q.normalize();
    V3 arm=q*V3(0,0,-0.05);
    V3 ray=q*V3(-dv/320.,-du/320.,-1);
    if (!ray.allFinite() || ray.z()>-0.45) throw std::domain_error("Oblique ray");
    return (arm-ray*((h+arm.z())/ray.z())).head<2>();
}
inline double height(double pa,double p0) {
    return 44330.0*(1-std::pow(pa/p0,0.190295));
}

// Independent linear Kalman filters for ENU axes. Attitude is supplied by
// Gazebo's IMU. We do not estimate attitude or cross-axis correlations.
struct Axis {
    V3 x=V3::Zero(); // position, velocity, residual acceleration bias
    Eigen::Matrix3d P=V3(1,0.25,0.01).asDiagonal();
    void predict(double a,double dt) {
        double half=dt*dt/2;
        Eigen::Matrix3d F;
        F<<1,dt,-half, 0,1,-dt, 0,0,1;
        V3 b(half,dt,0);
        x=(F*x+b*a).eval();
        P=(F*P*F.transpose()+0.25*b*b.transpose()).eval();
        P(2,2)+=0.0001*dt;
    }
    bool accepts(int k,double z,double variance) const {
        const double e=z-x(k);
        return std::isfinite(z) && e*e<25*(P(k,k)+variance);
    }
    void update(int k,double z,double variance) {
        const V3 K=P.col(k)/(P(k,k)+variance);
        x+=K*(z-x(k));
        Eigen::Matrix3d A=Eigen::Matrix3d::Identity();
        A.col(k)-=K;
        P=(A*P*A.transpose()+variance*K*K.transpose()).eval();
    }
};
}
