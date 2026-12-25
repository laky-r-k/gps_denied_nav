#include "../src/nav_math.hpp"
#include <iostream>
using namespace nav;
void check(bool ok){if(!ok) throw std::runtime_error("test failed");}
int main(){
    auto q=Q::Identity();
    check(ground(q,100).norm()<1e-9);
    check((ground(q,100.05,32,0)-V2(0,-10)).norm()<1e-6);
    check((ground(q,100.05,0,32)-V2(-10,0)).norm()<1e-6);
    Q yaw(Eigen::AngleAxisd(M_PI/2,V3::UnitZ()));
    check((ground(yaw,100.05,0,32)-V2(0,-10)).norm()<1e-6);
    bool bad=false;
    try {ground(q,1);}catch(const std::domain_error&){bad=true;}
    check(bad);
    check(std::abs(height(101325*std::pow(1-100./44330,1/0.190295),101325)-100)<1e-4);
    Axis x;
    for(int j=0;j<250;++j) x.predict(2,0.004);
    check(std::abs(x.x(0)-1)<1e-6 && std::abs(x.x(1)-2)<1e-6);
    check(!x.accepts(0,1000,9));
    for(int j=0;j<10000;++j){
        x.predict(0.04,0.004);
        if(j%13==0)x.update(1,2,2.25);
        if(j%250==0)x.update(0,1+2*(j+1)*.004,9);
    }
    check(std::abs(x.x(0)-81)<.1);
    check(x.P.llt().info()==Eigen::Success);
    std::cout<<"PASS projection, pressure, prediction, gating and bias correction\n";
}
