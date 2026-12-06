#include "core_ai/sensor_fusion/kalman_filter.hpp"
#include <cmath>
namespace CoreAI {
bool KalmanFilter::init(double q,double r,double x,double p){
 if(!std::isfinite(q)||!std::isfinite(r)||!std::isfinite(x)||!std::isfinite(p)||q<0||r<=0||p<0)return false;
 q_=q;r_=r;estimate_=x;covariance_=p;return true;
}
bool KalmanFilter::update(double z,double* out){
 if(!std::isfinite(z))return false;
 const double pp=covariance_+q_,k=pp/(pp+r_);
 const double next_estimate=estimate_+k*(z-estimate_);
 const double next_covariance=(1-k)*pp;
 if(!std::isfinite(next_estimate)||!std::isfinite(next_covariance)||next_covariance<0)return false;
 estimate_=next_estimate;covariance_=next_covariance;
 if(out) *out=estimate_;
 return true;
}
}
