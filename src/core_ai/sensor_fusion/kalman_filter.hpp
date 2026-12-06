#ifndef KALMAN_FILTER_HPP
#define KALMAN_FILTER_HPP
namespace CoreAI {
class KalmanFilter {
public:
 bool init(double process_noise,double measurement_noise,double initial_estimate=0.0,double initial_variance=1.0);
 bool update(double measurement,double* estimate_out=nullptr);
 double estimate() const { return estimate_; }
 double variance() const { return covariance_; }
private: double estimate_{0},covariance_{1},q_{0.01},r_{0.1};
};
}
#endif
