#pragma once

// x_{k+1} = F x_k + B u_k + w,  z_k = H x_k + v
class ScalarKF {
  public:
    ScalarKF(double x0, double P0, double F, double B, double H, double Q, double R);

    void predict(double u = 0.0);
    void update(double z);

    double x() const {
        return x_;
    }
    double P() const {
        return P_;
    }

  private:
    double x_, P_, F_, B_, H_, Q_, R_;
};
