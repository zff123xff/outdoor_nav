#include "initial_odom_frame.hpp"
#include <cassert>
#include <iostream>
using namespace fast_lio_initialization;
int main()
{
  using Eigen::Vector3d;
  using Eigen::Matrix3d;
  const Matrix3d r_bi = (Eigen::AngleAxisd(.3141592653589793,Vector3d::UnitY()) *
      Eigen::AngleAxisd(.13,Vector3d::UnitZ())).toRotationMatrix();
  const Vector3d t_bi(.1768,.02329,.6546);
  for (double roll : {0., -.2, .3}) for (double pitch : {0., -.3, .25})
    for (double yaw : {0., 1.1, -2.5}) {
      const Matrix3d world_base = (Eigen::AngleAxisd(yaw,Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch,Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll,Vector3d::UnitX())).toRotationMatrix();
      const Vector3d acc = (world_base*r_bi).transpose()*Vector3d(0.,0.,9.81);
      Matrix3d r_oi;
      Vector3d p_oi;
      assert(gravity_aligned_base_origin(acc,r_bi,t_bi,r_oi,p_oi));
      const Matrix3d r_ob=r_oi*r_bi.transpose();
      assert((p_oi-r_ob*t_bi).norm()<1e-12);
      assert((r_oi*acc.normalized()-Vector3d::UnitZ()).norm()<1e-12);
      const Matrix3d expected=Eigen::AngleAxisd(-yaw,Vector3d::UnitZ()).toRotationMatrix()*world_base;
      assert((r_ob-expected).norm()<1e-12);
    }
  Matrix3d r;
  Vector3d p;
  assert(!gravity_aligned_base_origin(Vector3d::Zero(),r_bi,t_bi,r,p));
  assert(!gravity_aligned_base_origin(r_bi.transpose()*Vector3d::UnitX(),r_bi,t_bi,r,p));
  std::cout<<"initial odom frame checks passed\n";
}
