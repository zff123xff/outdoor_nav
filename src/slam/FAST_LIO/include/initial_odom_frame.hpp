#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
namespace fast_lio_initialization
{
inline bool valid_rotation(const Eigen::Matrix3d &r)
{
  return r.allFinite() &&
    (r.transpose()*r-Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff()<1e-6 &&
    std::abs(r.determinant()-1.0)<1e-6;
}
// Stationary specific force points up. Odom begins at base_link;
// its X axis is the horizontal projection of base forward.
inline bool gravity_aligned_base_origin(
    const Eigen::Vector3d &acc_imu, const Eigen::Matrix3d &r_bi,
    const Eigen::Vector3d &t_bi, Eigen::Matrix3d &r_oi, Eigen::Vector3d &p_oi)
{
  if (!valid_rotation(r_bi) || !t_bi.allFinite() || !acc_imu.allFinite()) return false;
  const double n=acc_imu.norm();
  if (!std::isfinite(n) || n<1e-6) return false;
  const Eigen::Vector3d up=r_bi*(acc_imu/n);
  Eigen::Vector3d forward=Eigen::Vector3d::UnitX()-up*up.x();
  const double h=forward.norm();
  if (!std::isfinite(h) || h<1e-6) return false;
  forward/=h;
  Eigen::Matrix3d r_ob;
  r_ob.row(0)=forward.transpose();
  r_ob.row(1)=up.cross(forward).transpose();
  r_ob.row(2)=up.transpose();
  const Eigen::Matrix3d r=r_ob*r_bi;
  const Eigen::Vector3d p=r_ob*t_bi;
  if (!valid_rotation(r) || !p.allFinite()) return false;
  r_oi=r; p_oi=p;
  return true;
}
}
