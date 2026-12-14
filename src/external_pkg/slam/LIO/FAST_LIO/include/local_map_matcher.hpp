#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <deque>
#include <limits>
#include <numeric>
#include <vector>
#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include "common_lib.h"
#include "ikd-Tree/ikd_Tree.h"

namespace fast_lio::local_map_matcher {
using V6 = Eigen::Matrix<double,6,1>;
using M6 = Eigen::Matrix<double,6,6>;
using PoseCovariance = M6;
struct ImuPose { Eigen::Matrix3d R_map_imu=Eigen::Matrix3d::Identity(); Eigen::Vector3d t_map_imu=Eigen::Vector3d::Zero(); };
struct LidarToImu { Eigen::Matrix3d R_imu_lidar=Eigen::Matrix3d::Identity(); Eigen::Vector3d t_imu_lidar=Eigen::Vector3d::Zero(); };
struct Plane { Eigen::Vector3d n_map=Eigen::Vector3d::Zero(); double d=0.; };
using NeighborCallback=std::function<bool(const Eigen::Vector3d&,size_t,std::vector<Eigen::Vector3d>&,std::vector<double>&)>;

template<class Tree>
inline NeighborCallback make_ikdtree_neighbor_callback(Tree &tree) {
  return [&tree](const Eigen::Vector3d &query, size_t k,
                 std::vector<Eigen::Vector3d> &points,
                 std::vector<double> &squared_distances) {
    if (!query.allFinite() || k == 0) return false;
    PointType q;
    q.x = static_cast<float>(query.x());
    q.y = static_cast<float>(query.y());
    q.z = static_cast<float>(query.z());
    PointVector neighbors;
    std::vector<float> distances;
    tree.Nearest_Search(q, static_cast<int>(k), neighbors, distances);
    points.clear();
    squared_distances.clear();
    points.reserve(neighbors.size());
    squared_distances.reserve(distances.size());
    for (const auto &p : neighbors) points.emplace_back(p.x, p.y, p.z);
    for (float d : distances) squared_distances.push_back(d);
    return neighbors.size() == k && distances.size() == k;
  };
}

class PlaneQuery { public: virtual ~PlaneQuery()=default; virtual bool query(const Eigen::Vector3d&,Plane&) const=0; };

// Adapter for synthetic maps or an ikd-tree Nearest_Search callback.
class FittedNeighborPlaneQuery final: public PlaneQuery {
 public:
  FittedNeighborPlaneQuery(NeighborCallback cb,size_t k=5,double max_d2=5.,double max_error=.1):cb_(std::move(cb)),k_(k),max_d2_(max_d2),max_error_(max_error){}
  bool query(const Eigen::Vector3d&q,Plane&out)const override {
    if(!cb_||!q.allFinite()||k_<3)return false;
    std::vector<Eigen::Vector3d> p;std::vector<double>d;
    if(!cb_(q,k_,p,d)||p.size()<k_||d.size()<k_||!std::isfinite(d[k_-1])||d[k_-1]>max_d2_)return false;
    Eigen::Vector3d c=Eigen::Vector3d::Zero();for(size_t i=0;i<k_;++i){if(!p[i].allFinite())return false;c+=p[i];}c/=double(k_);
    Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();for(size_t i=0;i<k_;++i){auto x=p[i]-c;cov.noalias()+=x*x.transpose();}
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);if(es.info()!=Eigen::Success)return false;
    out.n_map=es.eigenvectors().col(0).normalized();out.d=-out.n_map.dot(c);
    for(size_t i=0;i<k_;++i)if(std::abs(out.n_map.dot(p[i])+out.d)>max_error_)return false;
    return out.n_map.allFinite();
  }
 private: NeighborCallback cb_;size_t k_;double max_d2_,max_error_;
};
struct Config {
  int max_iterations=8;double damping=1e-9,translation_epsilon=1e-4,rotation_epsilon=1e-4;
  double residual_variance_m2=.001,huber_delta_m=0.,score_scale=.9,min_score=.9;
  size_t min_matches=20;double min_ratio=.1,max_mean_abs_residual_m=.15;
  double rotation_geometry_scale_m=1.,degeneracy_ratio=1e-5;
};
struct Observation {
  size_t source_index=0;Eigen::Vector3d p_lidar=Eigen::Vector3d::Zero(),p_imu=Eigen::Vector3d::Zero(),p_map=Eigen::Vector3d::Zero();
  Plane plane;double residual_m=0.,robust_weight=1.,weight_inverse_m2=0.;Eigen::Matrix<double,1,6> J=Eigen::Matrix<double,1,6>::Zero();
};
struct Residuals { double mean_signed=INFINITY,mean_abs=INFINITY,rms=INFINITY,median_abs=INFINITY,p95_abs=INFINITY,max_abs=INFINITY; };
struct Information {
  // [delta_t_map xyz (m), delta_theta_imu xyz (rad)]. Translation is additive
  // in map; rotation uses R_new=R_map_imu*Exp(delta_theta_imu) (right/local).
  std::array<const char*,6> state_order{{"delta_t_map_x_m","delta_t_map_y_m","delta_t_map_z_m","delta_theta_imu_x_rad","delta_theta_imu_y_rad","delta_theta_imu_z_rad"}};
  const char* pose="T_map_imu";const char* perturbation="right_multiplicative_local_imu";
  const char* residual="n_map^T*p_map+d";const char* weight="robust_weight/residual_variance_m2";
  double residual_variance_m2=.001,huber_delta_m=0.;
  M6 weighted_JtJ=M6::Zero(); // sum robust_weight J'J; not covariance information
  M6 observation_information=M6::Zero(); // sum robust_weight/variance J'J
  Eigen::Matrix<double,6,1> normalized_eigenvalues=Eigen::Matrix<double,6,1>::Zero();
  int normalized_rank=0;double eigenvalue_ratio=0.,condition=INFINITY;bool degenerate=true;
};
struct Quality { size_t input_count=0,match_count=0;double match_ratio=0.;Residuals residuals;Information information;bool state_valid=false,covariance_valid=false; };
struct Result { bool success=false,converged=false;int iterations=0;double scan_end_time=0.;ImuPose optimized_imu_pose;PoseCovariance candidate_covariance=PoseCovariance::Identity();Quality quality;std::vector<Observation> final_observations; };

inline Eigen::Matrix3d skew(const Eigen::Vector3d&v){Eigen::Matrix3d m;m<<0.,-v.z(),v.y(),v.z(),0.,-v.x(),-v.y(),v.x(),0.;return m;}
inline Eigen::Matrix3d exp_so3(const Eigen::Vector3d&w){double a=w.norm();if(a<1e-10){auto W=skew(w);return Eigen::Matrix3d::Identity()+W+.5*W*W;}return Eigen::AngleAxisd(a,w/a).toRotationMatrix();}
inline bool valid_rotation(const Eigen::Matrix3d&R){return R.allFinite()&&(R.transpose()*R).isApprox(Eigen::Matrix3d::Identity(),1e-8)&&std::abs(R.determinant()-1.)<1e-8;}
inline Eigen::Matrix<double,1,6> jacobian(const ImuPose&T,const Eigen::Vector3d&p_imu,const Eigen::Vector3d&n){Eigen::Matrix<double,1,6>J;J.head<3>()=n.transpose();J.tail<3>()=p_imu.cross(T.R_map_imu.transpose()*n).transpose();return J;}
inline double robust_weight(double r,const Config&c){return c.huber_delta_m<=0.||std::abs(r)<=c.huber_delta_m?1.:c.huber_delta_m/std::abs(r);}

inline bool build_observations(const std::vector<Eigen::Vector3d>&cloud_lidar,const LidarToImu&T_imu_lidar,const ImuPose&T_map_imu,const PlaneQuery&map,const Config&c,std::vector<Observation>&out){
  out.clear();if(!T_imu_lidar.R_imu_lidar.allFinite()||!valid_rotation(T_imu_lidar.R_imu_lidar)||!T_imu_lidar.t_imu_lidar.allFinite()||!valid_rotation(T_map_imu.R_map_imu)||!T_map_imu.t_map_imu.allFinite()||!std::isfinite(c.residual_variance_m2)||c.residual_variance_m2<=0.)return false;
  for(size_t i=0;i<cloud_lidar.size();++i){const auto&pl=cloud_lidar[i];if(!pl.allFinite())continue;auto pi=T_imu_lidar.R_imu_lidar*pl+T_imu_lidar.t_imu_lidar;auto pm=T_map_imu.R_map_imu*pi+T_map_imu.t_map_imu;Plane plane;if(!map.query(pm,plane)||!plane.n_map.allFinite()||!std::isfinite(plane.d))continue;double nn=plane.n_map.norm();if(nn<1e-12||!std::isfinite(nn))continue;plane.n_map/=nn;plane.d/=nn;double r=plane.n_map.dot(pm)+plane.d;double denom=std::sqrt(pl.norm());double score=denom>1e-6?1.-c.score_scale*std::abs(r)/denom:-INFINITY;if(!std::isfinite(r)||score<=c.min_score)continue;Observation o;o.source_index=i;o.p_lidar=pl;o.p_imu=pi;o.p_map=pm;o.plane=plane;o.residual_m=r;o.robust_weight=robust_weight(r,c);o.weight_inverse_m2=o.robust_weight/c.residual_variance_m2;o.J=jacobian(T_map_imu,pi,plane.n_map);if(o.J.allFinite()&&std::isfinite(o.weight_inverse_m2))out.push_back(o);}
  return true;
}
inline M6 make_information(const std::vector<Observation>&obs,bool normalized_noise){M6 H=M6::Zero();for(const auto&o:obs)H.noalias()+=(normalized_noise?o.weight_inverse_m2:o.robust_weight)*o.J.transpose()*o.J;return .5*(H+H.transpose());}
inline Residuals residual_stats(const std::vector<Observation>&obs){Residuals q;if(obs.empty())return q;std::vector<double>a;double signed_sum=0.,sq=0.;for(const auto&o:obs){signed_sum+=o.residual_m;sq+=o.residual_m*o.residual_m;a.push_back(std::abs(o.residual_m));}std::sort(a.begin(),a.end());q.mean_signed=signed_sum/obs.size();q.mean_abs=std::accumulate(a.begin(),a.end(),0.)/obs.size();q.rms=std::sqrt(sq/obs.size());size_t m=a.size()/2;q.median_abs=a.size()%2?a[m]:.5*(a[m-1]+a[m]);q.p95_abs=a[size_t(std::ceil(.95*a.size()))-1];q.max_abs=a.back();return q;}
inline Information make_quality_information(const std::vector<Observation>&obs,const Config&c){Information q;q.weighted_JtJ=make_information(obs,false);q.observation_information=make_information(obs,true);q.residual_variance_m2=c.residual_variance_m2;q.huber_delta_m=c.huber_delta_m;M6 norm=M6::Zero();double s=std::max(c.rotation_geometry_scale_m,1e-9);for(const auto&o:obs){auto J=o.J;J.tail<3>()/=s;norm.noalias()+=o.weight_inverse_m2*J.transpose()*J;}Eigen::SelfAdjointEigenSolver<M6>es(.5*(norm+norm.transpose()));if(es.info()!=Eigen::Success)return q;q.normalized_eigenvalues=es.eigenvalues();double lo=std::max(0.,es.eigenvalues()(0)),hi=std::max(0.,es.eigenvalues()(5));if(hi>0.){q.eigenvalue_ratio=lo/hi;if(lo>0.)q.condition=hi/lo;}q.normalized_rank=int((es.eigenvalues().array()>hi*c.degeneracy_ratio).count());q.degenerate=q.normalized_rank<6;return q;}

inline Result optimize_pose_point_to_plane(const ImuPose&initial_imu_pose_map,const std::vector<Eigen::Vector3d>&deskewed_cloud_lidar,const LidarToImu&T_imu_lidar,const PlaneQuery&map,const Config&c=Config(),const PoseCovariance&initial_covariance=PoseCovariance::Identity(),double scan_end_time=0.){
  Result out;out.scan_end_time=scan_end_time;out.optimized_imu_pose=initial_imu_pose_map;out.candidate_covariance=initial_covariance;if(!std::isfinite(scan_end_time)||c.max_iterations<1||!std::isfinite(c.damping)||c.damping<0.||!initial_covariance.allFinite()||!initial_covariance.isApprox(initial_covariance.transpose(),1e-8))return out;Eigen::LDLT<PoseCovariance> prior_ldlt(initial_covariance);if(prior_ldlt.info()!=Eigen::Success||!prior_ldlt.isPositive())return out;ImuPose pose=initial_imu_pose_map;std::vector<Observation>obs;bool solved=false;
  for(int i=0;i<c.max_iterations;++i){out.iterations=i+1;if(!build_observations(deskewed_cloud_lidar,T_imu_lidar,pose,map,c,obs)||obs.size()<c.min_matches)break;M6 H=make_information(obs,false);V6 g=V6::Zero();for(const auto&o:obs)g.noalias()+=o.robust_weight*o.J.transpose()*o.residual_m;H.diagonal().array()+=c.damping;Eigen::LDLT<M6>ldlt(H);if(ldlt.info()!=Eigen::Success||!ldlt.isPositive())break;V6 dx=ldlt.solve(-g);if(!dx.allFinite())break;pose.t_map_imu+=dx.head<3>();pose.R_map_imu*=exp_so3(dx.tail<3>());solved=true;if(dx.head<3>().norm()<=c.translation_epsilon&&dx.tail<3>().norm()<=c.rotation_epsilon){out.converged=true;break;}}
  // Fresh query and linearization at returned pose are the sole source of quality outputs.
  std::vector<Observation>final_obs;bool final_ok=solved&&build_observations(deskewed_cloud_lidar,T_imu_lidar,pose,map,c,final_obs);out.quality.input_count=deskewed_cloud_lidar.size();out.quality.match_count=final_obs.size();out.quality.match_ratio=deskewed_cloud_lidar.empty()?0.:double(final_obs.size())/deskewed_cloud_lidar.size();out.quality.residuals=residual_stats(final_obs);out.quality.information=make_quality_information(final_obs,c);out.quality.state_valid=valid_rotation(pose.R_map_imu)&&pose.t_map_imu.allFinite();PoseCovariance posterior=initial_covariance;if(final_ok){PoseCovariance precision=prior_ldlt.solve(PoseCovariance::Identity());precision+=out.quality.information.observation_information;Eigen::LDLT<PoseCovariance> posterior_ldlt(precision);if(posterior_ldlt.info()==Eigen::Success&&posterior_ldlt.isPositive()){posterior=posterior_ldlt.solve(PoseCovariance::Identity());posterior=.5*(posterior+posterior.transpose());}}out.quality.covariance_valid=posterior.allFinite()&&posterior.isApprox(posterior.transpose(),1e-8);if(out.quality.covariance_valid){Eigen::LDLT<PoseCovariance> posterior_check(posterior);out.quality.covariance_valid=posterior_check.info()==Eigen::Success&&posterior_check.isPositive();}out.success=final_ok&&out.converged&&final_obs.size()>=c.min_matches&&out.quality.match_ratio>=c.min_ratio&&out.quality.residuals.mean_abs<=c.max_mean_abs_residual_m&&!out.quality.information.degenerate&&out.quality.state_valid&&out.quality.covariance_valid;out.final_observations=std::move(final_obs);if(out.success){out.optimized_imu_pose=pose;out.candidate_covariance=posterior;}return out;
}
} // namespace fast_lio::local_map_matcher
