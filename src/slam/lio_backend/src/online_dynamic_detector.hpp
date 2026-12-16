#pragma once
#include "nav_stage_probe.hpp"

// Backend-owned diagnostic worker. No NDT state, ikd-tree access or map writes.
#include "voxel_ray_evidence.hpp"
#include "runtime_debug_stream.hpp"
#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.h>
#include <atomic>
#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>
#include <string>
#include <string_view>
#include <geometry_msgs/msg/pose.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <utility>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class OnlineDynamicDetector {
  using Clock = voxel_ray_evidence::Clock;
  using Config = voxel_ray_evidence::Config;
  using Filter = voxel_ray_evidence::Filter;
  using Result = voxel_ray_evidence::Result;
  using Vec3 = voxel_ray_evidence::Vec3;
  using Pose = Eigen::Isometry3d;
  using CloudMsg = sensor_msgs::msg::PointCloud2;
  using Odom = nav_msgs::msg::Odometry;
  using Stamp = builtin_interfaces::msg::Time;
  struct Sample { Odom odom; CloudMsg cloud; };
  rclcpp::Node &node_;
  lio_logging::DebugStream *debug_stream_;
  tf2_ros::Buffer &tf_;
  const std::string odom_frame_, imu_frame_, lidar_frame_;
  Config cfg_;
  bool enabled_ = false;
  int interval_ = 3;
  double max_age_s_ = 1.0, max_future_s_ = 0.10, reset_gap_s_ = 1.5;
  double reset_translation_m_ = 1.0, reset_rotation_rad_ = 0.6108652382;
  double rollback_s_ = 0.5;
  size_t max_cloud_bytes_ = 8000000;
  std::optional<Filter> filter_;
  rclcpp::Publisher<CloudMsg>::SharedPtr removed_pub_, new_pub_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<Sample> pending_;
  std::thread worker_;
  std::atomic<bool> stopping_{false};
  std::atomic<uint64_t> offered_{0}, replaced_{0}, rejected_{0};
  // Worker-exclusive state below.
  int64_t last_stamp_ = 0, last_ros_ns_ = 0;
  std::optional<Pose> last_pose_;
  std::optional<Eigen::Vector3d> last_mount_;
  Stamp last_message_stamp_{};
  Clock::time_point last_good_wall_{};
  bool published_nonempty_ = false;
  Clock::time_point last_log_{};
  uint64_t processed_ = 0, skipped_ = 0;
  size_t report_samples_ = 0, report_budget_exceeded_ = 0;
  double report_sum_ms_ = 0.0, report_max_ms_ = 0.0;

  static int64_t stamp_ns(const Stamp &s) {
    return static_cast<int64_t>(s.sec)*1000000000LL+s.nanosec;
  }
  static bool rigid_pose(const geometry_msgs::msg::Pose &msg, Pose &out) {
    Eigen::Quaterniond q(msg.orientation.w,msg.orientation.x,msg.orientation.y,msg.orientation.z);
    Eigen::Vector3d t(msg.position.x,msg.position.y,msg.position.z);
    if (!std::isfinite(q.norm()) || q.norm()<0.5 || !t.allFinite()) return false;
    out=Pose::Identity();out.linear()=q.normalized().toRotationMatrix();out.translation()=t;
    return out.matrix().allFinite();
  }
  bool fresh(int64_t stamp) const {
    const int64_t now=node_.now().nanoseconds();
    if (stamp<=0 || now<=0) return false;
    const long double age=(static_cast<long double>(now)-stamp)*1e-9L;
    return age<=max_age_s_ && age>=-max_future_s_;
  }
  bool valid_layout(const CloudMsg &c) const {
    const uint64_t n=static_cast<uint64_t>(c.width)*c.height;
    if (!n || n>static_cast<uint64_t>(cfg_.max_input_points) || !c.point_step ||
        static_cast<uint64_t>(c.width)*c.point_step>c.row_step ||
        static_cast<uint64_t>(c.height)*c.row_step>c.data.size() || c.data.size()>max_cloud_bytes_)
      return false;
    // PCL conversion uses native float fields. Reject malformed/non-native endian layouts.
    const uint16_t endian_probe=1;
    const bool native_big=*reinterpret_cast<const unsigned char*>(&endian_probe)==0;
    if (c.is_bigendian!=native_big) return false;
    for (const char *name:{"x","y","z"}) {
      const auto field=std::find_if(c.fields.begin(),c.fields.end(),[&](const auto &f){return f.name==name;});
      if (field==c.fields.end() || field->datatype!=sensor_msgs::msg::PointField::FLOAT32 ||
          field->count!=1 || static_cast<uint64_t>(field->offset)+4>c.point_step) return false;
    }
    return true;
  }
  void publish(const Result &r,const Stamp &stamp) {
    pcl::PointCloud<pcl::PointXYZI> removed, added;
    std::vector<float> current_free;
    for(const auto &c:r.candidates) {
      const auto p=voxel_ray_evidence::center(c.key,cfg_.voxel_size);
      pcl::PointXYZI point;
      point.x=static_cast<float>(p[0]);point.y=static_cast<float>(p[1]);point.z=static_cast<float>(p[2]);
      point.intensity=static_cast<float>(c.change==voxel_ray_evidence::Change::Disappeared?c.frees:c.hits);
      if (c.change==voxel_ray_evidence::Change::Disappeared) {removed.push_back(point);current_free.push_back(c.observed_this_frame?1.f:0.f);}
      else added.push_back(point);
    }
    // Explicit width/height for empty snapshots too; RViz receives an empty update.
    removed.width=static_cast<uint32_t>(removed.size());removed.height=1;removed.is_dense=true;
    added.width=static_cast<uint32_t>(added.size());added.height=1;added.is_dense=true;
    CloudMsg a,b;
    // Preserve x/y/z/intensity for RViz; include explicit deletion protocol metadata.
    // Existing diagnostic-only consumers can ignore the extra fields.
    sensor_msgs::PointCloud2Modifier modifier(a);
    const int float32=sensor_msgs::msg::PointField::FLOAT32;
    modifier.setPointCloud2Fields(7,"x",1,float32,"y",1,float32,"z",1,float32,
        "intensity",1,float32,"voxel_size",1,float32,"evidence_window_s",1,float32,"free_current",1,float32);
    modifier.resize(removed.size());
    a.height=1;a.width=static_cast<uint32_t>(removed.size());a.row_step=a.width*a.point_step;
    const uint16_t endian_probe=1;
    a.is_bigendian=*reinterpret_cast<const unsigned char*>(&endian_probe)==0;
    a.is_dense=true;
    if(!removed.empty()) {
      sensor_msgs::PointCloud2Iterator<float> x(a,"x"),y(a,"y"),z(a,"z"),f(a,"intensity"),
          leaf(a,"voxel_size"),window(a,"evidence_window_s"),fresh_free(a,"free_current");
      size_t j=0;
      for(const auto &p:removed) {
        *x=p.x;*y=p.y;*z=p.z;*f=p.intensity;*leaf=static_cast<float>(cfg_.voxel_size);
        *window=static_cast<float>(cfg_.window_s);*fresh_free=current_free[j++];++x;++y;++z;++f;++leaf;++window;++fresh_free;
      }
    }
    pcl::toROSMsg(added,b);
    a.header.frame_id=b.header.frame_id=odom_frame_;
    a.header.stamp=b.header.stamp=stamp;
    removed_pub_->publish(a);new_pub_->publish(b);
    published_nonempty_=!removed.empty()||!added.empty();
    last_message_stamp_=stamp;
  }
  void reset(const char *reason) {
    filter_->clear();last_stamp_=0;last_pose_.reset();last_mount_.reset();last_good_wall_={};
    if(published_nonempty_) publish(Result{},last_message_stamp_);
    RCLCPP_INFO(node_.get_logger(),"[ONLINE_DYNAMIC_RESET] reason=%s",reason);
  }
  void report(const char *reason,const Result &r,double ms) {
    // LIO_DETAIL(debug_stream_,node_.get_logger(),"[ONLINE_DYNAMIC_DETAIL] status=%s rays=%zu tracked=%zu disappeared=%zu appeared=%zu elapsed_ms=%.2f",reason,r.rays,r.tracked,r.disappeared,r.appeared,ms);
    ++report_samples_; report_sum_ms_ += ms; report_max_ms_ = std::max(report_max_ms_, ms);
    if (ms > cfg_.soft_budget_ms) ++report_budget_exceeded_;
    const auto t=Clock::now();
    if(last_log_!=Clock::time_point{}&&t-last_log_<std::chrono::seconds(2)) return;
    last_log_=t;
    NAV_ASYNC_INFO(node_.get_logger(),
      "[ONLINE_DYNAMIC] status=%s processed=%zu skipped=%zu offered=%zu replaced=%zu rejected=%zu hits=%zu frees=%zu rays=%zu tracked=%zu disappeared=%zu appeared=%zu published=%zu elapsed_ms=%.2f samples=%zu mean_ms=%.2f max_ms=%.2f budget_exceeded=%zu",
      reason,static_cast<size_t>(processed_),static_cast<size_t>(skipped_),
      static_cast<size_t>(offered_.load()),static_cast<size_t>(replaced_.load()),static_cast<size_t>(rejected_.load()),
      r.hit_voxels,r.free_voxels,r.rays,r.tracked,r.disappeared,r.appeared,r.candidates.size(),ms,report_samples_,report_sum_ms_/report_samples_,report_max_ms_,report_budget_exceeded_);
    report_samples_=report_budget_exceeded_=0;report_sum_ms_=report_max_ms_=0.0;
  }
  void process(const Sample &s) {
    static thread_local nav_stage_probe::Window probe_window;
    nav_stage_probe::Trace probe(probe_window,node_.get_logger(),"LIO_BACKEND_DYNAMIC_PERF",50.);
    probe.arm(stamp_ns(s.cloud.header.stamp));
    const auto begin=Clock::now();
    const auto stamp=stamp_ns(s.cloud.header.stamp);
    auto skip=[&](const char *why){++skipped_;report(why,Result{},std::chrono::duration<double,std::milli>(Clock::now()-begin).count());};
    if (!fresh(stamp)||!valid_layout(s.cloud)) {skip("stale_or_invalid_cloud");return;}
    if (stamp<=last_stamp_) {skip("duplicate_or_out_of_order");return;}
    Pose odom_imu;
    if (!rigid_pose(s.odom.pose.pose,odom_imu)) {skip("invalid_odom");return;}
    Eigen::Vector3d mount;
    try {
      // The installed lidar-to-IMU mount must be static, same convention as build_static_map.
      const auto tf=tf_.lookupTransform(imu_frame_,lidar_frame_,tf2::TimePointZero);
      mount=Eigen::Vector3d(tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z);
      if(!mount.allFinite()) {skip("invalid_lidar_mount");return;}
    } catch(const std::exception &) {skip("waiting_static_lidar_tf");return;}
    if (last_stamp_ && (static_cast<double>(stamp-last_stamp_)*1e-9>reset_gap_s_ ||
        (odom_imu.translation()-last_pose_->translation()).norm()>reset_translation_m_ ||
        Eigen::AngleAxisd(last_pose_->linear().transpose()*odom_imu.linear()).angle()>reset_rotation_rad_ ||
        (mount-*last_mount_).norm()>1e-4)) reset("odom_gap_pose_or_mount_change");
    probe.mark("input_tf_reset");
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(s.cloud,cloud);
    probe.mark("cloud_convert");
    std::vector<Vec3> points;points.reserve(cloud.size());
    for(const auto &p:cloud) {
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))continue;
      const Eigen::Vector3d q=odom_imu*Eigen::Vector3d(p.x,p.y,p.z);
      points.push_back({q.x(),q.y(),q.z()});
    }
    const Eigen::Vector3d origin=odom_imu*mount;
    probe.mark("point_transform");
    Result r=filter_->update({origin.x(),origin.y(),origin.z()},points,stamp,begin);
    probe.mark("dynamic_filter");
    const double ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
    if(std::string_view(r.status)!="ok") {++skipped_;report(r.status,r,ms);return;}
    // A long sample or clock jump cannot publish stale candidates.
    if(stopping_.load()||!fresh(stamp)) {reset("expired_during_compute");return;}
    last_stamp_=stamp;last_pose_=odom_imu;last_mount_=mount;last_good_wall_=Clock::now();
    ++processed_;publish(r,s.cloud.header.stamp);
    probe.mark("dynamic_publish");
    report(r.status,r,ms);
    probe.mark("dynamic_log");
    probe.complete();
  }
  void loop() {
    while(!stopping_.load()) {
      std::optional<Sample> sample;
      {
        std::unique_lock<std::mutex> l(mutex_);
        cv_.wait_for(l,std::chrono::milliseconds(100),[&]{return stopping_.load()||pending_.has_value();});
        if(stopping_.load()) return;
        sample=std::move(pending_);pending_.reset();
      }
      try {
        const int64_t ros=node_.now().nanoseconds();
        if(last_ros_ns_>0 && static_cast<long double>(last_ros_ns_)-ros>rollback_s_*1e9L) {
          reset("ros_clock_rollback");sample.reset();
          std::lock_guard<std::mutex> l(mutex_);pending_.reset();
        }
        last_ros_ns_=ros;
        // No accepted frames (including IMU recovery / upstream stalls): expire display and evidence.
        if(last_good_wall_!=Clock::time_point{} &&
            (std::chrono::duration<double>(Clock::now()-last_good_wall_).count()>reset_gap_s_ || !fresh(last_stamp_)))
          reset("input_stale_or_paused");
        if(sample) process(*sample);
      } catch(const std::exception &e) {
        RCLCPP_WARN(node_.get_logger(),"[ONLINE_DYNAMIC_EXCEPTION] %s",e.what());
        try {reset("exception");}catch(...){}
      } catch(...) {
        RCLCPP_WARN(node_.get_logger(),"[ONLINE_DYNAMIC_EXCEPTION] unknown exception");
        try {reset("exception");}catch(...){}
      }
    }
  }
 public:
  OnlineDynamicDetector(rclcpp::Node &node,tf2_ros::Buffer &tf,std::string odom,std::string imu,std::string lidar,lio_logging::DebugStream *debug_stream=nullptr)
      :node_(node),debug_stream_(debug_stream),tf_(tf),odom_frame_(std::move(odom)),imu_frame_(std::move(imu)),lidar_frame_(std::move(lidar)) {
    auto d=[&](const char *name,double v){return node_.declare_parameter<double>(std::string("online_dynamic.")+name,v);};
    auto i=[&](const char *name,int v){return node_.declare_parameter<int>(std::string("online_dynamic.")+name,v);};
    enabled_=node_.declare_parameter<bool>("online_dynamic.enabled",false);
    cfg_.voxel_size=d("voxel_size",.30);
    cfg_.ray_max_length=d("ray_max_length",15.0);
    cfg_.ray_start_margin=d("ray_start_margin_m",.50);
    cfg_.ray_endpoint_margin=cfg_.voxel_size*d("ray_endpoint_margin_ratio",1.5);
    cfg_.window_s=d("evidence_window_s",5.0);
    cfg_.candidate_max_age_s=d("candidate_max_age_s",1.0);
    cfg_.min_hit_frames=i("min_hit_frames",3);
    cfg_.min_free_frames=i("min_free_frames",5);
    cfg_.max_rays=i("max_rays_per_update",600);
    cfg_.max_input_points=i("max_input_points",60000);
    cfg_.max_frame_voxels=i("max_frame_voxels",40000);
    cfg_.max_tracked_voxels=i("max_tracked_voxels",120000);
    cfg_.max_markers=i("max_published_voxels",3000);
    cfg_.soft_budget_ms=d("computation_budget_ms",30.0);
    interval_=i("update_interval_frames",3);
    max_age_s_=d("max_pair_age_s",1.0);max_future_s_=d("max_future_stamp_s",.10);
    reset_gap_s_=d("reset_gap_s",1.5);rollback_s_=d("clock_rollback_s",.5);
    reset_translation_m_=d("reset_translation_m",1.0);
    const double rot=d("reset_rotation_deg",35.0);reset_rotation_rad_=rot*3.14159265358979323846/180.;
    const int bytes=i("max_cloud_bytes",8000000);
    cfg_.validate();
    auto positive=[](double x){return std::isfinite(x)&&x>0;};
    if(interval_<1||interval_>1000||!positive(max_age_s_)||!positive(max_future_s_)||
       !positive(reset_gap_s_)||!positive(rollback_s_)||!positive(reset_translation_m_)||
       !positive(rot)||rot>180||bytes<1024||bytes>64000000)
      throw std::invalid_argument("invalid online_dynamic worker parameters");
    max_cloud_bytes_=static_cast<size_t>(bytes);
    if(!enabled_) return;
    filter_.emplace(cfg_);
    // Existing sensor_msgs dependency only. RViz PointCloud2 Boxes visualize exact voxel centers.
    auto qos=rclcpp::QoS(1).reliable().durability_volatile();
    removed_pub_=node_.create_publisher<CloudMsg>("dynamic_removed_voxels",qos);
    new_pub_=node_.create_publisher<CloudMsg>("dynamic_new_voxels",qos);
    RCLCPP_INFO(node_.get_logger(),"[ONLINE_DYNAMIC_ENABLED] frame=%s leaf=%.3f interval=%d diagnostic_only=true",
      odom_frame_.c_str(),cfg_.voxel_size,interval_);
    worker_=std::thread([this]{loop();});
  }
  ~OnlineDynamicDetector(){stop();}
  OnlineDynamicDetector(const OnlineDynamicDetector&)=delete;
  OnlineDynamicDetector& operator=(const OnlineDynamicDetector&)=delete;
  void stop(){
    stopping_.store(true);
    {std::lock_guard<std::mutex> l(mutex_);pending_.reset();}
    cv_.notify_all();if(worker_.joinable())worker_.join();
  }
  void offer(const Odom &odom,const CloudMsg &cloud) noexcept {
    if(!enabled_||stopping_.load())return;
    const auto n=offered_.fetch_add(1);
    if(n%static_cast<uint64_t>(interval_)!=0)return;
    try {
      if(odom.header.frame_id!=odom_frame_||odom.child_frame_id!=imu_frame_||cloud.header.frame_id!=imu_frame_||
         stamp_ns(odom.header.stamp)!=stamp_ns(cloud.header.stamp)||!valid_layout(cloud)||!fresh(stamp_ns(cloud.header.stamp))) {
        rejected_.fetch_add(1);return;
      }
      // Bounded copy; the normal backend retains its original pair. Never hold NDT/state locks.
      Sample s{odom,cloud};
      {
        std::lock_guard<std::mutex> l(mutex_);
        if(stopping_.load())return;
        if(pending_ && stamp_ns(pending_->cloud.header.stamp)>=stamp_ns(cloud.header.stamp)) {rejected_.fetch_add(1);return;}
        if(pending_)replaced_.fetch_add(1);
        pending_=std::move(s);
      }
      cv_.notify_one();
    }catch(...){rejected_.fetch_add(1);}
  }
};
