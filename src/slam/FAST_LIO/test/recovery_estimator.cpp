#include <rclcpp/rclcpp.hpp>
#include "IMU_Processing.hpp"
#include "recovery_estimator.hpp"
#include "recovery_commit.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
constexpr int64_t kEpochNs = 1700000000000000000LL;

void check_impl(bool ok, int line) {
  if (!ok) throw std::runtime_error("recovery estimator test failed at line " + std::to_string(line));
}
#define CHECK(expr) check_impl((expr), __LINE__)

sensor_msgs::msg::Imu::ConstSharedPtr imu_at(int64_t offset_ns) {
  auto msg = std::make_shared<sensor_msgs::msg::Imu>();
  const int64_t ns = kEpochNs + offset_ns;
  msg->header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
  msg->header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  msg->linear_acceleration.z = 1.0;
  return msg;
}

void no_measurement(state_ikfom &, esekfom::dyn_share_datastruct<double> &data) {
  data.valid = false;
  data.converge = true;
}

RecoveryDataContext<PointCloudXYZI>::ValidatedScan make_scan(
    uint64_t id, int64_t begin_ns, int64_t end_ns) {
  RecoveryDataContext<PointCloudXYZI>::ValidatedScan entry;
  entry.scan.frame_id = id;
  entry.scan.begin_ns = begin_ns;
  entry.scan.end_ns = end_ns;
  entry.scan.cloud.reset(new PointCloudXYZI());
  return entry;
}
}

namespace {
namespace lm = fast_lio::local_map_matcher;
class RecoveryCorner : public lm::PlaneQuery {
 public:
  bool empty = false, degenerate = false;
  mutable size_t queries = 0;
  bool query(const V3D &p, lm::Plane &plane) const override {
    ++queries;
    if (empty) return false;
    int axis = 2;
    if (!degenerate) (p.array() - 3.).abs().minCoeff(&axis);
    plane.n_map = V3D::Unit(axis);
    plane.d = -3.;
    return true;
  }
};

void fusion_sequence(const V3D &velocity, double yaw_rate) {
  LastValidEstimatorSnapshot snapshot;
  snapshot.valid = snapshot.lidar_constrained = true;
  snapshot.integration_end_ns = kEpochNs - 1000000000;
  snapshot.state.grav = S2(0., 0., -1.);
  snapshot.state.pos = V3D(.04, -.03, .02);
  snapshot.state.rot = SO3(Eigen::AngleAxisd(.015, V3D(1,2,3).normalized()));
  snapshot.state.vel = velocity + V3D(.3, -.2, .1);
  snapshot.state.offset_R_L_I = SO3(Eigen::AngleAxisd(.12, V3D::UnitY()));
  snapshot.state.offset_T_L_I = V3D(.15, -.03, .08);
  snapshot.covariance = FastLioFilter::cov::Identity() * 1e-5;
  snapshot.covariance.block<3,3>(0,0) *= 1000.;
  snapshot.covariance.block<3,3>(3,3) *= 100.;
  snapshot.covariance.block<3,3>(12,12) *= 100000.;
  FastLioFilter formal(snapshot.state, snapshot.covariance);
  RecoveryEstimatorContext c;
  CHECK(create_recovery_estimator(c, snapshot));
  double eps[23]; std::fill(std::begin(eps), std::end(eps), .001);
  c.filter->init_dyn_share(get_f, df_dx, df_dw, no_measurement, 4, eps);
  using Context = RecoveryDataContext<PointCloudXYZI>;
  std::deque<Context::ValidatedScan> scans;
  std::map<int64_t, Context::ImuPtr> samples;
  for (int64_t t=0; t<=1200000000; t+=5000000) {
    auto msg = std::make_shared<sensor_msgs::msg::Imu>(*imu_at(t));
    msg->angular_velocity.z = yaw_rate;
    samples.emplace(kEpochNs+t, msg);
  }
  for (int frame=1; frame<=12; ++frame) {
    auto scan = make_scan(frame, kEpochNs+(frame-1)*100000000LL, kEpochNs+frame*100000000LL);
    // Real timestamped rays acquired at scan end isolate fusion from the
    // already-tested deskew interpolation. Extrinsic is nonzero SE(3).
    const double t = frame*.1;
    const Eigen::Matrix3d R = Eigen::AngleAxisd(yaw_rate*t,V3D::UnitZ()).toRotationMatrix();
    for (int i=0;i<10;++i) for(int j=0;j<10;++j) for(int axis=0;axis<3;++axis) {
      V3D world; world(axis)=3.; world((axis+1)%3)=-1.+.22*i; world((axis+2)%3)=-1.+.22*j;
      V3D lidar = snapshot.state.offset_R_L_I.conjugate() *
          (R.transpose()*(world-velocity*t)-snapshot.state.offset_T_L_I);
      PointType point; point.x=lidar.x();point.y=lidar.y();point.z=lidar.z();point.curvature=100.;
      scan.scan.cloud->push_back(point);
    }
    scans.push_back(scan);
  }
  CHECK(initialize_recovery_timebase(c, scans, samples));
  RecoveryCorner map;
  PointVector map_points;
  for (int i=0;i<10;++i) for(int j=0;j<10;++j) for(int axis=0;axis<3;++axis) {
    V3D world; world(axis)=3.; world((axis+1)%3)=-1.+.22*i; world((axis+2)%3)=-1.+.22*j;
    PointType p; p.x=world.x();p.y=world.y();p.z=world.z();map_points.push_back(p);
  }
  auto tree = std::make_unique<KD_TREE<PointType>>();
  tree->Build(map_points);
  PointVector tree_before;
  tree->flatten(tree->Root_Node, tree_before, NOT_RECORD);
  lm::FittedNeighborPlaneQuery tree_query(lm::make_ikdtree_neighbor_callback(*tree));
  RecoveryObservationConfig config;
  RecoveryQualityWindow quality;
  RecoveryQualityConfig quality_config;
  bool approved = false;
  size_t accepted=0;
  for (int frame=1;frame<=12;++frame) {
    MeasureGroup measurement; uint64_t id=0;
    CHECK(get_next_recovery_measurement(c,scans,samples,measurement,id));
    CHECK(propagate_recovery_estimator(c,measurement).success);
    c.last_processed_frame_id=id; ++c.propagated_scans;
    CHECK(deskew_recovery_scan(c,measurement).lidar_usable);
    auto propagated=c.filter->get_x(); auto cov=c.filter->get_P();
    auto history=c.imu_process->propagation_context().history.nodes();
    const auto previous_lidar=c.last_lidar_update_ns;
    // Missing map / partial observability / posterior rejection all retain predict.
    map.empty = frame==4; map.degenerate = frame==5;
    auto reject_config=config;
    if(frame==6) reject_config.maximum_accel_bias_change=0.;
    const lm::PlaneQuery &query = (frame==4 || frame==5) ?
        static_cast<const lm::PlaneQuery &>(map) : static_cast<const lm::PlaneQuery &>(tree_query);
    auto status=update_recovery_observation(c,query,reject_config);
    if(frame==4 || frame==5 || frame==6) {
      CHECK(status == (frame==6 ? RecoveryObservationStatus::kPosteriorRejected : RecoveryObservationStatus::kMatchRejected));
      CHECK((c.filter->get_P()-cov).norm()==0.);
      Eigen::Matrix<double,23,1> delta; auto x=c.filter->get_x(); x.boxminus(delta,propagated);
      CHECK(delta.norm()<1e-14);
      CHECK(c.last_lidar_update_ns==previous_lidar);
      CHECK(c.imu_process->propagation_context().history.nodes().size()==history.size());
      CHECK((c.imu_process->propagation_context().history.nodes().back().position-history.back().position).norm()==0.);
      CHECK(c.speed_unverified);
    } else {
      if (status!=RecoveryObservationStatus::kApplied)
        throw std::runtime_error("fusion frame="+std::to_string(frame)+" status="+
          std::to_string(static_cast<int>(status))+" velocity="+std::to_string(velocity.norm())+
          " yaw_rate="+std::to_string(yaw_rate));
      ++accepted;
      CHECK(c.effective_observations>=250);
      CHECK(c.last_lidar_update_ns==measurement.lidar_end_time_ns);
      CHECK(c.last_accepted_scan_end_ns==measurement.lidar_end_time_ns);
      CHECK(c.last_accepted_scan_end_ns<=c.consumed_imu_time_ns);
      CHECK(c.valid_lidar_updates==accepted);
      if(accepted==1) CHECK(c.speed_unverified);
      CHECK((c.filter->get_x().pos-velocity*(frame*.1)).norm()<.02);
      CHECK(c.filter->get_x().rot.angularDistance(SO3(Eigen::AngleAxisd(yaw_rate*frame*.1,V3D::UnitZ())))<.015);
    }
    approved = quality.observe(c, status, ImuPropagationQuality::kNormal,
        c.source_generation, quality_config);
    if(frame<=10) CHECK(!approved);
    if(frame==4 || frame==5 || frame==6) CHECK(quality.frames==0);
    CHECK(update_recovery_observation(c,map)==RecoveryObservationStatus::kSkipped);
    CHECK(c.consumed_imu_time_ns==kEpochNs+frame*100000000LL);
    CHECK(c.imu_process->integration_end_time_ns()==c.consumed_imu_time_ns);
    CHECK(c.consumed_imu_time_ns-c.timebase_start_ns==frame*100000000LL);
    CHECK(validate_recovery_estimator(c));
    CHECK(c.filter->get_P().isApprox(c.filter->get_P().transpose(),1e-8));
    CHECK((formal.get_P()-snapshot.covariance).norm()==0.);
    CHECK((formal.get_x().vel-snapshot.state.vel).norm()==0.);
  }
  CHECK(map.queries>0);
  PointVector tree_after;
  tree->flatten(tree->Root_Node, tree_after, NOT_RECORD);
  CHECK(tree->size()==static_cast<int>(map_points.size()));
  CHECK(tree_before.size()==tree_after.size());
  for(size_t i=0;i<tree_before.size();++i) {
    CHECK(tree_before[i].x==tree_after[i].x);
    CHECK(tree_before[i].y==tree_after[i].y);
    CHECK(tree_before[i].z==tree_after[i].z);
  }
  CHECK((c.filter->get_x().vel-velocity).norm()<.06);
  CHECK((c.filter->get_P().block<3,3>(12,12).trace()<.02));
  CHECK((c.filter->get_P().block<3,3>(0,12).norm()>0.));
  CHECK(!c.speed_unverified);
  CHECK(approved);
  // Quality rejection: uncertain speed, degenerate geometry, invalid full P,
  // and a new discontinuity on the final acceptance frame.
  auto saved_quality = quality;
  quality.last_ns -= 100000000;
  c.speed_unverified = true;
  CHECK(!quality.observe(c, RecoveryObservationStatus::kApplied,
      ImuPropagationQuality::kNormal, c.source_generation, quality_config));
  c.speed_unverified = false;
  quality = saved_quality; quality.last_ns -= 100000000;
  double saved_ratio = c.geometry_ratio; c.geometry_ratio = 0.;
  CHECK(!quality.observe(c, RecoveryObservationStatus::kApplied,
      ImuPropagationQuality::kNormal, c.source_generation, quality_config));
  c.geometry_ratio = saved_ratio;
  auto valid_P = c.filter->get_P(); auto bad_P = valid_P; bad_P(22,22)=-1.;
  c.filter->change_P(bad_P);
  CHECK(!quality.observe(c, RecoveryObservationStatus::kApplied,
      ImuPropagationQuality::kNormal, c.source_generation, quality_config));
  c.filter->change_P(valid_P);
  quality = saved_quality; quality.last_ns -= 100000000;
  CHECK(!quality.observe(c, RecoveryObservationStatus::kApplied,
      ImuPropagationQuality::kNormal, c.source_generation+1, quality_config));

  auto formal_imu = std::make_shared<ImuProcess>();
  auto commit = make_recovery_commit_snapshot(c, *formal_imu);
  CHECK(commit.last_valid_lidar_ns == c.last_accepted_scan_end_ns);
  RecoveryCommitCursor committed;
  // LiDAR freshness is evaluated on the real accepted scan end, not on an
  // integration cursor that trivially equals the integration time.
  auto stale = commit;
  stale.last_valid_lidar_ns = commit.consumed_lidar_ns - 20000000LL;
  const char *stale_reason = nullptr;
  CHECK(!commit_recovery_snapshot(stale, c.source_generation, formal, formal_imu, committed,
      RecoveryCommitFailure::kNone, &stale_reason, 15000000LL));
  CHECK(stale_reason && std::string(stale_reason) == "LIDAR_OBSERVATION_STALE");
  auto future = commit;
  future.last_valid_lidar_ns = commit.consumed_lidar_ns + 1000000LL;
  const char *future_reason = nullptr;
  CHECK(!commit_recovery_snapshot(future, c.source_generation, formal, formal_imu, committed,
      RecoveryCommitFailure::kNone, &future_reason, 15000000LL));
  CHECK(future_reason && std::string(future_reason) == "LIDAR_OBSERVATION_IN_FUTURE");
  formal.init_dyn_share(get_f,df_dx,df_dw,no_measurement,4,eps);
  auto formal_before = formal.get_x(); auto P_before = formal.get_P();
  auto imu_before = formal_imu;
  for(auto failure : {RecoveryCommitFailure::kState, RecoveryCommitFailure::kCovariance,
                      RecoveryCommitFailure::kImu}) {
    CHECK(!commit_recovery_snapshot(commit, c.source_generation, formal, formal_imu, committed, failure));
    Eigen::Matrix<double,23,1> difference;
    auto x = formal.get_x(); x.boxminus(difference, formal_before);
    CHECK(difference.norm()==0.);
    CHECK((formal.get_P()-P_before).norm()==0.);
    CHECK(formal_imu == imu_before); // entire runtime incl. history/flags untouched
    CHECK(formal_imu->integration_end_time_ns()==0 && committed.lidar_ns==0);
    PointVector points; tree->flatten(tree->Root_Node, points, NOT_RECORD);
    CHECK(points.size()==tree_before.size());
    for(size_t i=0;i<points.size();++i)
      CHECK(points[i].x==tree_before[i].x && points[i].y==tree_before[i].y && points[i].z==tree_before[i].z);
  }
  CHECK(!commit_recovery_snapshot(commit, c.source_generation+1, formal, formal_imu, committed));
  auto bad_commit=commit; bad_commit.imu.propagation.boundary_time_ns--;
  CHECK(!commit_recovery_snapshot(bad_commit, c.source_generation, formal, formal_imu, committed));
  CHECK(formal_imu==imu_before && committed.lidar_ns==0);
  // Initialize the test formal callback once, before installation. The actual
  // production filter already has h_share_model installed and is never re-init'd.
  FastLioFilter running;
  running.init_dyn_share(get_f,df_dx,df_dw,no_measurement,4,eps);
  CHECK(commit_recovery_snapshot(commit, c.source_generation, running, formal_imu, committed));
  CHECK(!formal_imu->export_runtime().needs_initialization);
  CHECK(!commit_recovery_snapshot(commit, c.source_generation, running, formal_imu, committed));
  CHECK(formal_imu->integration_end_time_ns()==c.consumed_imu_time_ns);
  MeasureGroup next;
  next.lidar_beg_time_ns=committed.lidar_ns;
  next.lidar_end_time_ns=committed.lidar_ns+100000000;
  next.lidar.reset(new PointCloudXYZI());
  PointType point; point.x=2.;point.y=.1;point.z=1.;point.curvature=100.;next.lidar->push_back(point);
  for(int64_t t=1200000000;t<=1300000000;t+=5000000) {
    auto msg=std::make_shared<sensor_msgs::msg::Imu>(*imu_at(t)); msg->angular_velocity.z=yaw_rate;
    next.imu.push_back(msg);
  }
  PointCloudXYZI::Ptr out(new PointCloudXYZI());
  auto resumed=formal_imu->Process(next,running,out,true);
  CHECK(resumed.state_advanced && resumed.committed_time_ns==next.lidar_end_time_ns);
  CHECK(resumed.result!=ImuProcessResult::kInitializing);
  auto resumed_P=running.get_P();
  CHECK(!formal_imu->Process(next,running,out,true).state_advanced);
  CHECK((running.get_P()-resumed_P).norm()==0.);
  // A second recovery transaction following rollback and resumed operation.
  auto second=commit; second.generation++;
  second.imu=formal_imu->export_runtime(); second.state=running.get_x();second.covariance=running.get_P();
  second.consumed_lidar_ns=second.last_valid_lidar_ns=next.lidar_end_time_ns;
  second.consumed_frame++;
  CHECK(!commit_recovery_snapshot(second,second.generation,running,formal_imu,committed,RecoveryCommitFailure::kImu));
  CHECK(committed.lidar_ns==commit.consumed_lidar_ns);
  CHECK(commit_recovery_snapshot(second,second.generation,running,formal_imu,committed));
  // A fresh IMU gap after actual fusion leaves both distinct cursors intact.
  auto before=c.filter->get_P(); const auto cursor=c.consumed_imu_time_ns;
  MeasureGroup gap; gap.lidar_beg_time_ns=cursor;gap.lidar_end_time_ns=cursor+200000000;
  gap.lidar.reset(new PointCloudXYZI());gap.imu.push_back(samples.rbegin()->second);
  gap.imu.push_back(imu_at(1400000000));
  CHECK(!propagate_recovery_estimator(c,gap).success);
  CHECK(c.consumed_imu_time_ns==cursor && c.last_lidar_update_ns==cursor);
  CHECK((c.filter->get_P()-before).norm()==0.);
}
}

void propagation_failure_classification() {
  ImuPropagationResult result;
  result.success = false;
  result.status = ImuTimingStatus::kWaitForImu;
  CHECK(classify_recovery_propagation(result) == RecoveryPropagationFailure::kWaitForData);
  result.status = ImuTimingStatus::kInvalidLidar;
  CHECK(classify_recovery_propagation(result) == RecoveryPropagationFailure::kConsumeScan);
  result.status = ImuTimingStatus::kInvalidImuSequence;
  CHECK(classify_recovery_propagation(result) == RecoveryPropagationFailure::kConsumeScan);
  result.status = ImuTimingStatus::kNormal;  // reached_target=false / history staging
  CHECK(classify_recovery_propagation(result) == RecoveryPropagationFailure::kConsumeScan);
  result.status = ImuTimingStatus::kTimeDiscontinuity;
  CHECK(classify_recovery_propagation(result) == RecoveryPropagationFailure::kResetCandidate);
  result.status = ImuTimingStatus::kClockReset;
  CHECK(classify_recovery_propagation(result) == RecoveryPropagationFailure::kResetCandidate);
  result.status = ImuTimingStatus::kMissingLeftCoverage;
  CHECK(classify_recovery_propagation(result) == RecoveryPropagationFailure::kResetCandidate);
  result.status = ImuTimingStatus::kNormal;
  result.numerical_failure = true;
  CHECK(classify_recovery_propagation(result) == RecoveryPropagationFailure::kResetCandidate);
  result.numerical_failure = false;
  result.success = true;
  CHECK(classify_recovery_propagation(result) == RecoveryPropagationFailure::kSuccess);
}

int main() {
  propagation_failure_classification();
  fusion_sequence(V3D::Zero(), 0.);
  fusion_sequence(V3D(.4,-.1,.05), 0.);
  fusion_sequence(V3D(.4,-.1,.05), .3);
  LastValidEstimatorSnapshot prior;
  prior.valid = true;
  prior.lidar_constrained = true;
  prior.state = state_ikfom();
  prior.state.pos = V3D(1.0, -2.0, 0.5);
  prior.covariance = FastLioFilter::cov::Identity();
  prior.integration_end_ns = kEpochNs - 1000000000LL;  // Never bridged to new timebase.

  FastLioFilter formal(prior.state, prior.covariance);
  RecoveryEstimatorContext candidate;
  CHECK(create_recovery_estimator(candidate, prior));
  CHECK(candidate.filter.get() != &formal);
  double eps[23];
  std::fill(std::begin(eps), std::end(eps), 0.001);
  candidate.filter->init_dyn_share(get_f, df_dx, df_dw, no_measurement, 4, eps);
  RecoveryPriorConfig config;
  CHECK(initialize_recovery_prior(candidate, prior, config));

  const V3D formal_position = formal.get_x().pos;
  auto formal_covariance = formal.get_P();
  auto changed_state = candidate.filter->get_x();
  changed_state.pos.x() += 10.0;
  candidate.filter->change_x(changed_state);
  auto changed_covariance = candidate.filter->get_P();
  changed_covariance(0, 0) += 7.0;
  candidate.filter->change_P(changed_covariance);
  CHECK((formal.get_x().pos - formal_position).norm() == 0.0);
  CHECK((formal.get_P() - formal_covariance).norm() == 0.0);
  candidate.filter->change_x(prior.state);
  candidate.filter->change_P(prior.covariance);

  using Context = RecoveryDataContext<PointCloudXYZI>;
  std::deque<Context::ValidatedScan> scans;
  std::map<int64_t, Context::ImuPtr> imu_samples;
  for (int64_t t = 100000000LL; t <= 400000000LL; t += 5000000LL)
    imu_samples.emplace(kEpochNs + t, imu_at(t));
  for (uint64_t id = 1; id <= 3; ++id) {
    RecoveryDataContext<PointCloudXYZI>::ValidatedScan entry;
    entry.scan.frame_id = id;
    entry.scan.begin_ns = kEpochNs + static_cast<int64_t>(id) * 100000000LL;
    entry.scan.end_ns = entry.scan.begin_ns + 100000000LL;
    entry.scan.cloud.reset(new PointCloudXYZI());
    entry.imu.reserve(21);
    for (auto it = imu_samples.lower_bound(entry.scan.begin_ns); it != imu_samples.end() &&
         it->first <= entry.scan.end_ns; ++it) entry.imu.push_back(it->second);
    scans.push_back(std::move(entry));
  }
  CHECK(initialize_recovery_timebase(candidate, scans, imu_samples));
  CHECK(candidate.timebase_start_ns == kEpochNs + 100000000LL);
  CHECK(candidate.timebase_start_ns > prior.integration_end_ns);
  CHECK(candidate.consumed_imu_time_ns == candidate.timebase_start_ns);
  candidate.source_generation = 3;

  int propagated = 0;
  uint64_t last_frame = 0;
  for (const auto &entry : scans) {
    MeasureGroup measurement;
    uint64_t frame_id = 0;
    CHECK(get_next_recovery_measurement(candidate, scans, imu_samples, measurement, frame_id));
    CHECK(frame_id > last_frame);
    const auto result = propagate_recovery_estimator(candidate, measurement);
    if (!result.success) throw std::runtime_error("candidate propagation status=" +
        std::to_string(static_cast<int>(result.status)) + " numerical_failure=" +
        std::to_string(result.numerical_failure) + " context=" +
        std::to_string(candidate.imu_process->integration_end_time_ns()) + " first=" +
        std::to_string(imu_stamp_ns(measurement.imu.front())) + " last=" +
        std::to_string(imu_stamp_ns(measurement.imu.back())));
    CHECK(result.committed_time_ns == entry.scan.end_ns);
    candidate.last_processed_frame_id = frame_id;
    ++candidate.propagated_scans;
    deskew_recovery_scan(candidate, measurement);  // May be unusable; propagation remains committed.
    CHECK(candidate.consumed_imu_time_ns == entry.scan.end_ns);
    CHECK(validate_recovery_estimator(candidate));
    last_frame = frame_id;
    ++propagated;
  }
  CHECK(propagated == 3);
  CHECK(candidate.propagated_scans == 3);
  CHECK(candidate.imu_process->integration_end_time_ns() == scans.back().scan.end_ns);

  auto discontinuous_imu = imu_at(500000000LL);
  imu_samples.emplace(kEpochNs + 500000000LL, discontinuous_imu);  // 100 ms real gap.
  Context::ValidatedScan overlap;
  overlap.scan.frame_id = 4;
  overlap.scan.begin_ns = kEpochNs + 390000000LL;
  overlap.scan.end_ns = kEpochNs + 400000000LL;
  overlap.scan.cloud.reset(new PointCloudXYZI());
  scans.push_back(overlap);
  Context::ValidatedScan discontinuous_scan;
  discontinuous_scan.scan.frame_id = 5;
  discontinuous_scan.scan.begin_ns = kEpochNs + 400000000LL;
  discontinuous_scan.scan.end_ns = kEpochNs + 500000000LL;
  discontinuous_scan.scan.cloud.reset(new PointCloudXYZI());
  scans.push_back(discontinuous_scan);
  const auto before_gap_state = candidate.filter->get_x();
  const auto before_gap_cov = candidate.filter->get_P();
  const int64_t before_gap_end = candidate.consumed_imu_time_ns;
  const size_t before_overlap_scan_count = candidate.propagated_scans;
  MeasureGroup discontinuous_measurement;
  uint64_t discontinuous_frame_id = 0;
  CHECK(get_next_recovery_measurement(candidate, scans, imu_samples,
      discontinuous_measurement, discontinuous_frame_id));
  CHECK(discontinuous_frame_id == 5 && candidate.last_processed_frame_id == 4);
  CHECK(candidate.consumed_imu_time_ns == before_gap_end);
  CHECK(candidate.imu_process->integration_end_time_ns() == before_gap_end);
  CHECK(candidate.propagated_scans == before_overlap_scan_count);
  CHECK((candidate.filter->get_x().pos - before_gap_state.pos).norm() == 0.0);
  CHECK((candidate.filter->get_P() - before_gap_cov).norm() == 0.0);
  const auto discontinuity = propagate_recovery_estimator(candidate, discontinuous_measurement);
  CHECK(!discontinuity.success);
  CHECK(discontinuity.status == ImuTimingStatus::kTimeDiscontinuity);
  CHECK(candidate.consumed_imu_time_ns == before_gap_end);
  CHECK((candidate.filter->get_x().pos - before_gap_state.pos).norm() == 0.0);
  CHECK((candidate.filter->get_P() - before_gap_cov).norm() == 0.0);

  // Exercise distinct true-sample coverage, integration, and LiDAR intervals.
  // Scan 1 ends between 200 ms and 205 ms. Scan 2 must retain 200 ms as the
  // interpolation's real left endpoint, while predict starts at 202.5 ms.
  RecoveryEstimatorContext boundary_candidate;
  CHECK(create_recovery_estimator(boundary_candidate, prior));
  boundary_candidate.filter->init_dyn_share(get_f, df_dx, df_dw, no_measurement, 4, eps);
  CHECK(initialize_recovery_prior(boundary_candidate, prior, config));
  auto boundary_imu = imu_samples;
  boundary_imu.emplace(kEpochNs + 95000000LL, imu_at(95000000LL));
  std::deque<Context::ValidatedScan> boundary_scans;
  boundary_scans.push_back(make_scan(1, kEpochNs + 100000000LL,
      kEpochNs + 202500000LL));
  boundary_scans.push_back(make_scan(2, kEpochNs + 202500000LL,
      kEpochNs + 302500000LL));
  boundary_scans.push_back(make_scan(3, kEpochNs + 302500000LL,
      kEpochNs + 500000000LL));
  CHECK(initialize_recovery_timebase(boundary_candidate, boundary_scans, boundary_imu));
  CHECK(boundary_candidate.timebase_start_ns == kEpochNs + 100000000LL);
  CHECK(boundary_candidate.imu_process->propagation_context().history.nodes().front().time_ns ==
      boundary_candidate.timebase_start_ns);

  MeasureGroup first_boundary_measurement;
  uint64_t boundary_frame = 0;
  CHECK(get_next_recovery_measurement(boundary_candidate, boundary_scans,
      boundary_imu, first_boundary_measurement, boundary_frame));
  CHECK(boundary_frame == 1);
  CHECK(first_boundary_measurement.lidar_beg_time_ns == kEpochNs + 100000000LL);
  CHECK(first_boundary_measurement.lidar_end_time_ns == kEpochNs + 202500000LL);
  CHECK(imu_stamp_ns(first_boundary_measurement.imu.front()) == kEpochNs + 100000000LL);
  CHECK(imu_stamp_ns(first_boundary_measurement.imu.back()) == kEpochNs + 205000000LL);
  const auto first_boundary = propagate_recovery_estimator(
      boundary_candidate, first_boundary_measurement);
  CHECK(first_boundary.success);
  CHECK(first_boundary.committed_time_ns == kEpochNs + 202500000LL);
  CHECK(boundary_candidate.consumed_imu_time_ns == first_boundary.committed_time_ns);
  const auto &first_nodes = boundary_candidate.imu_process->propagation_context().history.nodes();
  CHECK(first_nodes.front().time_ns == kEpochNs + 100000000LL);
  CHECK(first_nodes.back().time_ns == kEpochNs + 202500000LL);
  int64_t first_integrated_ns = 0;
  for (size_t i = 1; i < first_nodes.size(); ++i)
    first_integrated_ns += first_nodes[i].time_ns - first_nodes[i - 1].time_ns;
  CHECK(first_integrated_ns == 102500000LL);
  const auto first_state = boundary_candidate.filter->get_x();
  const auto first_cov = boundary_candidate.filter->get_P();
  CHECK((first_state.pos - prior.state.pos).norm() > 0.0 ||
      (first_state.vel - prior.state.vel).norm() > 0.0);
  CHECK((first_cov - prior.covariance).norm() > 0.0);
  boundary_candidate.last_processed_frame_id = boundary_frame;
  ++boundary_candidate.propagated_scans;
  const auto first_deskew = deskew_recovery_scan(boundary_candidate,
      first_boundary_measurement);
  CHECK(!first_deskew.lidar_usable);  // Empty/rejected radar; IMU result remains committed.
  CHECK(boundary_candidate.consumed_imu_time_ns == first_boundary.committed_time_ns);

  MeasureGroup second_boundary_measurement;
  CHECK(get_next_recovery_measurement(boundary_candidate, boundary_scans,
      boundary_imu, second_boundary_measurement, boundary_frame));
  CHECK(boundary_frame == 2);
  CHECK(second_boundary_measurement.lidar_beg_time_ns == kEpochNs + 202500000LL);
  CHECK(second_boundary_measurement.lidar_end_time_ns == kEpochNs + 302500000LL);
  CHECK(imu_stamp_ns(second_boundary_measurement.imu.front()) == kEpochNs + 200000000LL);
  CHECK(imu_stamp_ns(second_boundary_measurement.imu[1]) == kEpochNs + 205000000LL);
  const auto pre_second_nodes = boundary_candidate.imu_process->propagation_context().history.nodes();
  const int64_t actual_predict_start_ns = pre_second_nodes.back().time_ns;
  const auto second_boundary = propagate_recovery_estimator(
      boundary_candidate, second_boundary_measurement);
  CHECK(second_boundary.success);
  CHECK(actual_predict_start_ns == kEpochNs + 202500000LL);
  CHECK(second_boundary.committed_time_ns == kEpochNs + 302500000LL);
  const auto &second_nodes = boundary_candidate.imu_process->propagation_context().history.nodes();
  int64_t second_integrated_ns = 0;
  for (size_t i = pre_second_nodes.size() - 1; i + 1 < second_nodes.size(); ++i) {
    CHECK(second_nodes[i + 1].time_ns > actual_predict_start_ns);
    second_integrated_ns += second_nodes[i + 1].time_ns - second_nodes[i].time_ns;
  }
  CHECK(second_integrated_ns == 100000000LL);
  CHECK(second_boundary.committed_time_ns - actual_predict_start_ns == second_integrated_ns);
  CHECK(boundary_candidate.consumed_imu_time_ns == second_boundary.committed_time_ns);
  const auto second_state = boundary_candidate.filter->get_x();
  const auto second_cov = boundary_candidate.filter->get_P();
  CHECK((second_state.pos - first_state.pos).norm() > 0.0 ||
      (second_state.vel - first_state.vel).norm() > 0.0);
  CHECK((second_cov - first_cov).norm() > 0.0);
  boundary_candidate.last_processed_frame_id = boundary_frame;
  ++boundary_candidate.propagated_scans;
  const auto second_deskew = deskew_recovery_scan(boundary_candidate,
      second_boundary_measurement);
  CHECK(!second_deskew.lidar_usable);
  CHECK(boundary_candidate.imu_process->integration_end_time_ns() ==
      boundary_candidate.consumed_imu_time_ns);

  // Failed candidate propagation is transactional: no state, covariance,
  // integration cursor, consumed-IMU cursor, or frame cursor may advance.
  MeasureGroup failed_candidate_measurement;
  CHECK(get_next_recovery_measurement(boundary_candidate, boundary_scans,
      boundary_imu, failed_candidate_measurement, boundary_frame));
  CHECK(boundary_frame == 3);
  const auto failure_state = boundary_candidate.filter->get_x();
  const auto failure_cov = boundary_candidate.filter->get_P();
  const int64_t failure_integration_end =
      boundary_candidate.imu_process->integration_end_time_ns();
  const int64_t failure_consumed = boundary_candidate.consumed_imu_time_ns;
  const uint64_t failure_frame_cursor = boundary_candidate.last_processed_frame_id;
  const auto failed_candidate = propagate_recovery_estimator(
      boundary_candidate, failed_candidate_measurement);
  CHECK(!failed_candidate.success);
  CHECK(failed_candidate.status == ImuTimingStatus::kTimeDiscontinuity);
  CHECK(boundary_candidate.imu_process->integration_end_time_ns() == failure_integration_end);
  CHECK(boundary_candidate.consumed_imu_time_ns == failure_consumed);
  CHECK(boundary_candidate.last_processed_frame_id == failure_frame_cursor);
  CHECK((boundary_candidate.filter->get_x().pos - failure_state.pos).norm() == 0.0);
  CHECK((boundary_candidate.filter->get_x().vel - failure_state.vel).norm() == 0.0);
  CHECK((boundary_candidate.filter->get_x().rot.angularDistance(failure_state.rot)) == 0.0);
  CHECK((boundary_candidate.filter->get_P() - failure_cov).norm() == 0.0);
  destroy_recovery_estimator(boundary_candidate);

  const auto formal_before_destroy = formal.get_x();
  const auto formal_cov_before_destroy = formal.get_P();
  destroy_recovery_estimator(candidate);
  CHECK(!candidate.initialized && !candidate.filter && !candidate.imu_process);
  CHECK((formal.get_x().pos - formal_before_destroy.pos).norm() == 0.0);
  CHECK((formal.get_P() - formal_cov_before_destroy).norm() == 0.0);
  return 0;
}
