#include "imu_trajectory_history.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void check(bool ok, int line) {
  if (!ok) throw std::runtime_error("imu trajectory history test failed at line " + std::to_string(line));
}
#define CHECK(x) check((x), __LINE__)

ImuTrajectoryHistory::Node node(int64_t t, double x = 0.0) {
  ImuTrajectoryHistory::Node n;
  n.time_ns = t;
  n.position = Eigen::Vector3d(x, 0, 0);
  n.velocity = Eigen::Vector3d::UnitX();
  return n;
}
bool same(const ImuTrajectoryHistory::NodeDeque &a, const ImuTrajectoryHistory::NodeDeque &b) {
  if (a.size() != b.size()) return false;
  for (size_t i=0; i<a.size(); ++i) {
    if (a[i].time_ns != b[i].time_ns || (a[i].position-b[i].position).norm() != 0 ||
        (a[i].velocity-b[i].velocity).norm() != 0 ||
        a[i].rotation.angularDistance(b[i].rotation) != 0) return false;
  }
  return true;
}
}

int main() {
  using History = ImuTrajectoryHistory;
  History h;
  h.set_limits(0.5, 256);
  for (int i=0; i<=100; ++i) CHECK(h.append(node(1000000000LL+i*5000000LL, i*0.005)));
  History::Node q;
  int64_t start=0;
  CHECK(h.query_begin_ns(start) && start==1000000000LL);
  CHECK(h.query(start, q));                         // normal window and cutoff
  CHECK(!h.query(start-1, q));                     // cutoff boundary
  CHECK(h.query(h.end_ns(), q));                   // final node
  CHECK(!h.query(h.end_ns()+1, q));                // no extrapolation
  CHECK(h.query(start+2500000, q));                // 200 Hz interpolation
  CHECK(std::abs(q.position.x()-0.0025)<1e-9);

  History gap; gap.set_limits(1.0, 8);
  CHECK(gap.append(node(0))); CHECK(gap.append(node(100000000)));
  History::QueryFailure reason{};
  CHECK(!gap.query(50000000, q, &reason));
  CHECK(reason==History::QueryFailure::kInterpolationGap);

  // Hermite position is p(u)=3u^2-2u^3; velocity is its exact derivative.
  History hermite; hermite.set_limits(2.0, 8, 1.1);
  auto a=node(0,0); a.velocity.setZero();
  auto b=node(1000000000LL,1); b.velocity.setZero();
  CHECK(hermite.append(a)); CHECK(hermite.append(b));
  CHECK(hermite.query(0,q) && (q.position-a.position).norm()==0 && (q.velocity-a.velocity).norm()==0);
  CHECK(hermite.query(500000000,q));
  CHECK(std::abs(q.position.x()-0.5)<1e-12 && std::abs(q.velocity.x()-1.5)<1e-12);
  CHECK(q.position.allFinite() && q.velocity.allFinite() && q.acceleration_world.allFinite());
  CHECK(hermite.query(1000000000LL,q) && (q.velocity-b.velocity).norm()==0);

  // Posterior pose and velocity land exactly at the endpoint; correction is smooth.
  History aligned; aligned.set_limits(1.0, 256);
  for (int i=0;i<=100;++i) {
    auto n=node(2000000000LL+i*5000000LL, i*0.005);
    n.velocity=Eigen::Vector3d(1,0.02*i,0);
    n.rotation=Eigen::Quaterniond(Eigen::AngleAxisd(i*0.0005,Eigen::Vector3d::UnitZ()));
    CHECK(aligned.append(n));
  }
  const auto before_end=aligned.nodes().back();
  const Eigen::Quaterniond dq(Eigen::AngleAxisd(0.03,Eigen::Vector3d::UnitZ()));
  const Eigen::Vector3d pp=dq*before_end.position+Eigen::Vector3d(0.02,-0.01,0);
  const Eigen::Vector3d pv=dq*before_end.velocity+Eigen::Vector3d(0.1,-0.05,0);
  CHECK(aligned.align_endpoint(dq*before_end.rotation,pp,pv));
  const auto &end=aligned.nodes().back();
  CHECK((end.position-pp).norm()<1e-9 && end.rotation.angularDistance(dq*before_end.rotation)<1e-9);
  CHECK((end.velocity-pv).norm()<1e-9);
  for (const auto &n: aligned.nodes()) CHECK(n.position.allFinite() && n.velocity.allFinite());
  const auto snapshot=aligned.nodes();
  CHECK(!aligned.align_endpoint(end.rotation,end.position,end.velocity+Eigen::Vector3d(10,0,0)));
  CHECK(same(snapshot,aligned.nodes()));

  // Batch rollback, duplicate replacement, reverse timestamp rejection.
  History batch; batch.set_limits(1.0,16);
  CHECK(batch.append(node(0,1))); CHECK(batch.append(node(10000000,2)));
  const auto batch_snapshot=batch.nodes();
  History::NodeDeque invalid_batch{node(20000000,3),node(30000000,4)};
  invalid_batch[1].position.x()=std::numeric_limits<double>::quiet_NaN();
  CHECK(!batch.append_batch(invalid_batch) && same(batch_snapshot,batch.nodes()));
  History::NodeDeque duplicates{node(10000000,5),node(10000000,6),node(20000000,7)};
  CHECK(batch.append_batch(duplicates));
  CHECK(batch.nodes().size()==3 && batch.nodes()[1].position.x()==6);
  const auto dup_snapshot=batch.nodes();
  CHECK(batch.append(node(19999999,9))==false && same(dup_snapshot,batch.nodes()));
  CHECK(batch.append(node(20000000,8)) && batch.nodes().back().position.x()==8);

  // Max-node and duration pruning; query start reflects what is really retained.
  History bounded; bounded.set_limits(0.5,3);
  for(int i=0;i<10;++i) CHECK(bounded.append(node(i*100000000LL)));
  CHECK(bounded.size()==3);
  CHECK(bounded.query_begin_ns(start) && start==700000000LL);
  History aged; aged.set_limits(0.5,100);
  for(int i=0;i<=10;++i) CHECK(aged.append(node(i*100000000LL)));
  CHECK(aged.size()<=7 && aged.nodes().front().time_ns<500000000LL);
  CHECK(aged.query(500000000LL,q));
  CHECK(!aged.query(499999999LL,q));

  // Invalid numeric states and unsafe limits are rejected without mutation.
  auto bad=node(0); bad.position.x()=std::numeric_limits<double>::infinity();
  CHECK(!batch.append(bad));
  bad=node(0); bad.rotation.coeffs().setZero(); CHECK(!batch.append(bad));
  bad=node(0); bad.velocity.y()=std::numeric_limits<double>::quiet_NaN(); CHECK(!batch.append(bad));
  for(double seconds: {std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity(),
                       std::numeric_limits<double>::max(),0.0}) {
    bool threw=false; try { batch.set_limits(seconds,8); } catch(const std::invalid_argument&) { threw=true; }
    CHECK(threw);
  }
  bool threw=false; try { batch.set_limits(0.5,1); } catch(const std::invalid_argument&) { threw=true; }
  CHECK(threw);
  threw=false; try { batch.set_limits(0.5,8,std::numeric_limits<double>::infinity()); }
  catch(const std::invalid_argument&) { threw=true; }
  CHECK(threw);

  History stress; stress.set_limits(0.5,128);
  for(int i=0;i<10000;++i) {
    auto n=node(i*5000000LL, i*0.005);
    CHECK(stress.append(n)); CHECK(stress.size()<=128);
  }
  CHECK(stress.size()==102); // 100 samples in the 0.5 s window plus one pre-cutoff bracket.
  std::cout << "imu_trajectory_history: all cases passed\n";
}
