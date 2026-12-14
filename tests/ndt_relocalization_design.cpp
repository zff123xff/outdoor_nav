// Standalone experiment using the production PCL template and audited read-only probes.
#include <pcl/registration/ndt.h>
#include <pcl/filters/voxel_grid.h>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <random>
#include <tuple>

using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;
using Ndt = pcl::NormalDistributionsTransform<Point, Point>;
using Matrix = Eigen::Matrix4f;
constexpr double pi = 3.141592653589793;

Matrix pose(float x, float y, float yaw) {
  Eigen::Affine3f tf = Eigen::Translation3f(x, y, 0) *
      Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ());
  return tf.matrix();
}

Cloud::Ptr filter(const Cloud::Ptr &cloud) {
  auto result = pcl::make_shared<Cloud>();
  pcl::VoxelGrid<Point> voxel;
  voxel.setLeafSize(.1f, .1f, .1f);
  voxel.setInputCloud(cloud);
  voxel.filter(*result);
  return result;
}

struct Match {
  Matrix result = Matrix::Identity();
  double fitness, support;
  bool converged;
  int iterations, exit;
};

double angle(const Matrix &m) {
  return Eigen::AngleAxisf(m.block<3,3>(0,0)).angle();
}

bool in_range(const Matrix &m) {
  return m.block<2,1>(0,3).norm() <= 2 &&
      std::abs(std::atan2(m(1,0), m(0,0))) <= 15*pi/180;
}

int main() {
  std::mt19937 random(281);
  std::uniform_real_distribution<float> unit(-1, 1);
  std::cout << "case,scene,variant,tx,yaw_deg,accepted,correct,error_m,error_deg,calls,iterations,final_iterations,exit,fitness,support,ms,grid_best_outside,eligible_alternative\n";
  for (int trial=0; trial<24; ++trial) {
    const int scene = trial/6;
    auto local = pcl::make_shared<Cloud>();
    for (int i=0; i<700; ++i) {
      float x = unit(random)*3, y = unit(random)*2, z = unit(random);
      if (scene == 1) { y = (i%2 ? 1.2f : -1.2f) + y*.02f; x *= 1.5f; }
      else if (i%3 == 0) x = 1.5f + x*.015f;
      else if (i%3 == 1) y = -1 + y*.02f;
      else z = z*.02f;
      local->push_back(Point(x,y,z,1));
    }
    auto target = pcl::make_shared<Cloud>(*local);
    if (scene == 2) {
      // Repeated geometry with a competing solution still inside the click gate.
      for (const auto &p : *local) target->push_back(Point(p.x+1.4f,p.y,p.z,1));
    }
    const float tx = .08f + .24f*(trial%6), yaw = (.8f+1.8f*(trial%6))*pi/180;
    const Matrix truth = pose(tx,-tx*.35f,yaw);
    auto source = pcl::make_shared<Cloud>();
    pcl::transformPointCloud(*local,*source,truth.inverse().eval());
    for (auto &p : *source) {
      p.x += unit(random)*.012f + (scene == 3 ? 14.f : 0.f);
      p.y += unit(random)*.012f;
      p.z += unit(random)*.012f;
    }
    source = filter(source);
    target = filter(target);

    for (int variant=0; variant<5; ++variant) {
      Ndt ndt;
      ndt.setResolution(1);
      ndt.setStepSize(.1);
      ndt.setTransformationEpsilon(variant == 0 ? .01 : .0001);
      if (variant >= 2) ndt.setTransformationRotationEpsilon(std::cos(.5*pi/180));
      ndt.setMaximumIterations(35);
      ndt.setInputSource(source);
      const auto start = std::chrono::steady_clock::now();
      ndt.setInputTarget(target);
      auto tree = ndt.getSearchMethodTarget();
      tree->setInputCloud(target);
      ndt.setSearchMethodTarget(tree,true);
      int calls=0, iterations=0;
      auto align = [&](const Matrix &guess, bool always_score) {
        Cloud aligned;
        ndt_probe::sample = {};
        ndt.align(aligned,guess);
        const auto &probe = ndt_probe::sample;
        ++calls;
        iterations += ndt.getFinalNumIteration();
        return Match{ndt.getFinalTransformation(),
                     always_score || ndt.hasConverged() ? ndt.getFitnessScore() : INFINITY,
                     probe.count ? double(probe.rows[probe.count-1].supported)/source->size() : 0,
                     ndt.hasConverged(),ndt.getFinalNumIteration(),probe.exit};
      };
      auto legacy_quality = [](const Match &m, const Matrix &guess) {
        Matrix delta = guess.inverse()*m.result;
        return m.converged && m.fitness <= 2 && delta.block<3,1>(0,3).norm() <= 2 &&
            angle(delta) <= .6;
      };
      bool accepted=false, outside=false, alternative=false;
      Match final{};
      if (variant < 3) {
        Match best{};
        best.fitness=1e9;
        for (int x=-2; x<=2; ++x) for (int y=-2; y<=2; ++y) for (int a=-1; a<=1; ++a) {
          const auto guess=pose(x,y,a*15*pi/180);
          const auto m=align(guess,false);
          alternative |= legacy_quality(m,guess) && in_range(m.result);
          if (m.converged && m.fitness < best.fitness) best=m;
        }
        outside=best.fitness<=2 && !in_range(best.result);
        const Matrix guess=best.fitness<=2 && !outside ? best.result : Matrix::Identity();
        final=align(guess,true);
        accepted=legacy_quality(final,guess) && in_range(final.result);
      } else {
        // Experimental gates, deliberately fixed across these synthetic cases.
        std::vector<std::tuple<float,float,float>> offsets{{0,0,0}};
        for (float x : {-.5f,0.f,.5f}) for (float y : {-.5f,0.f,.5f})
          for (float a : {-5.f,0.f,5.f})
            if (x || y || a) offsets.emplace_back(x,y,a);
        if (variant == 3) std::stable_sort(offsets.begin()+1, offsets.end(), [](auto l, auto r) {
          auto cost=[](auto p){auto [x,y,a]=p; return x*x+y*y+a*a/100;};
          return cost(l)<cost(r);
        });
        for (int x=-2; x<=2; ++x) for (int y=-2; y<=2; ++y) for (int a=-1; a<=1; ++a)
          if (x || y || a) offsets.emplace_back(x,y,a*15);
        final.fitness=INFINITY;
        std::vector<Match> eligible;
        for (auto [x,y,a]:offsets) {
          const auto guess=pose(x,y,a*pi/180);
          const auto m=align(guess,true);
          if (!legacy_quality(m,guess) || !in_range(m.result) || m.support < .7 ||
              m.fitness > .025 || m.exit == ndt_probe::Sample::limit ||
              m.exit == ndt_probe::Sample::limit_and_step || m.exit == ndt_probe::Sample::unknown)
            continue;
          eligible.push_back(m);
          if (m.fitness < final.fitness) final=m;
          if (variant==3 && calls==1 && m.fitness < .003) break;
        }
        accepted=std::isfinite(final.fitness);
        if (accepted) for (const auto &m:eligible) {
          if ((m.result.block<3,1>(0,3)-final.result.block<3,1>(0,3)).norm()>.4 &&
              m.fitness-final.fitness < .003) accepted=false;
        }
      }
      const auto ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
      Matrix error=truth.inverse()*final.result;
      double em=error.block<3,1>(0,3).norm(), ea=angle(error)*180/pi;
      bool correct=scene!=3 && em<=.20 && ea<=3;
      std::cout<<trial<<','<<scene<<','<<variant<<','<<tx<<','<<yaw*180/pi<<','<<accepted<<','
               <<correct<<','<<em<<','<<ea<<','<<calls<<','<<iterations<<','<<final.iterations<<','
               <<final.exit<<','<<final.fitness<<','<<final.support<<','<<ms<<','<<outside<<','<<alternative<<'\n';
    }
  }
}
