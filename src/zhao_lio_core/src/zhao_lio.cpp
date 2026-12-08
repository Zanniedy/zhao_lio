#include "zhao_lio/zhao_lio.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include <Eigen/Geometry>

#include "zhao_lio/events.h"
#include "zhao_lio/preprocess.h"

namespace zhao_lio {

using Clock = std::chrono::steady_clock;

ZhaoLio::ZhaoLio(const Params& p)
    : p_(p),
      kf_(make_eskf_options(p)),
      map_(std::make_unique<OctVoxMap>(p.map_resolution, p.map_capacity)),
      strategy_(make_strategy(p)),
      ds_(p.downsample_size > 0 ? p.downsample_size : 1.0f) {
  if (p.num_threads > 0) {
    tbb_limit_ = std::make_unique<tbb::global_control>(tbb::global_control::max_allowed_parallelism, p.num_threads);
  }
}


//重置
void ZhaoLio::reset() {
  ++session_;
  status_ = Status::kWaitImuInit;
  map_->clear();
  map_frames_ = 0;
  init_imus_.clear();
  kf_ = Eskf30(make_eskf_options(p_));
}

void ZhaoLio::compensate_imus(const std::vector<ImuSample>& raw, const Eigen::Vector3d& bg_body) {
  if (!p_.imu_lever_arm_en) {
    comp_imus_ = raw;
    return;
  }
  comp_imus_.resize(raw.size());
  for (size_t i = 0; i < raw.size(); ++i) {
    comp_imus_[i] = p_.compensate_imu_to_body(raw[i], bg_body);
  }
}

void ZhaoLio::clamp_biases() {
  if (p_.max_bg > 0.0) {
    for (int i = 0; i < 3; ++i) kf_.x.bg[i] = std::clamp(kf_.x.bg[i], -p_.max_bg, p_.max_bg);
  }
  if (p_.max_ba > 0.0) {
    for (int i = 0; i < 3; ++i) kf_.x.ba[i] = std::clamp(kf_.x.ba[i], -p_.max_ba, p_.max_ba);
  }
}

// 静态/动态统一 IMU 初始化：
// - 静态模式 (dynamic_init_en=false)：平均角速度作 bg；若配置 static_init_max_gyro>0 且角速度超限，滑窗等待静止
// - 动态模式 (dynamic_init_en=true)：使用已知先验 init_bg（不把真实旋转扣成 bg），
//   先扣除偏心向心加速度 ω×(ω×r) 再对齐重力，确保旋转上电也能平稳收敛。
bool ZhaoLio::init_from_imu() {
  const Eigen::Vector3d bg_prior = p_.imu_lever_arm_en ? (p_.imu_in_body_R * p_.init_bg) : p_.init_bg;
  Eigen::Vector3d mg = Eigen::Vector3d::Zero(), ma = Eigen::Vector3d::Zero();
  ImuSample last_body{};
  for (const auto& raw : init_imus_) {
    const ImuSample s = p_.compensate_imu_to_body(raw, bg_prior);
    mg += s.gyro;
    ma += s.acc;
    last_body = s;
  }
  mg /= static_cast<double>(init_imus_.size());
  ma /= static_cast<double>(init_imus_.size());

  if (!p_.dynamic_init_en && p_.static_init_max_gyro > 0.0 && mg.norm() > p_.static_init_max_gyro) {
    // 车体仍在旋转：保留后半段作为滑窗，等待静止后再初始化，避免把真实角速度错当 bg
    const size_t keep = std::max<size_t>(1, init_imus_.size() / 2);
    init_imus_.erase(init_imus_.begin(), init_imus_.end() - static_cast<std::ptrdiff_t>(keep));
    return false;
  }

  if (ma.norm() < 1e-3) return false;

  kf_ = Eskf30(make_eskf_options(p_));
  kf_.x.rot = Eigen::Quaterniond::FromTwoVectors(ma.normalized(), Eigen::Vector3d::UnitZ()).toRotationMatrix();
  kf_.x.grav = Eigen::Vector3d(0, 0, -p_.gravity_norm);
  kf_.x.acc = ma.normalized() * p_.gravity_norm;
  kf_.x.bg = p_.dynamic_init_en ? bg_prior : mg;
  kf_.x.omg = p_.dynamic_init_en ? Eigen::Vector3d(last_body.gyro - kf_.x.bg) : Eigen::Vector3d::Zero();
  kf_.x.R_LI = p_.effective_R_LI();
  kf_.x.t_LI = p_.effective_t_LI();
  kf_.init_time(init_imus_.back().time);
  init_imus_.clear();
  return true;
}

void ZhaoLio::filter_and_downsample(const ScanFrame& scan, FrameTiming& timing) {
  auto t = Clock::now();
  preprocess(scan, p_, filtered_);
  timing.preprocess_ms = ms_since(t);
  t = Clock::now();
  if (p_.downsample_size <= 0) {
    down_ = filtered_;
  } else if (p_.downsample_parallel) {
    ds_.filter_parallel(filtered_, down_);
  } else {
    ds_.filter_serial(filtered_, down_);
  }
  sort_by_time(down_);
  timing.downsample_ms = ms_since(t);
}
bool ZhaoLio::process(const Measure& m, ScanResult& out) {
  if (status_ == Status::kWaitImuInit) {
    init_imus_.insert(init_imus_.end(), m.imus.begin(), m.imus.end());
    if (!init_imus_.empty() && static_cast<int>(init_imus_.size()) >= p_.imu_init_num) {
      if (init_from_imu()) {
        status_ = Status::kWaitMapInit;
      }
    }
    return false;
  }

  if (status_ == Status::kWaitMapInit) {
    compensate_imus(m.imus, kf_.x.bg);
    for (const auto& imu : comp_imus_) imu_step(kf_, imu);
    kf_.predict_state(m.scan.t_end);
    clamp_biases();
    FrameTiming unused;
    filter_and_downsample(m.scan, unused);
    std::vector<Eigen::Vector3f> world(down_.size());
    for (size_t i = 0; i < down_.size(); ++i) world[i] = kf_.x.lidar_to_world(down_[i].xyz.cast<double>()).cast<float>();
    map_->insert(world);
    if (++map_frames_ >= p_.init_map_frames) status_ = Status::kProcess;
    return false;
  }

  const auto t_total = Clock::now();
  out.timing = FrameTiming();
  out.num_raw = m.scan.points.size();
  filter_and_downsample(m.scan, out.timing);
  out.num_downsampled = down_.size();

  compensate_imus(m.imus, kf_.x.bg);
  const std::vector<Event> events = merge_events(down_, comp_imus_);
  strategy_->process({down_, comp_imus_, events}, kf_, *map_, strat_out_);
  kf_.predict_state(m.scan.t_end);
  clamp_biases();

  if (!kf_.x.pos.allFinite() || !kf_.x.rot.allFinite() || !kf_.x.vel.allFinite()) {
    std::fprintf(stderr, "[zhao_lio] state became non-finite, resetting\n");
    reset();
    return false;
  }

  const auto t_map = Clock::now();
  const bool points_ok = (p_.min_map_insert_points <= 0) || (strat_out_.stats.points_used >= p_.min_map_insert_points);
  const bool vel_ok = (p_.max_valid_vel <= 0.0) || (kf_.x.vel.norm() <= p_.max_valid_vel);
  if (points_ok && vel_ok) {
    map_->insert(strat_out_.points_world);
  }
  out.timing.map_ms = ms_since(t_map);
  out.timing.prematch_ms = strat_out_.stats.t_prematch_ms;
  out.timing.update_ms = strat_out_.stats.t_update_ms;
  out.timing.total_ms = ms_since(t_total);

  out.time = m.scan.t_end;
  out.state = kf_.x;
  out.stats = strat_out_.stats;
  out.points_world.swap(strat_out_.points_world);
  out.state_trace.swap(strat_out_.state_trace);
  return true;
}

}  // namespace zhao_lio
