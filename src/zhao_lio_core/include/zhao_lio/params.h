#pragma once

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "zhao_lio/types.h"

namespace zhao_lio {

enum class StrategyType { kPointwise, kPointwisePrematch };

inline StrategyType parse_strategy(const std::string& s) {
  if (s == "pointwise") return StrategyType::kPointwise;
  if (s == "pointwise_prematch") return StrategyType::kPointwisePrematch;
  throw std::invalid_argument("unknown update_strategy: " + s);
}

struct Params {
  StrategyType strategy = StrategyType::kPointwisePrematch;
  int num_threads = 0;  // 0: TBB default

  // preprocess
  double blind_min = 0.5;
  double blind_max = 100.0;
  int point_filter_num = 1;
  // 自车包络盒过滤（在有效 body 坐标系下剔除旋转底盘与云台动件）
  bool self_filter_box_en = false;
  Eigen::Vector3d self_filter_min = Eigen::Vector3d(-0.45, -0.45, -0.25);
  Eigen::Vector3d self_filter_max = Eigen::Vector3d(0.45, 0.45, 0.60);

  // downsample (<= 0 disables)
  float downsample_size = 0.5f;
  bool downsample_parallel = false;

  // map
  float map_resolution = 0.5f;
  std::size_t map_capacity = 1000000;
  int init_map_frames = 3;
  // 异常帧入图门控（<= 0 禁用）
  int min_map_insert_points = 0;
  double max_valid_vel = 0.0;

  // association & robust update
  double plane_thr = 0.1;
  double match_s = 81.0;
  double rematch_thr = 0.1;
  double huber_delta = 0.0;  // <= 0 禁用；> 0 启用 IRLS Huber 鲁棒降权（单位 m）

  // filter noise (defaults from small_point_lio mid360.yaml)
  double laser_point_cov = 0.01;
  double imu_meas_omg_cov = 0.01;
  double imu_meas_acc_cov = 0.01;
  double vel_cov = 20.0;
  double omg_cov = 1000.0;
  double acc_cov = 500.0;
  double bg_cov = 1e-4;
  double ba_cov = 1e-4;
  double max_bg = 0.0;  // <= 0 不钳位；> 0 限制陀螺仪零偏单轴幅值 (rad/s)
  double max_ba = 0.0;  // <= 0 不钳位；> 0 限制加速度计零偏单轴幅值 (m/s^2)

  // IMU (SI units; the front end converts)
  bool check_satu = true;
  double satu_gyro = 35.0 * 0.99;
  double satu_acc = 3.0 * 9.81 * 0.99;
  double gravity_norm = 9.81;
  int imu_init_num = 100;
  // 动态初始化 & 静态启动门控
  bool dynamic_init_en = false;                      // true: 用 init_bg 初始化，不把旋转角速度当 bg 扣掉
  Eigen::Vector3d init_bg = Eigen::Vector3d::Zero(); // 原始 IMU 系下的先验陀螺仪零偏 (rad/s)
  double static_init_max_gyro = 0.0;                 // <= 0 不检查；静态初始化时平均 |gyro| 超限则等待静止

  // 杆臂效应补偿（将偏心斜装 IMU 虚拟迁回旋转轴心/平整 body 系 O，并自动成对迁移雷达外参）
  // 约定：p_body = imu_in_body_R * p_imu + imu_in_body_t（imu_in_body_t = 从轴心 O 指向物理 IMU 的偏心臂 r）
  bool imu_lever_arm_en = false;
  Eigen::Matrix3d imu_in_body_R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d imu_in_body_t = Eigen::Vector3d::Zero();

  // extrinsic: p_imu = extrinsic_R * p_lidar + extrinsic_T
  bool extrinsic_est_en = false;
  Eigen::Matrix3d extrinsic_R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d extrinsic_T = Eigen::Vector3d::Zero();

  // output
  bool record_pointwise_states = false;

  // 有效 LiDAR -> body 外参：开启杆臂迁移时自动成对复合 T_{O,L} = T_{O,I} * T_{I,L}
  Eigen::Matrix3d effective_R_LI() const {
    return imu_lever_arm_en ? (imu_in_body_R * extrinsic_R) : extrinsic_R;
  }
  Eigen::Vector3d effective_t_LI() const {
    return imu_lever_arm_en ? (imu_in_body_t + imu_in_body_R * extrinsic_T) : extrinsic_T;
  }
  // 将物理 IMU 样本换算到 body 轴心 O（旋转至平整 body 系 + 扣除向心加速度 ω × (ω × r)）
  ImuSample compensate_imu_to_body(const ImuSample& raw, const Eigen::Vector3d& bg_body) const {
    if (!imu_lever_arm_en) return raw;
    ImuSample out = raw;
    out.gyro = imu_in_body_R * raw.gyro;
    const Eigen::Vector3d omega = out.gyro - bg_body;
    const Eigen::Vector3d a_centripetal = omega.cross(omega.cross(imu_in_body_t));
    out.acc = imu_in_body_R * raw.acc - a_centripetal;
    return out;
  }
};

}  // namespace zhao_lio
