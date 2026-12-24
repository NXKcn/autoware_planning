#pragma once

#include <iostream>
#include <mutex>
#include <vector>
#include "fem_pos_deviation_sqp_osqp_interface.h"
#include "common/trajectory3d.h"
// #include "recorder/recorder_log.h"

namespace Planning {

struct SQPParam {
    bool is_smoother;                          // 是否开启平滑
    double sqp_fem_weight_fem_pos_deviation;   // 平滑代价权重
    double sqp_fem_weight_path_length;         // 长度代价权重
    double sqp_fem_weight_ref_deviation;       // 相对目标点偏移量代价权重
    double sqp_fem_weight_curvature_constraint_slack_var; // 曲率约束松弛变量权重
    int sqp_fem_max_iter;                      // osqpsetting max iter
    double sqp_fem_time_limit;                 // osqpsetting time limit
    bool sqp_fem_verbose;                      // osqpsetting verbose
    bool sqp_fem_scaled_termination;           // osqpsetting scaled termination
    bool sqp_fem_warm_start;                   // osqpsetting warm start
    double sqp_fem_bounds_around_refs_range;   // 边界约束限制
    double sqp_min_radius;                     // 最小转弯半径约束，即最大曲率约束
    int sqp_pen_max_iter;                      // sqp迭代次数
    int sqp_sub_max_iter;                      // 迭代次数，与work->info->obj_val变量相关
    double sqp_ftol;                           // 与work->info->obj_val变量相关
    double sqp_ctol;                           // 曲率松弛变量的最大值，硬约束
};

class QPPathSmoother {
public:
    QPPathSmoother();
    ~QPPathSmoother() = default;

    // 参数初始化
    void Init(SQPParam sqp_param);

    // 设置权重
    void SetWeight(double weight_fem_pos_deviation, double weight_path_length, double weight_ref_deviation, double curvature_constraint_slack_var);

    // 轨迹平滑接口
    bool PathSmoothing(std::vector<Trajectory3d>& trjs, std::vector<Trajectory3d>& smooth_trjs);

    // 轨迹平滑接口
    bool PathSmoothing(std::vector<Trajectory3d>& trjs);

    // 保存日志
    // bool SaveLog(std::vector<Trajectory3d>& trajectorys);

private:
    // 计算轨迹点朝向
    void ClacTheta(std::vector<Trajectory3d>& trjs);

    FemPosDeviationSqpOsqpInterface fem_pos_deviation_sqp_osqp_smoother_; // SQP离散点平滑
    double kBoundsAroundRefsRange_ = 1.0; // 边界约束条件
    // Recordering *save_log_;
};

} // namespace Planning
