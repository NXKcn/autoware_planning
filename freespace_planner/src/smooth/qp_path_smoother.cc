#include "qp_path_smoother.h"
#include <iostream>
using namespace std;

namespace Planning {

QPPathSmoother::QPPathSmoother() {
    // save_log_ = new RecorderLog("fem_smooth_path");
    // save_log_->initLog();
}

// 参数初始化
void QPPathSmoother::Init(SQPParam sqp_param) {
    fem_pos_deviation_sqp_osqp_smoother_.set_weight_fem_pos_deviation(sqp_param.sqp_fem_weight_fem_pos_deviation);
    fem_pos_deviation_sqp_osqp_smoother_.set_weight_path_length(sqp_param.sqp_fem_weight_path_length);
    fem_pos_deviation_sqp_osqp_smoother_.set_weight_ref_deviation(sqp_param.sqp_fem_weight_ref_deviation);
    fem_pos_deviation_sqp_osqp_smoother_.set_weight_curvature_constraint_slack_var(sqp_param.sqp_fem_weight_curvature_constraint_slack_var);
    fem_pos_deviation_sqp_osqp_smoother_.set_curvature_constraint(1.0 / sqp_param.sqp_min_radius);
    fem_pos_deviation_sqp_osqp_smoother_.set_max_iter(sqp_param.sqp_fem_max_iter);
    fem_pos_deviation_sqp_osqp_smoother_.set_time_limit(sqp_param.sqp_fem_time_limit);
    fem_pos_deviation_sqp_osqp_smoother_.set_verbose(sqp_param.sqp_fem_verbose);
    fem_pos_deviation_sqp_osqp_smoother_.set_scaled_termination(sqp_param.sqp_fem_scaled_termination);
    fem_pos_deviation_sqp_osqp_smoother_.set_warm_start(sqp_param.sqp_fem_warm_start);
    fem_pos_deviation_sqp_osqp_smoother_.set_sqp_pen_max_iter(sqp_param.sqp_pen_max_iter);
    fem_pos_deviation_sqp_osqp_smoother_.set_sqp_sub_max_iter(sqp_param.sqp_sub_max_iter);
    fem_pos_deviation_sqp_osqp_smoother_.set_sqp_ftol(sqp_param.sqp_ftol);
    fem_pos_deviation_sqp_osqp_smoother_.set_sqp_ctol(sqp_param.sqp_ctol);
    kBoundsAroundRefsRange_ = sqp_param.sqp_fem_bounds_around_refs_range;
}

// 设置权重
void QPPathSmoother::SetWeight(double weight_fem_pos_deviation, double weight_path_length, double weight_ref_deviation, double curvature_constraint_slack_var) {
    fem_pos_deviation_sqp_osqp_smoother_.set_weight_fem_pos_deviation(weight_fem_pos_deviation);
    fem_pos_deviation_sqp_osqp_smoother_.set_weight_path_length(weight_path_length);
    fem_pos_deviation_sqp_osqp_smoother_.set_weight_ref_deviation(weight_ref_deviation);
    fem_pos_deviation_sqp_osqp_smoother_.set_weight_curvature_constraint_slack_var(curvature_constraint_slack_var);
}

/**
 * @param smooth_trjs     - 平滑优化后的轨迹
 * @return                - 返回平滑是否成功
 */
bool QPPathSmoother::PathSmoothing(std::vector<Trajectory3d>& trjs, std::vector<Trajectory3d>& smooth_trjs) {
    // 为平滑优化准备输入变量：原轨迹ref_points，优化变量的边界幅值bounds_around_refs
    std::vector<std::pair<double, double>> ref_points;
    std::pair<double, double> ref_point_temp;
    std::vector<double> bounds_around_refs;

    // 为平滑优化准备输入变量：路径点和边界值
    for (size_t i = 0; i < trjs.size(); i++) {
        ref_point_temp = make_pair(trjs.at(i).x(), trjs.at(i).y());
        ref_points.push_back(ref_point_temp);
        // todo 修改，目前是直接设置为0，之后需要修改为参数 这里修改完之后，发现轨迹末点异常，会出现朝向来回甩动，并
        // if (i < 2 || i > trjs.size() - 3) {
        //     kBoundsAroundRefsRange_ = 0.0;
        // } else {
        //     kBoundsAroundRefsRange_ = 1.0;
        // }
        kBoundsAroundRefsRange_ = 1.0;
        bounds_around_refs.push_back(kBoundsAroundRefsRange_);
    }
    // std::cout << "LK code :: input ref_points size: " << ref_points.size() << " last point " << ref_points.back().first << " " << ref_points.back().second << std::endl;

    // 设置QP离散点平滑对象的路径点和边界值
    fem_pos_deviation_sqp_osqp_smoother_.set_ref_points(ref_points);
    fem_pos_deviation_sqp_osqp_smoother_.set_bounds_around_refs(bounds_around_refs);

    // QP求解
    if (!fem_pos_deviation_sqp_osqp_smoother_.Solve()) {
        return false;
    }

    // 获取平滑后的点
    std::vector<double> x;
    std::vector<double> y;
    std::vector<std::pair<double, double>> xy;
    xy = fem_pos_deviation_sqp_osqp_smoother_.opt_xy();
    // std::cout << "LK code :: output xy size " << xy.size() << " my last point " << xy.at(xy.size() - 1).first << " " << xy.at(xy.size() - 1).second << std::endl;

    // 赋值平滑后的点
    for (size_t i = 0; i < xy.size(); i++) {
        Trajectory3d trj(xy.at(i).first, xy.at(i).second, 0.0);
        smooth_trjs.push_back(trj);
    }
    // std::cout << "LK code :: output smooth_trjs size: " << smooth_trjs.size() << " last point " << smooth_trjs.back().x() << " " << smooth_trjs.back().y() << std::endl;

    // 计算朝向
    ClacTheta(smooth_trjs);

    // 分别保存平滑前和平滑后的日志
    // SaveLog(trjs);
    // SaveLog(smooth_trjs);

    return true;
}
bool QPPathSmoother::PathSmoothing(std::vector<Trajectory3d>& trjs) {
    std::vector<Trajectory3d> smooth_trjs;
    if (PathSmoothing(trjs, smooth_trjs)) {
        trjs.clear();
        trjs.assign(smooth_trjs.begin(), smooth_trjs.end());
        return true;
    }
    return false;
}

// 保存日志
// bool QPPathSmoother::SaveLog(std::vector<Trajectory3d>& trajectorys) {
//     for (int i = 0; i < trajectorys.size(); i++) {
//         std::map<std::string, std::string> save_log;
//         save_log["001id"] = std::to_string(i).c_str();
//         save_log["002x"] = std::to_string(trajectorys.at(i).x()).c_str();
//         save_log["003y"] = std::to_string(trajectorys.at(i).y()).c_str();
//         save_log["004theta"] = std::to_string(trajectorys.at(i).theta()).c_str();
//         save_log_->saveLog(save_log);
//     }
// }

void QPPathSmoother::ClacTheta(std::vector<Trajectory3d>& trjs) {
    size_t i = 0;
    for (i = 0; i < trjs.size() - 1; i++) {
        double dx = trjs.at(i + 1).x() - trjs.at(i).x();
        double dy = trjs.at(i + 1).y() - trjs.at(i).y();
        double theta = 0.0;
        if (dx == 0.0) {
            if (dy > 0.0)
                theta = M_PI / 2.0;
            else if (dy < 0.0)
                theta = M_PI / 2.0 + M_PI;
            else if (dy == 0.0)
                theta = 0.0;
        } else
            theta = std::atan2(dy, dx);

        trjs.at(i).set_theta(math::WrapAngle(theta));
    }
    // 最后一个轨迹点赋值
    trjs.back().set_theta(trjs.at(i - 2).theta());
}

} // namespace Planning
