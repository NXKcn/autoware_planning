#include "qp_path_smoother.h"
// #include "common/conf/plan_conf.h"
// #include "common/math/mathfun.h"
#include "fem_pos_deviation_osqp_interface.h"
// #include "pcpputils/math/generic_alg.h"

// #define DELTA 0.2

namespace osqpplanning {
namespace common {

QPPathSmoother* QPPathSmoother::qppathsmoother_ = nullptr;
std::mutex QPPathSmoother::mutex_;

QPPathSmoother::QPPathSmoother() {}

/**
 * @brief QPPathSmoother::GetInstance - QP路径平滑器单例模式句柄
 * @return                             (QPPathSmoother*)QP路径平滑器单例对象
 */
QPPathSmoother* QPPathSmoother::GetInstance() {
    if (nullptr == qppathsmoother_) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (nullptr == qppathsmoother_)
            qppathsmoother_ = new (std::nothrow) QPPathSmoother();
    }
    return qppathsmoother_;
}

/**
 * @brief QPPathSmoother::DeleteInstance - 回收单例QP路径平滑器对象内存
 */
void QPPathSmoother::DeleteInstance() {
    std::unique_lock<std::mutex> lock(mutex_); // 加锁
    if (qppathsmoother_) {
        delete qppathsmoother_;
        qppathsmoother_ = NULL;
    }
}

/**
 * @brief PathSmoothingPlanInXY -
 * 对外接口，以输入的最小转弯半径作为限制，平滑优化main_path_xy
 * @param main_path_xy            待平滑路径
 * @param radius_min              平滑优化的最小转弯半径限制
 * @return                        平滑优化后的结果
 */
std::vector<PointXY>
QPPathSmoother::PathSmoothingPlanInXY(const std::vector<PointXY>& main_path_xy,
                                     const float radius_min) {
    if (main_path_xy.size() < 10) {
        return main_path_xy;
    }
    this->mini_radius_ = radius_min;
    return this->PathSmoothingPlanInXY(main_path_xy);
}

/**
 * @brief QPPathSmoother::PathSmoothingPlanInXY -
 * QP路径平滑器核心算法接口，平滑优化main_path_xy
 * @param main_path_xy            待平滑路径
 * @return                        平滑优化后的结果
 */
std::vector<PointXY> QPPathSmoother::PathSmoothingPlanInXY(
    const std::vector<PointXY>& main_path_xy) {
    std::vector<PointXY> result_xy;
    /**********/
    // TODO: 将输入的main_path_xy，
    // 以this->mini_radius_为最小转弯半径限制，进行平滑优化，将结果存入result_xy
    /**********/

    // 为平滑优化准备输入变量：原始参考路径点ref_points，优化变量的边界幅值bounds_around_refs
    std::vector<std::pair<double, double>> ref_points;
    std::pair<double, double> ref_point_temp;
    std::vector<double> bounds_around_refs;

    // 设置优化变量的边界幅值为1米
    const double kBoundsAroundRefsRange = 1;

    // 为平滑优化准备输入变量：路径点和边界值
    for (size_t i = 0 + 0; i < main_path_xy.size() - 0; i++) {
        ref_point_temp = std::make_pair(main_path_xy.at(i).x, main_path_xy.at(i).y);
        ref_points.push_back(ref_point_temp);
        bounds_around_refs.push_back(kBoundsAroundRefsRange);
    }

    /****
    // 测试使用，为保证多次测试统一性和稳定性，建立了正弦路径 2*sin(pi/20)
    for (size_t i = 0; i < 100; i++)
    {
        ref_point_temp = std::make_pair(0.2 * i, 2 * sin(3.14 * (0.2 * i) / 20));
        ref_points.push_back(ref_point_temp);
        bounds_around_refs.push_back(1);
    }
    ****/

    // QP离散点平滑对象
    FemPosDeviationOsqpInterface fem_pos_deviation_osqp_smoother;

    // 设置QP离散点平滑对象的路径点和边界值
    fem_pos_deviation_osqp_smoother.set_ref_points(ref_points);
    fem_pos_deviation_osqp_smoother.set_bounds_around_refs(bounds_around_refs);
    // QP求解
    fem_pos_deviation_osqp_smoother.set_mini_turn_radius(this->mini_radius_);
    if (!fem_pos_deviation_osqp_smoother.Solve()) {
        // return false;
        return main_path_xy;
    }

    // 提取QP离散点平滑结果
    std::vector<double> smooth_path_x;
    std::vector<double> smooth_path_y;
    smooth_path_x = fem_pos_deviation_osqp_smoother.opt_x();
    smooth_path_y = fem_pos_deviation_osqp_smoother.opt_y();

    // 封装到返回变量
    PointXY result_point_xy;
    for (size_t i = 0; i < smooth_path_x.size(); i++) {
        result_point_xy.x = smooth_path_x.at(i);
        result_point_xy.y = smooth_path_y.at(i);
        result_xy.push_back(result_point_xy);
    }

    // 保存rsp路径点数据，导出至matlab分析
    /*FILE *rsp_data_file = fopen("/home/wuqi/Data/QPdata/rsp_data_1.txt","w");
    for (int i = 0 + 0; i < main_path_xy.size() -0; ++i){
        fprintf(rsp_data_file, "%.17lf,", main_path_xy.at(i).x);
        fprintf(rsp_data_file, "%.17lf,\n", main_path_xy.at(i).y);
    }
    fclose(rsp_data_file);

    // 保存qp路径点数据，导出至matlab分析
    FILE *qp_data_file = fopen("/home/wuqi/Data/QPdata/qp_data_1.txt","w");
    for (int i = 0; i < result_xy.size(); ++i){
        fprintf(qp_data_file, "%.17lf,", result_xy.at(i).x);
        fprintf(qp_data_file, "%.17lf,\n", result_xy.at(i).y);
    }
    fclose(qp_data_file);*/

    return result_xy;
    // return main_path_xy;
}

/**
 * @brief QPPathSmoother::~QPPathSmoother - 单例QP路径平滑器对象析构
 */
QPPathSmoother::~QPPathSmoother() { this->DeleteInstance(); }

} // namespace common
} // namespace osqpplanning
