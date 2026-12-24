#pragma once

#include <iostream>
#include <cmath>
#include <cstdio>
#include <vector>
#include "math/vec2d.h"
#include "math/math_utils.h"
#include "math/point3d.h"
#include "common/common_util.h"
// #include "recoder/recorder_log.h"

using namespace std;
using namespace common;

#define ApproximateCalcKappaPoints 4
#define CircumcircleCalcKappPoints 2
#define VectorMethodCalcKappPoints 1
namespace Planning {
constexpr double kMathEpsilon = 1e-10;

// 轨迹点
class Trajectory3d {
public:
    Trajectory3d() = default;
    ~Trajectory3d() = default;
    Trajectory3d(double x, double y, double theta) : x_(x), y_(y), theta_(theta) {}
    Trajectory3d(math::Vec2d vec) {
        x_ = vec.x();
        y_ = vec.y();
        theta_ = 0.0;
    };

    double x() const { return x_; }
    double y() const { return y_; }
    double theta() const { return theta_; }
    int id() const { return id_; }
    double kappa() const { return kappa_; }
    double s() const { return s_; }
    double formula_calc_kappa() const { return formula_calc_kappa_; }
    double polynomial_calc_kappa() const { return polynomial_calc_kappa_; }
    double approximate_calc_kappa() const { return approximate_calc_kappa_; }
    double vector_method_calc_kapp() const { return vector_method_calc_kappa_; }

    void set_x(double x) { x_ = x; }
    void set_y(double y) { y_ = y; }
    void set_theta(double theta) { theta_ = theta; }
    void set_id(int id) { id_ = id; }
    void set_kappa(double kappa) { kappa_ = kappa; }
    void set_s(double s) { s_ = s; }
    void set_formula_calc_kappa(double curvature) { formula_calc_kappa_ = curvature; }
    void set_polynomial_calc_kappa(double curvature) { polynomial_calc_kappa_ = curvature; }
    void set_approximate_calc_kappa(double curvature) { approximate_calc_kappa_ = curvature; }
    void set_vector_method_calc_kappa(double curvature) { vector_method_calc_kappa_ = curvature; }

    void operator=(const Trajectory3d& d) {
        this->x_ = d.x_;
        this->y_ = d.y_;
        this->theta_ = d.theta_;
    }

    // 将Trajectory3d转换为Vec2d
    math::Vec2d Trajectory3dToVec() {
        math::Vec2d vec;
        vec.set_x(x_);
        vec.set_y(y_);
        return vec;
    }

    // double DistanceTo(const math::Point3d& other) {
    //     return std::hypot(x_ - other.x(), y_ - other.y());
    // }

private:
    int id_ = 0;          // 轨迹点id
    double x_;            // 轨迹点x
    double y_;            // 轨迹点y
    double theta_;        // 轨迹点航向
    double kappa_ = 0.0f; // 轨迹点曲率(默认几何法计算)
    double s_ = 0.0f;     // 轨迹点s值
    double formula_calc_kappa_ = 0.0f;     // 连续函数计算曲率
    double polynomial_calc_kappa_ = 0.0f;  // 多项式计算曲率
    double approximate_calc_kappa_ = 0.0f; // 估算法计算曲率
    double vector_method_calc_kappa_ = 0.0f; // 向量法计算曲率
};

// // path
// struct PathInfo {
//     std::vector<Trajectory3d> trajectories_; // 轨迹点集合
//     int num_trajectorys_ = 0;                // path中轨迹点数量
//     double length_;                          // path长度

//     void Init() {
//         trajectories_.clear();
//         num_trajectorys_ = 0;
//         length_ = 0.0;
//     }
// };

// class Path {
// public:
//     Path() = default;
//     ~Path() = default;
//     Path(const std::vector<Trajectory3d>& trajectorys);
//     PathInfo GetPath();
//     PathInfo GeneratePath(const std::vector<Trajectory3d>& trajectorys);
//     bool SaveLog(std::string log_name);
//     void GenDiscretePoints(std::vector<Trajectory3d>& trjs);

// private:
//     int Prev(int at);
//     int Next(int at);
//     // 计算两个轨迹点的距离
//     double DistanceTo(const Trajectory3d& other, const Trajectory3d& another);
//     // 近似计算曲率
//     void ApproximateCalcKappa();
//     // 外接圆计算曲率
//     void CircumcircleCalcKappa();
//     // 多项式计算曲率
//     void PolynomialCalcKappa();
//     // 通过公式计算曲率，只适用于连续函数，默认计算y=x^2函数的曲率
//     void FormulaCalcKappa();
//     // 向量法计算曲率
//     void VectorMethodCalcKappa();
//     // 中值滤波
//     double MeanFilter(int index, int num);

//     // path
//     PathInfo path_;
//     // recorder log
//     // RecorderLog* save_log_;
// };
}// namespace Planning
