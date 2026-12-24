/**
 * @file
 **/

#pragma once

#include <utility>
#include <vector>

#include "osqp/osqp.h"
#include <iostream>

using namespace std;
namespace osqpplanning {
namespace common {

class FemPosDeviationOsqpInterface {
 public:
  FemPosDeviationOsqpInterface() = default;

  virtual ~FemPosDeviationOsqpInterface() = default;

  void set_ref_points(
      const std::vector<std::pair<double, double>>& ref_points) {
    ref_points_ = ref_points;
  }

  void set_bounds_around_refs(const std::vector<double>& bounds_around_refs) {
    bounds_around_refs_ = bounds_around_refs;
  }

  void set_mini_turn_radius(const double mini_turn_radius) {
    mini_turn_radius_ = mini_turn_radius;
  }

  void set_weight_fem_pos_deviation(const double weight_fem_pos_deviation) {
    weight_fem_pos_deviation_ = weight_fem_pos_deviation;
  }

  void set_weight_path_length(const double weight_path_length) {
    weight_path_length_ = weight_path_length;
  }

  void set_weight_ref_deviation(const double weight_ref_deviation) {
    weight_ref_deviation_ = weight_ref_deviation;
  }

  void set_max_iter(const int max_iter) { max_iter_ = max_iter; }

  void set_time_limit(const double time_limit) { time_limit_ = time_limit; }

  void set_verbose(const bool verbose) { verbose_ = verbose; }

  void set_scaled_termination(const bool scaled_termination) {
    scaled_termination_ = scaled_termination;
  }

  void set_warm_start(const bool warm_start) { warm_start_ = warm_start; }

  // 求解QP问题
  bool Solve();

  const std::vector<double>& opt_x() const { return x_; }

  const std::vector<double>& opt_y() const { return y_; }

 private:
  void CalculateKernel(std::vector<c_float>* P_data,
                       std::vector<c_int>* P_indices,
                       std::vector<c_int>* P_indptr);

  void CalculateOffset(std::vector<c_float>* q);

  void CalculateAffineConstraint(std::vector<c_float>* A_data,
                                 std::vector<c_int>* A_indices,
                                 std::vector<c_int>* A_indptr,
                                 std::vector<c_float>* lower_bounds,
                                 std::vector<c_float>* upper_bounds);

  // 计算最大曲率约束不等式的左边矩阵
  void CalculateCurvatureConstraintMatrix(
                                 std::vector<c_float>* F_diff_data, 
                                 std::vector<c_int>* F_diff_indices,
                                 std::vector<c_int>* F_diff_indptr);

  // 将仿射约束矩阵与最大曲率约束矩阵合并
  void CalculateEntireConstraintMatrix(const std::vector<c_float>* A_data,
                                       const std::vector<c_int>* A_indices,
                                       const std::vector<c_int>* A_indptr,
                                       const std::vector<c_float>* F_diff_data,
                                       const std::vector<c_int>* F_diff_indices,
                                       const std::vector<c_int>* F_diff_indptr,
                                       std::vector<c_float>* Entire_data,
                                       std::vector<c_int>* Entire_indices,
                                       std::vector<c_int>* Entire_indptr);

  // 计算最大曲率约束不等式的右边最大边界
  void CalculateCurvatureConstraintBounds(double s_delta,
                                          double curvature_constraint,
                                          std::vector<c_float>* lower_bounds,
                                          std::vector<c_float>* upper_bounds);

  // 计算泰勒展开式的第一项，被CalculateCurvatureConstraintBounds调用
  void CalculateFdiffXrefMultiXref(double x_i_minus_1, double x_i, 
                                  double x_i_plus_1,double y_i_minus_1, 
                                  double y_i, double y_i_plus_1,
                                  double &F_diff_multi_Xref);

  // 边界合并
  void CalculateEntireConstraintBounds(const std::vector<c_float>* lower_bounds_A,
                                        const std::vector<c_float>* upper_bounds_A,
                                        const std::vector<c_float>* lower_bounds_F_diff,
                                        const std::vector<c_float>* upper_bounds_F_diff,
                                        std::vector<c_float>* lower_bounds_entire,
                                        std::vector<c_float>* upper_bounds_entire);

  // 设置初始值
  void SetPrimalWarmStart(std::vector<c_float>* primal_warm_start);

  // 调用OSQP求解器
  bool OptimizeWithOsqp(
      const size_t kernel_dim, const size_t num_affine_constraint,
      std::vector<c_float>* P_data, std::vector<c_int>* P_indices,
      std::vector<c_int>* P_indptr, std::vector<c_float>* A_data,
      std::vector<c_int>* A_indices, std::vector<c_int>* A_indptr,
      std::vector<c_float>* lower_bounds, 
      std::vector<c_float>* upper_bounds,std::vector<c_float>* q, 
      std::vector<c_float>* primal_warm_start,OSQPData* data, 
      OSQPWorkspace** work, OSQPSettings* settings);

 private:
  // Reference points and deviation bounds
  std::vector<std::pair<double, double>> ref_points_;
  std::vector<double> bounds_around_refs_;

  // 最小转弯半径
  double mini_turn_radius_;

  // Weights in optimization cost function
  // 优化目标权重
  double weight_fem_pos_deviation_ = 10000 * 1.0e5;
  double weight_path_length_ = -2.0 * 1.0e5;
  double weight_ref_deviation_ = 0.1 * 1.0e5;

  // Settings of osqp
  // OSQP求解器设置
  // int max_iter_ = 4000;
  int max_iter_ = 4000;
  double time_limit_ = 0.0;
  bool verbose_ = false;
  bool scaled_termination_ = true;
  bool warm_start_ = false;

  // Optimization problem definitions
  // 最优化问题定义
  int num_of_points_ = 0;
  int num_of_variables_ = 0;
  int num_of_constraints_ = 0;

  // Optimized_result
  // 优化后的路径点
  std::vector<double> x_;
  std::vector<double> y_;
};
}  // namespace common
}  // namespace osqpplanning
