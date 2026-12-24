/**
 * @file
 **/

#include "fem_pos_deviation_osqp_interface.h"

#include <limits>

// #include "cyber/common/log.h"

#define PATH_DELTS 100
#define M_INF 999999

namespace osqpplanning {
namespace common {

bool FemPosDeviationOsqpInterface::Solve() {
  // Sanity Check 
  // 完整性检查
  if (ref_points_.empty()) {
    // AERROR << "reference points empty, solver early terminates";
    return false;
  }

  if (ref_points_.size() != bounds_around_refs_.size()) {
    // AERROR << "ref_points and bounds size not equal, solver early terminates";
    return false;
  }

  if (ref_points_.size() < 3) {
    // AERROR << "ref_points size smaller than 3, solver early terminates";
    return false;
  }

  if (static_cast<int>(ref_points_.size()) > std::numeric_limits<int>::max()) {
    // AERROR << "ref_points size too large, solver early terminates";
    return false;
  }

  // Calculate optimization states definitions
  // 计算优化状态定义
  num_of_points_ = static_cast<int>(ref_points_.size());
  num_of_variables_ = num_of_points_ * 2;
  num_of_constraints_ = num_of_variables_;

  // Calculate kernel
  // 计算内核矩阵
  std::vector<c_float> P_data;
  std::vector<c_int> P_indices;
  std::vector<c_int> P_indptr;
  CalculateKernel(&P_data, &P_indices, &P_indptr);

  // Calculate affine constraints
  // 计算仿射约束
  std::vector<c_float> A_data;
  std::vector<c_int> A_indices;
  std::vector<c_int> A_indptr;
  std::vector<c_float> lower_bounds_A;
  std::vector<c_float> upper_bounds_A;
  CalculateAffineConstraint(&A_data, &A_indices, &A_indptr, &lower_bounds_A,
                            &upper_bounds_A);

  // 计算曲率约束不等式矩阵
  std::vector<c_float> F_diff_data;
  std::vector<c_int> F_diff_indices;
  std::vector<c_int> F_diff_indptr;
  CalculateCurvatureConstraintMatrix(&F_diff_data, &F_diff_indices, 
                            &F_diff_indptr);    
  
  // 变量边界约束不等式矩阵 合并
  std::vector<c_float> Entire_data;
  std::vector<c_int> Entire_indices;
  std::vector<c_int> Entire_indptr;
  CalculateEntireConstraintMatrix(&A_data, &A_indices, &A_indptr, &F_diff_data,
                                  &F_diff_indices, &F_diff_indptr, &Entire_data, 
                                  &Entire_indices, &Entire_indptr);                        

  // Calculate offset
  // 计算偏移量
  std::vector<c_float> q;
  CalculateOffset(&q);

  // 计算曲率约束不等式右侧向量
  double s_delta = PATH_DELTS;
  double curvature_constraint = 1 / (this->mini_turn_radius_);
  // double s_delta = 0.2;
  // double curvature_constraint = 1.0 / 15.0;
  std::vector<c_float> lower_bounds_F_diff;
  std::vector<c_float> upper_bounds_F_diff;
  CalculateCurvatureConstraintBounds(s_delta, curvature_constraint,
                                    &lower_bounds_F_diff,
                                    &upper_bounds_F_diff);

  // 将变量约束向量与曲率约束向量进行合并
  std::vector<c_float> lower_bounds_entire;
  std::vector<c_float> upper_bounds_entire;
  CalculateEntireConstraintBounds(&lower_bounds_A, &upper_bounds_A,
                                  &lower_bounds_F_diff, &upper_bounds_F_diff,
                                  &lower_bounds_entire, &upper_bounds_entire);

  // Set primal warm start
  std::vector<c_float> primal_warm_start;
  SetPrimalWarmStart(&primal_warm_start);

  OSQPData* data = reinterpret_cast<OSQPData*>(c_malloc(sizeof(OSQPData)));
  OSQPSettings* settings =
      reinterpret_cast<OSQPSettings*>(c_malloc(sizeof(OSQPSettings)));

  // Define Solver settings
  osqp_set_default_settings(settings);
  settings->max_iter = max_iter_;
  settings->time_limit = time_limit_;
  settings->verbose = verbose_;
  settings->scaled_termination = scaled_termination_;
  settings->warm_start = warm_start_;

  OSQPWorkspace* work = nullptr;

  //无曲率约束，OSQP求解
  //  bool res = OptimizeWithOsqp(num_of_variables_, lower_bounds_A.size(),
  //  &P_data,                       &P_indices, &P_indptr, &A_data, &A_indices,
  //                                 &A_indptr, &lower_bounds_A, &upper_bounds_A,
  //                                 &q, &primal_warm_start, data, &work,
  //                                 settings);

  // 有曲率约束，OSQP求解
  /* bool res = OptimizeWithOsqp(num_of_variables_, lower_bounds_entire.size(),
    &P_data, &P_indices, &P_indptr, &Entire_data, &Entire_indices,
                                &Entire_indptr, &lower_bounds_entire,
    &upper_bounds_entire, &q, &primal_warm_start, data, &work, settings);
  */

  bool res = OptimizeWithOsqp(num_of_variables_, lower_bounds_A.size(), &P_data,
                              &P_indices, &P_indptr, &A_data, &A_indices,
                              &A_indptr, &lower_bounds_A, &upper_bounds_A, &q,
                              &primal_warm_start, data, &work, settings);
  if (res == false || work == nullptr || work->solution == nullptr) {
    // AERROR << "Failed to find solution.";
    // Cleanup
    osqp_cleanup(work);
    c_free(data->A);
    c_free(data->P);
    c_free(data);
    c_free(settings);

    return false;
  }

  // Extract primal results
  // 提取原始结果
  x_.resize(num_of_points_);
  y_.resize(num_of_points_);
  for (int i = 0; i < num_of_points_; ++i) {
    int index = i * 2;
    x_.at(i) = work->solution->x[index];
    y_.at(i) = work->solution->x[index + 1];
  }

  // Cleanup
  osqp_cleanup(work);
  c_free(data->A);
  c_free(data->P);
  c_free(data);
  c_free(settings);

  return true;
}
// 计算QP的目标函数核心矩阵
void FemPosDeviationOsqpInterface::CalculateKernel(
    std::vector<c_float>* P_data, std::vector<c_int>* P_indices,
    std::vector<c_int>* P_indptr) {
  // CHECK_GT(num_of_variables_, 4);

  // Three quadratic penalties are involved:
  // 1. Penalty x on distance between middle point and point by finite element
  // estimate;
  // 2. Penalty y on path length;
  // 3. Penalty z on difference between points and reference points

  // General formulation of P matrix is as below(with 6 points as an example):
  // I is a two by two identity matrix, X, Y, Z represents x * I, y * I, z * I
  // 0 is a two by two zero matrix
  // |X+Y+Z, -2X-Y,   X,       0,       0,       0    |
  // |0,     5X+2Y+Z, -4X-Y,   X,       0,       0    |
  // |0,     0,       6X+2Y+Z, -4X-Y,   X,       0    |
  // |0,     0,       0,       6X+2Y+Z, -4X-Y,   X    |
  // |0,     0,       0,       0,       5X+2Y+Z, -2X-Y|
  // |0,     0,       0,       0,       0,       X+Y+Z|

  // Only upper triangle needs to be filled
  std::vector<std::vector<std::pair<c_int, c_float>>> columns;
  columns.resize(num_of_variables_);
  int col_num = 0;

  for (int col = 0; col < 2; ++col) {
    columns[col].emplace_back(col, weight_fem_pos_deviation_ +
                                       weight_path_length_ +
                                       weight_ref_deviation_);
    ++col_num;
  }

  for (int col = 2; col < 4; ++col) {
    columns[col].emplace_back(
        col - 2, -2.0 * weight_fem_pos_deviation_ - weight_path_length_);
    columns[col].emplace_back(col, 5.0 * weight_fem_pos_deviation_ +
                                       2.0 * weight_path_length_ +
                                       weight_ref_deviation_);
    ++col_num;
  }

  int second_point_from_last_index = num_of_points_ - 2;
  for (int point_index = 2; point_index < second_point_from_last_index;
       ++point_index) {
    int col_index = point_index * 2;
    for (int col = 0; col < 2; ++col) {
      col_index += col;
      columns[col_index].emplace_back(col_index - 4, weight_fem_pos_deviation_);
      columns[col_index].emplace_back(
          col_index - 2,
          -4.0 * weight_fem_pos_deviation_ - weight_path_length_);
      columns[col_index].emplace_back(
          col_index, 6.0 * weight_fem_pos_deviation_ +
                         2.0 * weight_path_length_ + weight_ref_deviation_);
      ++col_num;
    }
  }

  int second_point_col_from_last_col = num_of_variables_ - 4;
  int last_point_col_from_last_col = num_of_variables_ - 2;
  for (int col = second_point_col_from_last_col;
       col < last_point_col_from_last_col; ++col) {
    columns[col].emplace_back(col - 4, weight_fem_pos_deviation_);
    columns[col].emplace_back(
        col - 2, -4.0 * weight_fem_pos_deviation_ - weight_path_length_);
    columns[col].emplace_back(col, 5.0 * weight_fem_pos_deviation_ +
                                       2.0 * weight_path_length_ +
                                       weight_ref_deviation_);
    ++col_num;
  }

  for (int col = last_point_col_from_last_col; col < num_of_variables_; ++col) {
    columns[col].emplace_back(col - 4, weight_fem_pos_deviation_);
    columns[col].emplace_back(
        col - 2, -2.0 * weight_fem_pos_deviation_ - weight_path_length_);
    columns[col].emplace_back(col, weight_fem_pos_deviation_ +
                                       weight_path_length_ +
                                       weight_ref_deviation_);
    ++col_num;
  }

  // CHECK_EQ(col_num, num_of_variables_);

  int ind_p = 0;
  for (int i = 0; i < col_num; ++i) {
    P_indptr->push_back(ind_p);
    for (const auto& row_data_pair : columns[i]) {
      // Rescale by 2.0 as the quadratic term in osqp default qp problem setup
      // is set as (1/2) * x' * P * x
      // P_data->push_back(row_data_pair.second * 2.0);
      P_data->push_back(row_data_pair.second * 1.0);
      P_indices->push_back(row_data_pair.first);
      ++ind_p;
    }
  }
  P_indptr->push_back(ind_p);

  // 保存Kernel p矩阵数据,导出至matlab分析
  /*
  // 保存Kernel p矩阵csc matrix indptr数据,导出至matlab分析
  FILE *P_indptr_file = fopen("/home/wuqi/Data/QPdata/P_indptr.txt","w");
  for (int i = 0; i < P_indptr->size(); ++i){
      fprintf(P_indptr_file, "%d,\n", P_indptr->at(i));
  }
  fclose(P_indptr_file);

  // 保存Kernel p矩阵csc matrix data数据,导出至matlab分析
  FILE *P_data_file = fopen("/home/wuqi/Data/QPdata/P_data.txt","w");
  for (int i = 0; i < P_data->size(); ++i){
      fprintf(P_data_file, "%.17lf,\n", P_data->at(i));
  }
  fclose(P_data_file);

  // 保存Kernel p矩阵csc matrix indices数据,导出至matlab分析
  FILE *P_indices_file = fopen("/home/wuqi/Data/QPdata/P_indices.txt","w");
  for (int i = 0; i < P_indices->size(); ++i){
      fprintf(P_indices_file, "%d,\n", P_indices->at(i));
  }
  fclose(P_indices_file);
  */

}
// 计算QP的偏移矩阵
void FemPosDeviationOsqpInterface::CalculateOffset(std::vector<c_float>* q) {
  for (int i = 0; i < num_of_points_; ++i) {
    const auto& ref_point_xy = ref_points_[i];
    // q->push_back(-2.0 * weight_ref_deviation_ * ref_point_xy.first);
    // q->push_back(-2.0 * weight_ref_deviation_ * ref_point_xy.second);
    q->push_back(-1.0 * weight_ref_deviation_ * ref_point_xy.first);
    q->push_back(-1.0 * weight_ref_deviation_ * ref_point_xy.second);
  }
  // 保存q矩阵数据,导出至matlab分析
  /*
  FILE *q_file = fopen("/home/wuqi/Data/QPdata/q_1.txt","w");
  for (int i = 0; i < q->size(); ++i){
      fprintf(q_file, "%.17lf,\n", q->at(i));
  }
  fclose(q_file);
  */
}
// 计算QP的仿射矩阵与约束
void FemPosDeviationOsqpInterface::CalculateAffineConstraint(
    std::vector<c_float>* A_data, std::vector<c_int>* A_indices,
    std::vector<c_int>* A_indptr, std::vector<c_float>* lower_bounds,
    std::vector<c_float>* upper_bounds) {
  int ind_A = 0;
  for (int i = 0; i < num_of_variables_; ++i) {
    A_data->push_back(1.0);
    A_indices->push_back(i);
    A_indptr->push_back(ind_A);
    ++ind_A;
  }
  A_indptr->push_back(ind_A);

  const auto& ref_point_xy_start = ref_points_[0];
  upper_bounds->push_back(ref_point_xy_start.first);
  upper_bounds->push_back(ref_point_xy_start.second);
  lower_bounds->push_back(ref_point_xy_start.first);
  lower_bounds->push_back(ref_point_xy_start.second);

  upper_bounds->push_back(ref_points_[1].first);
  upper_bounds->push_back(ref_points_[1].second);
  lower_bounds->push_back(ref_points_[1].first);
  lower_bounds->push_back(ref_points_[1].second);

  for (int i = 2; i < num_of_points_ - 2; ++i) {
    const auto& ref_point_xy = ref_points_[i];
    upper_bounds->push_back(ref_point_xy.first + bounds_around_refs_[i]);
    upper_bounds->push_back(ref_point_xy.second + bounds_around_refs_[i]);
    lower_bounds->push_back(ref_point_xy.first - bounds_around_refs_[i]);
    lower_bounds->push_back(ref_point_xy.second - bounds_around_refs_[i]);
  }

  upper_bounds->push_back(ref_points_[num_of_points_ - 2].first);
  upper_bounds->push_back(ref_points_[num_of_points_ - 2].second);
  lower_bounds->push_back(ref_points_[num_of_points_ - 2].first);
  lower_bounds->push_back(ref_points_[num_of_points_ - 2].second);

  const auto& ref_point_xy_end = ref_points_[num_of_points_ - 1];
  upper_bounds->push_back(ref_point_xy_end.first);
  upper_bounds->push_back(ref_point_xy_end.second);
  lower_bounds->push_back(ref_point_xy_end.first);
  lower_bounds->push_back(ref_point_xy_end.second);


  // 保存A矩阵数据,导出至matlab分析
  /*
  FILE *upper_bounds_file = fopen("/home/wuqi/Data/QPdata/upper_bounds_1.txt","w");
  for (int i = 0; i < upper_bounds->size(); ++i){
      fprintf(upper_bounds_file, "%.17lf,\n", upper_bounds->at(i));
  }
  fclose(upper_bounds_file);

  FILE *lower_bounds_file = fopen("/home/wuqi/Data/QPdata/lower_bounds_1.txt","w");
  for (int i = 0; i < lower_bounds->size(); ++i){
      fprintf(lower_bounds_file, "%.17lf,\n", lower_bounds->at(i));
  }
  fclose(lower_bounds_file);
  */
}

/**
 * @brief 计算曲率约束的F'(Xref)
 *        曲率约束泰勒展开简化为线性约束，计算线性约束的不等式矩阵
 * @param F_diff_data    不等式矩阵的非零元素数据（稀疏矩阵csc表示）
 * @param F_diff_indices 不等式矩阵的非零元素行数据（稀疏矩阵csc表示）
 * @param F_diff_indptr  不等式矩阵的非零元素索引值（稀疏矩阵csc表示）
 * @return ** void
 */
void FemPosDeviationOsqpInterface::CalculateCurvatureConstraintMatrix(
    std::vector<c_float> *F_diff_data, std::vector<c_int> *F_diff_indices,
    std::vector<c_int> *F_diff_indptr) {

    std::vector<std::vector<std::pair<c_int, c_float>>> F_diff_matrix;
    F_diff_matrix.resize(num_of_variables_);
    // F_diff_matrix的第0列、第1列
    int col_half = 0;
    double F_diff_element = 0.0;

    F_diff_element = 2 * (ref_points_.at(0).first + ref_points_.at(2).first -
                          2 * ref_points_.at(1).first);
    F_diff_matrix.at(2 * col_half).emplace_back(1, F_diff_element);
    F_diff_element = 2 * (ref_points_.at(0).second + ref_points_.at(2).second -
                          2 * ref_points_.at(1).second);
    F_diff_matrix.at(2 * col_half + 1).emplace_back(1, F_diff_element);

    // F_diff_matrix的第2列、第3列
    col_half = 1;
    F_diff_element = -2 * 2 *
                      (ref_points_.at(0).first + ref_points_.at(2).first -
                      2 * ref_points_.at(1).first);
    F_diff_matrix.at(2 * col_half).emplace_back(1, F_diff_element);
    F_diff_element = 2 * (ref_points_.at(1).first + ref_points_.at(3).first -
                          2 * ref_points_.at(2).first);
    F_diff_matrix.at(2 * col_half).emplace_back(2, F_diff_element);
    F_diff_element = -2 * 2 *
                     (ref_points_.at(0).second + ref_points_.at(2).second -
                      2 * ref_points_.at(1).second);
    F_diff_matrix.at(2 * col_half + 1).emplace_back(1, F_diff_element);
    F_diff_element = 2 * (ref_points_.at(1).second + ref_points_.at(3).second -
                          2 * ref_points_.at(2).second);
    F_diff_matrix.at(2 * col_half + 1).emplace_back(2, F_diff_element);

    // F_diff_matrix的第4列 ~ 第n-5列，n为变量数量
    for (int col_half = 2; col_half < num_of_points_ - 2; ++col_half) {
        // 第 2 * col_half 列，x的偏导
        F_diff_element = 2 * (ref_points_.at((col_half - 1) - 1).first +
                              ref_points_.at((col_half - 1) + 1).first -
                              2 * ref_points_.at((col_half - 1)).first);
        F_diff_matrix.at(2 * col_half).emplace_back(col_half - 1, F_diff_element);

        F_diff_element = -2 * 2 *
                         (ref_points_.at(col_half - 1).first +
                          ref_points_.at(col_half + 1).first -
                          2 * ref_points_.at(col_half).first);
        F_diff_matrix.at(2 * col_half).emplace_back(col_half, F_diff_element);

        F_diff_element = 2 * (ref_points_.at((col_half + 1) - 1).first +
                              ref_points_.at((col_half + 1) + 1).first -
                              2 * ref_points_.at((col_half + 1)).first);
        F_diff_matrix.at(2 * col_half).emplace_back(col_half + 1, F_diff_element);

        // 第 2*col_half+1 列，y的偏导
        F_diff_element = 2 * (ref_points_.at((col_half - 1) - 1).second +
                              ref_points_.at((col_half - 1) + 1).second -
                              2 * ref_points_.at((col_half - 1)).second);
        F_diff_matrix.at(2 * col_half + 1)
            .emplace_back(col_half - 1, F_diff_element);

        F_diff_element = -2 * 2 *
                         (ref_points_.at(col_half - 1).second +
                          ref_points_.at(col_half + 1).second -
                          2 * ref_points_.at(col_half).second);
        F_diff_matrix.at(2 * col_half + 1)
            .emplace_back(col_half, F_diff_element);

        F_diff_element = 2 * (ref_points_.at((col_half + 1) - 1).second +
                              ref_points_.at((col_half + 1) + 1).second -
                              2 * ref_points_.at((col_half + 1)).second);
        F_diff_matrix.at(2 * col_half + 1)
            .emplace_back(col_half + 1, F_diff_element);
    }

    // F_diff_matrix的第n-4列 ~ 第n-3列，n为变量数量
    col_half = num_of_points_ - 2;
    F_diff_element = 2 * (ref_points_.at((col_half - 1) - 1).first +
                          ref_points_.at((col_half - 1) + 1).first -
                          2 * ref_points_.at((col_half - 1)).first);
    F_diff_matrix.at(2 * col_half)
        .emplace_back(num_of_points_ - 3, F_diff_element);

    F_diff_element = -2 * 2 *
                     (ref_points_.at((col_half) - 1).first +
                      ref_points_.at((col_half) + 1).first -
                      2 * ref_points_.at((col_half)).first);
    F_diff_matrix.at(2 * col_half)
        .emplace_back(num_of_points_ - 2, F_diff_element);

    F_diff_element = 2 * (ref_points_.at((col_half - 1) - 1).second +
                          ref_points_.at((col_half - 1) + 1).second -
                          2 * ref_points_.at((col_half - 1)).second);
    F_diff_matrix.at(2 * col_half + 1)
        .emplace_back(num_of_points_ - 3, F_diff_element);

    F_diff_element = -2 * 2 *
                     (ref_points_.at((col_half) - 1).second +
                      ref_points_.at((col_half) + 1).second -
                      2 * ref_points_.at((col_half)).second);
    F_diff_matrix.at(2 * col_half + 1)
        .emplace_back(num_of_points_ - 2, F_diff_element);

    // F_diff_matrix的第n-2列 ~ 第n-1列，n为变量数量
    col_half = num_of_points_ - 1;
    F_diff_element = 2 * (ref_points_.at((col_half - 1) - 1).first +
                          ref_points_.at((col_half - 1) + 1).first -
                          2 * ref_points_.at((col_half - 1)).first);
    F_diff_matrix.at(2 * col_half)
        .emplace_back(num_of_points_ - 2, F_diff_element);

    F_diff_element = 2 * (ref_points_.at((col_half - 1) - 1).second +
                          ref_points_.at((col_half - 1) + 1).second -
                          2 * ref_points_.at((col_half - 1)).second);
    F_diff_matrix.at(2 * col_half + 1)
        .emplace_back(num_of_points_ - 2, F_diff_element);

    // 至此，F_diff_matrix矩阵为(n/2)-1行 × n列，n为变量数量.
    // 将F_diff_matrix矩阵补充为(n/2)行 × n列，n为变量数量,第(n/2)行全为0.
    F_diff_matrix.at(2 * col_half + 1).emplace_back(num_of_points_ - 1, 0);
    // F_diff_matrix矩阵第一行全为 0 .
    

    int col_num = 2 * num_of_points_;
    int ind_F_diff = 0;
    for (int i = 0; i < col_num; ++i) {
        F_diff_indptr->push_back(ind_F_diff);
        for (const auto &row_data_pair : F_diff_matrix[i]) {
            F_diff_data->push_back(row_data_pair.second * 100000 * 1.0e5);
            F_diff_indices->push_back(row_data_pair.first);
            ++ind_F_diff;
        }
    }
    F_diff_indptr->push_back(ind_F_diff);

    /*
    // 保存F_diff矩阵csc matrix indptr数据,导出至matlab分析
    FILE *F_diff_indptr_file = fopen("/home/wuqi/Data/QPdata/F_diff_indptr.txt","w");
    for (int i = 0; i < F_diff_indptr->size(); ++i){
        fprintf(F_diff_indptr_file, "%d,\n", F_diff_indptr->at(i));
    }
    fclose(F_diff_indptr_file);

    // 保存F_diff矩阵csc matrix data数据,导出至matlab分析
    FILE *F_diff_data_file = fopen("/home/wuqi/Data/QPdata/F_diff_data.txt","w");
    for (int i = 0; i < F_diff_data->size(); ++i){
        fprintf(F_diff_data_file, "%.17lf,\n", F_diff_data->at(i));
    }
    fclose(F_diff_data_file);

    // 保存F_diff矩阵csc matrix indices数据,导出至matlab分析
    FILE *F_diff_indices_file = fopen("/home/wuqi/Data/QPdata/F_diff_indices.txt","w");
    for (int i = 0; i < F_diff_indices->size(); ++i){
        fprintf(F_diff_indices_file, "%d,\n", F_diff_indices->at(i));
    }
    fclose(F_diff_indices_file);
    */
}

/**
 * @brief FemPosDeviationOsqpInterface::CalculateEntireConstraintMatrix
 *        计算全部的约束矩阵，将A矩阵与F_diff矩阵上下合并为entire矩阵
 * @param A_data
 * @param A_indices
 * @param A_indptr
 * @param F_diff_data
 * @param F_diff_indices
 * @param F_diff_indptr
 * @param Entire_data
 * @param Entire_indices
 * @param Entire_indptr
 */
void FemPosDeviationOsqpInterface::CalculateEntireConstraintMatrix(
    const std::vector<c_float> *A_data, const std::vector<c_int> *A_indices,
    const std::vector<c_int> *A_indptr, const std::vector<c_float> *F_diff_data,
    const std::vector<c_int> *F_diff_indices, 
    const std::vector<c_int> *F_diff_indptr,std::vector<c_float> *Entire_data, 
    std::vector<c_int> *Entire_indices,std::vector<c_int> *Entire_indptr) {

    c_int ind_Entire = 0;
    c_int column = num_of_variables_;

    // 以矩阵的列为基础，遍历每一列，计算对应的元素值entire_data、元素行数entire_indices
    // 记录每一列的元素个数entire_indptr
    for (int j = 1; j < column + 1; j++) {
        Entire_indptr->push_back(ind_Entire);

        // 提取矩阵A中的data、indices，计算indptr
        int row_index_start = A_indptr->at(j - 1);
        int row_index_end = A_indptr->at(j);
        for (int row_index = row_index_start; row_index < row_index_end; row_index++) {
            Entire_data->push_back(A_data->at(row_index));
            Entire_indices->push_back(A_indices->at(row_index));
            ind_Entire++;
        }

        // A矩阵的行数
        int row_A = num_of_variables_;

        // 提取矩阵F_diff中的data、indices，计算indptr
        row_index_start = F_diff_indptr->at(j - 1);
        row_index_end = F_diff_indptr->at(j);
        for (int row_index = row_index_start; row_index < row_index_end; row_index++) {
            Entire_data->push_back(F_diff_data->at(row_index));
            // 考虑A矩阵的行数，A在上，F_diff在下
            Entire_indices->push_back(F_diff_indices->at(row_index) + row_A);
            ind_Entire++;
        }
    }

    Entire_indptr->push_back(ind_Entire);

    /*
    // 保存Entire矩阵csc_matrix indptr数据,导出至matlab分析
    FILE *Entire_indptr_file = fopen("/home/wuqi/Data/QPdata/Entire_indptr.txt","w");
    for (int i = 0; i < Entire_indptr->size(); ++i){
        fprintf(Entire_indptr_file, "%d,\n", Entire_indptr->at(i));
    }
    fclose(Entire_indptr_file);

    // 保存Entire矩阵csc_matrix data数据,导出至matlab分析
    FILE *Entire_data_file = fopen("/home/wuqi/Data/QPdata/Entire_data.txt","w");
    for (int i = 0; i < Entire_data->size(); ++i){
        fprintf(Entire_data_file, "%.17lf,\n", Entire_data->at(i));
    }
    fclose(Entire_data_file);

    // 保存Entire矩阵csc_matrix indices数据,导出至matlab分析
    FILE *Entire_indices_file = fopen("/home/wuqi/Data/QPdata/Entire_indices.txt","w");
    for (int i = 0; i < Entire_indices->size(); ++i){
        fprintf(Entire_indices_file, "%d,\n", Entire_indices->at(i));
    }
    fclose(Entire_indices_file);
    */
}

/**
 * @brief FemPosDeviationOsqpInterface::CalculateCurvatureConstraintBounds
 *        计算曲率约束条件的边界
 * @param s_delta           路径点间距
 * @param curvature_constraint 曲率约束值
 * @param lower_bounds
 * @param upper_bounds
 */
void FemPosDeviationOsqpInterface::CalculateCurvatureConstraintBounds(
    double s_delta, double curvature_constraint,
    std::vector<c_float> *lower_bounds, std::vector<c_float> *upper_bounds) {

    // struct define.h 定义M_INF 99999999
    // 第 0 行
    upper_bounds->push_back(M_INF);
    lower_bounds->push_back(-M_INF);

    // 第 1 行 ~ 第 n-2 行（含），n为路径点数量
    for (int i = 1; i < num_of_points_ - 1; i++) {
        double x_i_minus_1 = ref_points_.at(i - 1).first;
        double x_i = ref_points_.at(i).first;
        double x_i_plus_1 = ref_points_.at(i + 1).first;

        double y_i_minus_1 = ref_points_.at(i - 1).second;
        double y_i = ref_points_.at(i).second;
        double y_i_plus_1 = ref_points_.at(i + 1).second;

        double F_Xref = (x_i_minus_1 + x_i_plus_1 - 2 * x_i) *
                        (x_i_minus_1 + x_i_plus_1 - 2 * x_i) +
                        (y_i_minus_1 + y_i_plus_1 - 2 * y_i) *
                        (y_i_minus_1 + y_i_plus_1 - 2 * y_i);

        double F_diff_multi_Xref;
        CalculateFdiffXrefMultiXref(x_i_minus_1, x_i, x_i_plus_1, y_i_minus_1, y_i,
                                    y_i_plus_1, F_diff_multi_Xref);

        double upper_bounds_i = ((s_delta * s_delta) * curvature_constraint) *
                                ((s_delta * s_delta) * curvature_constraint) -
                                F_Xref + F_diff_multi_Xref;

        upper_bounds->push_back(upper_bounds_i * 100000 * 1.0e5);
        lower_bounds->push_back(-M_INF);
    }

    // 曲率约束边界 n-1 行
    // 与曲率约束矩阵 F_diff_matrix 尺寸保持一致
    // 曲率约束矩阵 F_diff_matrix 的尺寸为 n行 × 2n列，n为路径点数量
    upper_bounds->push_back(M_INF);
    lower_bounds->push_back(-M_INF);

    /*
    // 保存upper_bounds(b_matrix)数据,导出至matlab分析
    FILE *upper_bounds_file = fopen("/home/wuqi/Data/QPdata/b_matrix.txt","w");
    for (int i = 0; i < upper_bounds->size(); ++i){
        fprintf(upper_bounds_file, "%.17lf,\n", upper_bounds->at(i));
    }
    fclose(upper_bounds_file);
    */
}

void FemPosDeviationOsqpInterface::CalculateFdiffXrefMultiXref(
    double x_i_minus_1, double x_i, double x_i_plus_1,double y_i_minus_1, 
    double y_i, double y_i_plus_1,double &F_diff_multi_Xref) {

    // 计算x方向的偏导数
    double parti_deriv_x_i_minus_1 = 2 * (x_i_minus_1 + x_i_plus_1 - 2 * x_i);
    double parti_deriv_x_i = -2 * 2 * (x_i_minus_1 + x_i_plus_1 - 2 * x_i);
    double parti_deriv_x_i_plus_1 = 2 * (x_i_minus_1 + x_i_plus_1 - 2 * x_i);

    // 计算y方向的偏导数
    double parti_deriv_y_i_minus_1 = 2 * (y_i_minus_1 + y_i_plus_1 - 2 * y_i);
    double parti_deriv_y_i = -2 * 2 * (y_i_minus_1 + y_i_plus_1 - 2 * y_i);
    double parti_deriv_y_i_plus_1 = 2 * (y_i_minus_1 + y_i_plus_1 - 2 * y_i);

    // 计算F'(Xref) * Xref
    F_diff_multi_Xref =
        parti_deriv_x_i_minus_1 * x_i_minus_1 +
        parti_deriv_x_i * x_i +
        parti_deriv_x_i_plus_1 * x_i_plus_1 +
        parti_deriv_y_i_minus_1 * y_i_minus_1 +
        parti_deriv_y_i * y_i +
        parti_deriv_y_i_plus_1 * y_i_plus_1;
}

/**
 * @brief FemPosDeviationOsqpInterface::CalculateEntireConstraintBounds
 *        将A边界向量bounds_A与F_diff边界向量bounds_F_diff
 *        合并为一个边界向量bounds_entire
 * @param lower_bounds_A
 * @param upper_bounds_A
 * @param lower_bounds_F_diff
 * @param upper_bounds_F_diff
 * @param lower_bounds_entire
 * @param upper_bounds_entire
 */
void FemPosDeviationOsqpInterface::CalculateEntireConstraintBounds(
    const std::vector<c_float> *lower_bounds_A,
    const std::vector<c_float> *upper_bounds_A,
    const std::vector<c_float> *lower_bounds_F_diff,
    const std::vector<c_float> *upper_bounds_F_diff,
    std::vector<c_float> *lower_bounds_entire,
    std::vector<c_float> *upper_bounds_entire) {

    // 合并A矩阵的边界
    for (size_t i = 0; i < lower_bounds_A->size(); i++) {
        lower_bounds_entire->push_back(lower_bounds_A->at(i));
        upper_bounds_entire->push_back(upper_bounds_A->at(i));
    }

    // 合并F_diff矩阵的边界
    for (size_t i = 0; i < lower_bounds_F_diff->size(); i++) {
        lower_bounds_entire->push_back(lower_bounds_F_diff->at(i));
        upper_bounds_entire->push_back(upper_bounds_F_diff->at(i));
    }

    /*
    // 保存upper_bounds_entire路径点数据,导出至matlab分析
    FILE *upper_bounds_entire_file = fopen("/home/wuqi/Data/QPdata/upper_bounds_entire_1.txt","w");
    for (int i = 0; i < upper_bounds_entire->size(); ++i){
        fprintf(upper_bounds_entire_file, "%.17lf,\n", upper_bounds_entire->at(i));
    }
    fclose(upper_bounds_entire_file);

    // 保存lower_bounds_entire路径点数据,导出至matlab分析
    FILE *lower_bounds_entire_file = fopen("/home/wuqi/Data/QPdata/lower_bounds_entire_1.txt","w");
    for (int i = 0; i < lower_bounds_entire->size(); ++i){
        fprintf(lower_bounds_entire_file, "%.17lf,\n", lower_bounds_entire->at(i));
    }
    fclose(lower_bounds_entire_file);
    */
}


//
void FemPosDeviationOsqpInterface::SetPrimalWarmStart(
    std::vector<c_float>* primal_warm_start) {
  // CHECK_EQ(ref_points_.size(), static_cast<size_t>(num_of_points_));
  for (const auto& ref_point_xy : ref_points_) {
    primal_warm_start->push_back(ref_point_xy.first);
    primal_warm_start->push_back(ref_point_xy.second);
  }
}

bool FemPosDeviationOsqpInterface::OptimizeWithOsqp(
    const size_t kernel_dim, const size_t num_affine_constraint,
    std::vector<c_float>* P_data, std::vector<c_int>* P_indices,
    std::vector<c_int>* P_indptr, std::vector<c_float>* A_data,
    std::vector<c_int>* A_indices, std::vector<c_int>* A_indptr,
    std::vector<c_float>* lower_bounds, std::vector<c_float>* upper_bounds,
    std::vector<c_float>* q, std::vector<c_float>* primal_warm_start,
    OSQPData* data, OSQPWorkspace** work, OSQPSettings* settings) {
  // CHECK_EQ(lower_bounds->size(), upper_bounds->size());

  data->n = kernel_dim;
  data->m = num_affine_constraint;
  data->P = csc_matrix(data->n, data->n, P_data->size(), P_data->data(),
                       P_indices->data(), P_indptr->data());
  data->q = q->data();
  data->A = csc_matrix(data->m, data->n, A_data->size(), A_data->data(),
                       A_indices->data(), A_indptr->data());
  data->l = lower_bounds->data();
  data->u = upper_bounds->data();

  // *work = osqp_setup(data, settings);
  osqp_setup(work, data, settings);

  osqp_warm_start_x(*work, primal_warm_start->data());

  // Solve Problem
  osqp_solve(*work);

  auto status = (*work)->info->status_val;

  if (status < 0) {
    // AERROR << "failed optimization status:\t" << (*work)->info->status;
    return false;
  }

  if (status != 1 && status != 2) {
    // AERROR << "failed optimization status:\t" << (*work)->info->status;
    return false;
  }

  return true;
}

}  // namespace common
}  // namespace osqpplanning
