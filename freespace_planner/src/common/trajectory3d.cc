#include <iostream>
#include <cmath>
#include <vector>
#include "trajectory3d.h"
// #include "logger/log.h"
using namespace std;
namespace Planning {

// Path::Path(const std::vector<Trajectory3d>& trajectorys) {
// }

// PathInfo& Path::GetPath() {
//     return path_;
// }

// int Path::Prev(int at) {
//     return at == 0 ? path_.num_trajectorys_ - 1 : at - 1;
// }

// int Path::Next(int at) {
//     return at >= path_.num_trajectorys_ - 1 ? 0 : at + 1;
// }

// 生成path
// PathInfo Path::GeneratePath(const std::vector<Trajectory3d>& trajectorys) {
//     path_.Init();
//     // path中轨迹点数量
//     path_.num_trajectorys_ = trajectorys.size();
//     // 判断轨迹点是否为空
//     if (path_.num_trajectorys_ < 1)
//         return path_;

//     Trajectory3d trj;
//     double length = 0.0f;
//     // 遍历轨迹点，赋值并计算s值
//     for (int i = 0; i < path_.num_trajectorys_; ++i) {
//         trj = trajectorys.at(i);
//         trj.set_id(i);
//         // 若为第一个轨迹点，则s=0.0
//         if (0 == i) {
//             trj.set_s(0.0);
//             path_.trajectorys_.push_back(trj);
//             continue;
//         }
//         // 计算s值
//         length += DistanceTo(trajectorys.at(i - 1), trajectorys.at(i));
//         trj.set_s(length);
//         path_.trajectorys_.push_back(trj);
//     }
//     // path长度
//     path_.length_ = length;
//     // 计算曲率
//     // 几何法计算曲率
//     // CircumcircleCalcKappa();
//     // 估算曲率
//     // ApproximateCalcKappa();
//     // 多项式计算曲率
//     // PolynomialCalcKappa();
//     // 连续函数曲率
//     // FormulaCalcKappa();
//     // 向量计算曲率
//     // VectorMethodCalcKappa();
//     return path_;
// }

// // 计算两个轨迹点的距离
// double Path::DistanceTo(const Trajectory3d& other, const Trajectory3d& another) {
//     double dx = another.x() - other.x();
//     double dy = another.y() - other.y();
//     return sqrt(dx * dx + dy * dy);
// }

// // 中值滤波
// double Path::MeanFilter(int index, int num) {
//     float average = 0.0f;
//     int index_temp = std::max(0, std::min(path_.num_trajectorys_, index + num));
//     int num_temp = 0;
//     float iCurvature;
//     for (int i = index; i < index_temp; ++i) {
//         iCurvature = GetElement(path_.trajectorys_, index).kappa();
//         average += iCurvature;
//         num_temp++;
//     }
//     average /= std::max(1, num_temp);
//     return average;
// }

// // 近似计算曲率
// void Path::ApproximateCalcKappa() {
//     // 如果轨迹点数量小于等于ApproximateCalcKappaPoints，则曲率为0
//     if (path_.num_trajectorys_ <= ApproximateCalcKappaPoints) {
//         for (int k = 0; k < path_.num_trajectorys_; ++k)
//             GetElement(path_.trajectorys_, k).set_approximate_calc_kappa(0.0);
//         return;
//     }
//     // 遍历轨迹点，计算曲率
//     double curvature = 0.0;
//     for (int i = 0; i < path_.num_trajectorys_; ++i) {
//         double head_temp = 0.0;
//         double length_temp = 0.0;
//         if (i < path_.num_trajectorys_ - ApproximateCalcKappaPoints) {
//             // 计算后一个轨迹点与前一个轨迹点的航向差
//             for (int j = i; j < i + ApproximateCalcKappaPoints; ++j) {
//                 // 将航向角从[0, 2π]转换至[-π, π]
//                 head_temp += math::NormalizeAngle(GetElement(path_.trajectorys_, j + 1).theta() - math::NormalizeAngle(GetElement(path_.trajectorys_, j).theta()));
//             }
//             head_temp = math::NormalizeAngle(head_temp);
//             // 计算曲率
//             curvature = head_temp / (GetElement(path_.trajectorys_, i + ApproximateCalcKappaPoints).s() - GetElement(path_.trajectorys_, i).s());
//             GetElement(path_.trajectorys_, i).set_approximate_calc_kappa(curvature);
//         }
//     }
//     // 遍历轨迹点，中值滤波
//     // double temp_kappa = 0.0;
//     // for (int path_i = 0; path_i < path_.num_trajectorys_; ++path_i) {
//     //     // 中值滤波
//     //     temp_kappa = MeanFilter(path_i, 5);
//     //     GetElement(path_.trajectorys_, path_i).set_approximate_calc_kappa(temp_kappa);
//     // }
// }

// // 外接圆计算曲率
// void Path::CircumcircleCalcKappa() {
//     // 如果轨迹点数量小于等于ApproximateCalcKappaPoints，则曲率为0
//     if (path_.num_trajectorys_ <= CircumcircleCalcKappaPoints) {
//         for (int k = 0; k < path_.num_trajectorys_; ++k)
//             GetElement(path_.trajectorys_, k).set_kappa(0.0);
//         return;
//     }
//     // 遍历轨迹点，计算曲率
//     for (int i = CircumcircleCalcKappaPoints; i < path_.num_trajectorys_ - CircumcircleCalcKappaPoints; ++i) {
//         // 点的顺序为ABC，计算B点的曲率
//         math::Vec2d point_a(GetElement(path_.trajectorys_, i - CircumcircleCalcKappaPoints).x(), GetElement(path_.trajectorys_, i - CircumcircleCalcKappaPoints).y());
//         math::Vec2d point_b(GetElement(path_.trajectorys_, i).x(), GetElement(path_.trajectorys_, i).y());
//         math::Vec2d point_c(GetElement(path_.trajectorys_, i + CircumcircleCalcKappaPoints).x(), GetElement(path_.trajectorys_, i + CircumcircleCalcKappaPoints).y());
//         // 分别计算两点间距离
//         double dis_ab = point_a.DistanceTo(point_b);
//         double dis_bc = point_b.DistanceTo(point_c);
//         double dis_ac = point_a.DistanceTo(point_c);
//         // 计算cosb
//         double cosb = (dis_ab * dis_ab + dis_bc * dis_bc - dis_ac * dis_ac) / (2.0 * dis_ab * dis_bc);
//         // 计算sinb , 1.0 - cosb*cosb会出现-0.0，所以取绝对值
//         double sinb = sqrt(std::abs(1.0 - cosb * cosb));

//         // 计算曲率的正负
//         double symbol = math::CrossProd(point_a, point_b, point_c);

//         int sign = 0;
//         if (symbol >= 0.0)
//             sign = 1;
//         else
//             sign = -1;

//         double kappa = 2 * sinb / dis_ac * sign;
//         GetElement(path_.trajectorys_, i).set_kappa(kappa);

//         // 计算首尾的曲率
//         if (i == CircumcircleCalcKappaPoints) {
//             for (int j = 0; j < CircumcircleCalcKappaPoints; ++j) {
//                 GetElement(path_.trajectorys_, j).set_kappa(kappa);
//             }
//         } else if (i == path_.num_trajectorys_ - CircumcircleCalcKappaPoints - 1) {
//             for (int k = path_.num_trajectorys_ - CircumcircleCalcKappaPoints; k < path_.num_trajectorys_; ++k) {
//                 GetElement(path_.trajectorys_, k).set_kappa(kappa);
//             }
//         }
//     }
//     // 遍历轨迹点，中值滤波
//     // double temp_kappa = 0.0;
//     // for (int path_i = 0; path_i < path_.num_trajectorys_; ++path_i) {
//     //     // 中值滤波
//     //     temp_kappa = MeanFilter(path_i, 5);
//     //     GetElement(path_.trajectorys_, path_i).set_kappa(temp_kappa);
//     // }
// }

// // 多项式计算曲率
// void Path::PolynomialCalcKappa() {
//     // 如果轨迹点数量小于等于ApproximateCalcKappaPoints，则曲率为0
//     if (path_.num_trajectorys_ <= CircumcircleCalcKappaPoints) {
//         for (int k = 0; k < path_.num_trajectorys_; ++k)
//             GetElement(path_.trajectorys_, k).set_polynomial_calc_kappa(0.0);
//         return;
//     }
//     // 遍历轨迹点，计算曲率
//     for (int i = CircumcircleCalcKappaPoints; i < path_.num_trajectorys_ - CircumcircleCalcKappaPoints; ++i) {
//         // 点的顺序为ABC，计算B点的曲率
//         math::Vec2d point_a(GetElement(path_.trajectorys_, i - CircumcircleCalcKappaPoints).x(), GetElement(path_.trajectorys_, i - CircumcircleCalcKappaPoints).y());
//         math::Vec2d point_b(GetElement(path_.trajectorys_, i).x(), GetElement(path_.trajectorys_, i).y());
//         math::Vec2d point_c(GetElement(path_.trajectorys_, i + CircumcircleCalcKappaPoints).x(), GetElement(path_.trajectorys_, i + CircumcircleCalcKappaPoints).y());
//         // ab、bc距离
//         double ta = point_a.DistanceTo(point_b);
//         double tb = 0.0;
//         double tc = point_b.DistanceTo(point_c);
//         // 多项式系数
//         double a1 = 0.0, a2 = 0.0, a3 = 0.0;
//         double b1 = 0.0, b2 = 0.0, b3 = 0.0;
//         /*
//          * point_a.x() = a1 + a2*ta + a3*ta*ta;
//          * point_b.x() = a1;
//          * point_c.x() = a1 + a2*tb + a3*tb*tb;
//          * point_a.y() = b1 + b2*ta + b3*ta*ta;
//          * point_b.y() = b1;
//          * point_c.y() = b1 + b2*tb + b3*tb*tb;
//          */
//         a1 = point_b.x();
//         a2 = (point_c.x() - a1 - a3*tc*tc) / (tc);
//         a3 = (point_a.x() - a1 - a2*ta) / (ta*ta);
//         b1 = point_b.y();
//         b2 = (point_c.y() - b1 - b3*tc*tc) / (tc);
//         b3 = (point_a.y() - b1 - b2*ta) / (ta*ta);

//         // 参数方程求导
//         double xd = a2 + 2*a3*ta;
//         double xdd = 2*a3;
//         double yd = b2 + 2*b3*ta;
//         double ydd = 2*b3;

//         double kappa = (xd*ydd - xdd*yd) / pow(xd*xd + yd*yd, 1.5);
//         GetElement(path_.trajectorys_, i).set_polynomial_calc_kappa(kappa);

//         // 计算首尾的曲率
//         if (i == CircumcircleCalcKappaPoints) {
//             for (int j = 0; j < CircumcircleCalcKappaPoints; ++j) {
//                 GetElement(path_.trajectorys_, j).set_polynomial_calc_kappa(kappa);
//             }
//         } else if (i == path_.num_trajectorys_ - CircumcircleCalcKappaPoints - 1) {
//             for (int k = path_.num_trajectorys_ - CircumcircleCalcKappaPoints; k < path_.num_trajectorys_; ++k) {
//                 GetElement(path_.trajectorys_, k).set_polynomial_calc_kappa(kappa);
//             }
//         }
//     }
// }

// // 向量法计算曲率
// void Path::VectorMethodCalcKappa() {
//     // 计算delta s x delta s
//     double total_length = 0.0;
//     double count = 0.0;
//     for (int i = 0; i < path_.num_trajectorys_ - VectorMethodCalcKappaPoints; ++i) {
//         const auto& pre_point = path_.trajectorys_.at(i);
//         const auto& cur_point = path_.trajectorys_.at(i + VectorMethodCalcKappaPoints);
//         total_length += std::sqrt((pre_point.x() - cur_point.x()) * (pre_point.x() - cur_point.x()) +
//                                   (pre_point.y() - cur_point.y()) * (pre_point.y() - cur_point.y()));
//         count += 1.0;
//     }
//     double average_interval_length = total_length / count;
//     double interval_sqr = average_interval_length * average_interval_length;

//     for (int i = VectorMethodCalcKappaPoints; i < path_.num_trajectorys_ - VectorMethodCalcKappaPoints; ++i) {
//         double x_f = path_.trajectorys_.at(i - VectorMethodCalcKappaPoints).x();
//         double x_m = path_.trajectorys_.at(i).x();
//         double x_l = path_.trajectorys_.at(i + VectorMethodCalcKappaPoints).x();
//         double y_f = path_.trajectorys_.at(i - VectorMethodCalcKappaPoints).y();
//         double y_m = path_.trajectorys_.at(i).y();
//         double y_l = path_.trajectorys_.at(i + VectorMethodCalcKappaPoints).y();

//         double dis = sqrt((-2.0 * x_m + x_f + x_l) * (-2.0 * x_m + x_f + x_l) +
//                           (-2.0 * y_m + y_f + y_l) * (-2.0 * y_m + y_f + y_l));

//         // 计算曲率的正负方向
//         math::Vec2d point_a(GetElement(path_.trajectorys_, i - VectorMethodCalcKappaPoints).x(), GetElement(path_.trajectorys_, i - VectorMethodCalcKappaPoints).y());
//         math::Vec2d point_b(GetElement(path_.trajectorys_, i).x(), GetElement(path_.trajectorys_, i).y());
//         math::Vec2d point_c(GetElement(path_.trajectorys_, i + VectorMethodCalcKappaPoints).x(), GetElement(path_.trajectorys_, i + VectorMethodCalcKappaPoints).y());
//         double symbol = math::CrossProd(point_a, point_b, point_c);

//         int sign = 0;
//         if (symbol >= 0.0)
//             sign = 1;
//         else
//             sign = -1;

//         double kappa = (dis / interval_sqr) * sign;

//         GetElement(path_.trajectorys_, i).set_vector_method_calc_kappa(kappa);

//         // 计算首尾的曲率
//         if (i == VectorMethodCalcKappaPoints) {
//             for (int j = 0; j < VectorMethodCalcKappaPoints; ++j) {
//                 GetElement(path_.trajectorys_, j).set_vector_method_calc_kappa(kappa);
//             }
//         } else if (i == path_.num_trajectorys_ - VectorMethodCalcKappaPoints - 1) {
//             for (int k = path_.num_trajectorys_ - VectorMethodCalcKappaPoints; k < path_.num_trajectorys_; ++k) {
//                 GetElement(path_.trajectorys_, k).set_vector_method_calc_kappa(kappa);
//             }
//         }
//     }
// }

// //生成log
// save_log_->initLog();
// for (int i = 0; i < path_.num_trajectorys_; i++) {
//     std::map<string, string> save_log;
//     save_log["001id"] = path_.trajectorys_[i].id();
//     save_log["002utm_x"] = to_string_with_precision(path_.trajectorys_[i].x());
//     save_log["003utm_y"] = to_string_with_precision(path_.trajectorys_[i].y());
//     save_log["004航向"] = path_.trajectorys_[i].theta();
//     save_log["005曲率"] = path_.trajectorys_[i].kappa();
//     save_log["006s值"] = path_.trajectorys_[i].s();
//     save_log["007连续函数曲率"] = path_.trajectorys_[i].formula_calc_kappa();
//     save_log["008多项式计算曲率"] = path_.trajectorys_[i].polynomial_calc_kappa();
//     save_log["009估算曲率"] = path_.trajectorys_[i].approximate_calc_kappa();
//     save_log["010向量曲率"] = path_.trajectorys_[i].vector_method_calc_kapp();
//     save_log_->saveLog(save_log);
// }

// //取y = x^2或者 y = sinx函数的离散点
// void Path::GenDiscretePoints(std::vector<Trajectory3d> &trjs) {
//     std::vector<Trajectory3d> discrete_points;
//     Trajectory3d trj;
    
//     //将y=x^2离散化[0,4]每两个轨迹点间隔0.02
//     //for (double x = 0.0; x <= 4.0;x+=0.02) {
//     //    trj.set_x(x);
//     //    trj.set_y(x*x);
//     //    discrete_points.push_back(trj);
//     //}
    
//     //将y=sinx离散化[0,4]每两个轨迹点间隔0.02
//     for (double x = -3.14/2;x <= 3.14/2;x+=0.02) {
//         trj.set_x(x);
//         trj.set_y(std::sin(x));
//         discrete_points.push_back(trj);
//     }
    
//     //遍历轨迹集合,计算航向
//     //轨迹点数量不满足要求
//     if (discrete_points.size() < 2) {
//         continue;
//     }
    
//     //遍历轨迹点
//     for (int p = 0; p < discrete_points.size()-1; p++) {
//         double dx = discrete_points.at(p+1).x() - discrete_points.at(p).x();
//         double dy = discrete_points.at(p+1).y() - discrete_points.at(p).y();
//         discrete_points.at(p).set_theta(std::atan2(dy, dx));
//     }
//     discrete_points.back().set_theta(discrete_points.at(p-1).theta());
//     trjs.assign(discrete_points.begin(), discrete_points.end());
// } 

// // 通过公式计算曲率，只适用于连续函数，默认计算y=x^2函数的曲率
// void Path::FormulaCalcKappa() {
//     // y = x^2计算曲率
//     for (int i = 0; i < path_.num_trajectorys_; ++i) {
//         double xd2 = pow(GetElement(path_.trajectorys_, i).x() * 2, 2);
//         double curvature = 2.0 / pow(1.0 + xd2, 1.5);
//         GetElement(path_.trajectorys_, i).set_formula_calc_kappa(curvature);
//         // cout << "Curvature = " << curvature << endl;
//     }
//     // y = sinx计算曲率
//     for (int i = 0; i < path_.num_trajectorys_; ++i) {
//         // 一阶导数的平方
//         double xd2 = pow(std::cos(GetElement(path_.trajectorys_, i).x()), 2);
//         // 二阶导数的绝对值
//         // double xdd = std::abs(-std::sin(GetElement(path_.trajectorys_, i).x())); // 取绝对值，则曲率都为大于0
//         double xdd = -std::sin(GetElement(path_.trajectorys_, i).x());
//         double curvature = xdd / pow(1.0 + xd2, 1.5);
//         GetElement(path_.trajectorys_, i).set_formula_calc_kappa(curvature);
//     }
// }

} // namespace Planning
