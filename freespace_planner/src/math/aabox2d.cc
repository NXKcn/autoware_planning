#include <algorithm>
#include <cmath>

#include "math_utils.h"
#include "aabox2d.h"

namespace math {

namespace {
  struct DebugStringFormatter {
    template <class T>
    void operator()(std::string *out,const T & t) const {
      out->append(t.DebugString());
    }
  };
}

AABox2d::AABox2d(const Vec2d &center, const double length, const double width)
    : center_(center),
      length_(length),
      width_(width),
      half_length_(length / 2.0),
      half_width_(width / 2.0) {
  InitCorners();
}

AABox2d::AABox2d(const Vec2d &one_corner, const Vec2d &opposite_corner)
    : AABox2d((one_corner + opposite_corner) / 2.0,
              std::abs(one_corner.x() - opposite_corner.x()),
              std::abs(one_corner.y() - opposite_corner.y())) {}

AABox2d::AABox2d(const std::vector<Vec2d> &points) {
  double min_x = points[0].x();
  double max_x = points[0].x();
  double min_y = points[0].y();
  double max_y = points[0].y();
  for (const auto &point : points) {
    min_x = std::min(min_x, point.x());
    max_x = std::max(max_x, point.x());
    min_y = std::min(min_y, point.y());
    max_y = std::max(max_y, point.y());
  }

  center_ = {(min_x + max_x) / 2.0, (min_y + max_y) / 2.0};
  length_ = max_x - min_x;
  width_ = max_y - min_y;
  half_length_ = length_ / 2.0;
  half_width_ = width_ / 2.0;
  InitCorners();
}

void AABox2d::InitCorners(){
  corners_.clear();
  // 右上角
  corners_.emplace_back(center_.x() + half_length_, center_.y() - half_width_);
  // 左上角
  corners_.emplace_back(center_.x() + half_length_, center_.y() + half_width_);
  // 左下角
  corners_.emplace_back(center_.x() - half_length_, center_.y() + half_width_);
  // 右下角
  corners_.emplace_back(center_.x() - half_length_, center_.y() - half_width_);
}

void AABox2d::GetAllCorners(std::vector<Vec2d> *const corners) const {
  if (corners == nullptr) {
    return;
  }
  *corners = corners_;
}

std::vector<Vec2d> AABox2d::GetAllCorners() const {return corners_;}
// 判断点point是否在aabb内
bool AABox2d::IsPointIn(const Vec2d &point) const {
  return std::abs(point.x() - center_.x()) <= half_length_ + kMathEpsilon &&
         std::abs(point.y() - center_.y()) <= half_width_ + kMathEpsilon;
}
// 判断点point是否在aabb的边界上
bool AABox2d::IsPointOnBoundary(const Vec2d &point) const {
  const double dx = std::abs(point.x() - center_.x());
  const double dy = std::abs(point.y() - center_.y());
  return (std::abs(dx - half_length_) <= kMathEpsilon &&
          dy <= half_width_ + kMathEpsilon) ||
         (std::abs(dy - half_width_) <= kMathEpsilon &&
          dx <= half_length_ + kMathEpsilon);
}
// 点point和中心点连线，计算点point到交点（连线和aabb的交点）的距离
double AABox2d::DistanceTo(const Vec2d &point) const {
  const double dx = std::abs(point.x() - center_.x()) - half_length_;
  const double dy = std::abs(point.y() - center_.y()) - half_width_;
  if (dx <= 0.0) {
    return std::max(0.0, dy);
  }
  if (dy <= 0.0) {
    return dx;
  }
  return hypot(dx, dy);
}

// 两个aabb的中心点连线，计算连线和两个aabb交点的距离
double AABox2d::DistanceTo(const AABox2d &box) const {
  const double dx =
      std::abs(box.center_x() - center_.x()) - box.half_length() - half_length_;
  const double dy =
      std::abs(box.center_y() - center_.y()) - box.half_width() - half_width_;
  if (dx <= 0.0) {
    return std::max(0.0, dy);
  }
  if (dy <= 0.0) {
    return dx;
  }
  return hypot(dx, dy);
}
// 两个aabb是否重叠
bool AABox2d::HasOverlap(const AABox2d &box) const {
  return std::abs(box.center_x() - center_.x()) <=
             box.half_length() + half_length_ &&
         std::abs(box.center_y() - center_.y()) <=
             box.half_width() + half_width_;
}
// 两个aabb是否重叠
bool AABox2d::HasOverlap(const AABox2d &other,const AABox2d &another) const {
  return std::abs(other.center_x() - another.center_x()) <=
             other.half_length() + another.half_length() &&
         std::abs(other.center_y() - another.center_y()) <=
             other.half_width() + another.half_width();
}
// 中心点移动
void AABox2d::Shift(const Vec2d &shift_vec) { center_ += shift_vec; }
// 两个aabb融合为一个新的aabb
void AABox2d::MergeFrom(const AABox2d &other_box) {
  const double x1 = std::min(min_x(), other_box.min_x());
  const double x2 = std::max(max_x(), other_box.max_x());
  const double y1 = std::min(min_y(), other_box.min_y());
  const double y2 = std::max(max_y(), other_box.max_y());
  center_ = Vec2d((x1 + x2) / 2.0, (y1 + y2) / 2.0);
  length_ = x2 - x1;
  width_ = y2 - y1;
  half_length_ = length_ / 2.0;
  half_width_ = width_ / 2.0;
  InitCorners();
}
// aabb和point融合为一个新的aabb
void AABox2d::MergeFrom(const Vec2d &other_point) {
  const double x1 = std::min(min_x(), other_point.x());
  const double x2 = std::max(max_x(), other_point.x());
  const double y1 = std::min(min_y(), other_point.y());
  const double y2 = std::max(max_y(), other_point.y());
  center_ = Vec2d((x1 + x2) / 2.0, (y1 + y2) / 2.0);
  length_ = x2 - x1;
  width_ = y2 - y1;
  half_length_ = length_ / 2.0;
  half_width_ = width_ / 2.0;
  InitCorners();
}
// 拼接字符串
std::string AABox2d::DebugString() const {
  // return absl::StrCat("aabox2d ( center = ", center_.DebugString(),
  //                     "  length = ", length_, "  width = ", width_, " )");
  return "";
}
}  // namespace math
