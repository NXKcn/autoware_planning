// #include "absl/strings/str_cat.h"
#include "point3d.h"

namespace math {

// 计算两点的距离
double Point3d::DistanceTo(const Point3d& other) const {
    return std::hypot(x_ - other.x_, y_ - other.y_);
}

}  // namespace math
