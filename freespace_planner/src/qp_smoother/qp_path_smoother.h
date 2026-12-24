#ifndef QPPATHSMOOTHER_H
#define QPPATHSMOOTHER_H

#include <iostream> // std::cout
#include <mutex>    // std::mutex

#if __linux__
#include <pthread.h>
#elif _WIN32
//#include <windows.h>
#endif

#ifndef __x86_64__
// #include "planning.h"
#else
// #include "planning.h"
#endif

// #include "common/struct/struct_define.h"
// #include "pcpputils/structdata.h"
#include <vector>

#define M_PI 3.14159265358979323846

namespace osqpplanning {
namespace common {

class PointXY {
public:
    PointXY() = default;
    PointXY(float x_, float y_, float yaw_) : x(x_), y(y_), yaw(yaw_) {
        if (yaw_ > M_PI / 2) {
            head = 450 - yaw_ * 180 / M_PI;
        } else {
            head = 90 - yaw_ * 180 / M_PI;
        }
    }

    float x;
    float y;
    float head; // 航向角 [0~360] 正北为0, 顺时针增大
    float yaw;
    // ; // [-pi~pi], 正东为0, 逆时针增大到pi, 顺时针减小到-pi
    // 曲率
    float curvature;
    bool is_preview = false; // 是否为预瞄点
    float s;
};

class QPPathSmoother {
public:
    static QPPathSmoother* GetInstance();
    static void DeleteInstance();
    // std::vector<RoutePointInfo>
    std::vector<PointXY>
    PathSmoothingPlanInXY(const std::vector<PointXY>& main_path_xy,
                         const float radius_min);

    QPPathSmoother();
    ~QPPathSmoother();

private:
    bool is_init = false;
    static QPPathSmoother* qppathsmoother_;
    static std::mutex mutex_;
    std::vector<PointXY> 
    PathSmoothingPlanInXY(const std::vector<PointXY>& main_path_xy);

private:
    float mini_radius_;
};

} // namespace common
} // namespace planning

#endif // QPPATHSMOOTHER_H
