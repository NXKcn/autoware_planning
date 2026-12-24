// Copyright 2021 Tier IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include "behavior_path_planner/scene_module/deviation_recovery/deviation_recovery_module.h"

#include "behavior_path_planner/path_utilities.h"
#include "behavior_path_planner/utilities.h"

#include <lanelet2_extension/utility/utilities.h>

#include <memory>
#include <string>

#include <behavior_path_planner/scene_module/utils/path_shifter.h>
#include <tier4_autoware_utils/tier4_autoware_utils.h>
#include <tier4_autoware_utils/geometry/boost_geometry.h>
// #include <tier4_autoware_utils/trajectory/tmp_conversion.h>
#include "motion_utils/trajectory/tmp_conversion.h"
// #include <tier4_autoware_utils/trajectory/trajectory.h>
#include "motion_utils/trajectory/trajectory.h"
// #include <tier4_autoware_utils/planning/planning_marker_helper.h>
#include "motion_utils/marker/marker_helper.h"
using Marker = AC_ROS::visualization_msgs::msg::Marker;
using AC_ROS::autoware_auto_perception_msgs::msg::ObjectClassification;
using tier4_autoware_utils::appendMarkerArray;
using tier4_autoware_utils::createMarkerScale;
using tier4_autoware_utils::createMarkerColor;

namespace behavior_path_planner
{
DeviationRecoveryModule::DeviationRecoveryModule(
    exec::Runnable& r,
    const std::string & name,
    const DeviationRecoveryParameters & parameters, int domain_id)
    : SceneModuleInterface(r, name), parameters_(parameters)
{
    pub_debug_marker_ = r.startModule<SceneInterface_DeviationRecoveryModule>(name, domain_id);
    initParam();
}

void DeviationRecoveryModule::initParam()
{
    clearWaitingApproval();  // no need approval
}

bool DeviationRecoveryModule::isExecutionRequested() const
{
    if (current_state_ == BT::NodeStatus::RUNNING) {
        return true;
    }
    PathWithLaneId reference_path = getReferencePath();
    const auto current_pose = planner_data_->self_pose->pose;
    const double current_offset = std::abs(motion_utils::calcLateralOffset(
        reference_path.points, current_pose.position));
    const auto current_vel = planner_data_->self_odometry->twist.twist.linear.x;
    lanelet::ConstLanelet current_lane;
    if (!planner_data_->route_handler->getClosestLaneletWithinRoute(current_pose, &current_lane)) {
        ErrorLogThrottle(5000, "failed to find closest lanelet within route!!!");
        return false;  // TODO(Horibe)
    }
    const lanelet::Point3d search_point(lanelet::InvalId, current_pose.position.x,
                                        current_pose.position.y, current_pose.position.z);
    bool is_in_lane = lanelet::geometry::within(search_point, current_lane.polygon3d());
    float current_laterr = planner_data_->current_lat_err;
    return ((current_laterr > parameters_.deviation_threshold) 
        && (current_offset > parameters_.deviation_threshold)) 
        && (current_vel < 0.1) && is_in_lane;
}

bool DeviationRecoveryModule::isExecutionReady() const
{
    return true;
}

BT::NodeStatus DeviationRecoveryModule::updateState()
{
    if (hasFinished()) {
        std::cout << "DeviationRecoveryModule hasFinished" << std::endl;
        current_state_ = BT::NodeStatus::SUCCESS;
        return current_state_;
    }
    return current_state_;
}

bool DeviationRecoveryModule::hasFinished() const
{
    const auto current_pose = planner_data_->self_pose->pose;
    const auto p = planner_data_->parameters;
    lanelet::ConstLanelet current_lane;
    if (!planner_data_->route_handler->getClosestLaneletWithinRoute(current_pose, &current_lane)) {
        ErrorLogThrottle(5000, "failed to find closest lanelet within route!!!");
        return false;  // TODO(Horibe)
    }
    const auto current_lanes = planner_data_->route_handler->getLaneletSequence(
        current_lane, current_pose, p.backward_path_length, p.forward_path_length);
    if (current_lanes.empty()) return false;
    // check ego car is close enough to goal pose
    const auto arclength_current =
        lanelet::utils::getArcCoordinates(current_lanes, current_pose);
    const auto arclength_pull_out_end =
        lanelet::utils::getArcCoordinates(current_lanes, end_pose_);

    // has passed pull out end point
    return arclength_current.length - arclength_pull_out_end.length >
           parameters_.finish_judge_buffer;
}

BehaviorModuleOutput DeviationRecoveryModule::run()
{
    current_state_ = BT::NodeStatus::RUNNING;
    return plan();
}

BehaviorModuleOutput DeviationRecoveryModule::plan()
{
    BehaviorModuleOutput output;
    output.path = std::make_shared<PathWithLaneId>(shift_path_);
    return output;
}

CandidateOutput DeviationRecoveryModule::planCandidate() const
{
    return CandidateOutput();
}

void DeviationRecoveryModule::onEntry()
{
    current_state_ = BT::NodeStatus::RUNNING;
    generateShiftPath();
}

void DeviationRecoveryModule::onExit()
{
    current_state_ = BT::NodeStatus::SUCCESS;
}

void DeviationRecoveryModule::setParameters(const DeviationRecoveryParameters & parameters)
{
    parameters_ = parameters;
}

PathWithLaneId DeviationRecoveryModule::getReferencePath() const
{
    PathWithLaneId reference_path{};
    reference_path.header.stamp = migration_utils::getTimeStampNow();

    const auto & route_handler = planner_data_->route_handler;
    const auto current_pose = planner_data_->self_pose->pose;
    const auto p = planner_data_->parameters;

    // reference_path.header = route_handler->getRouteHeader();
    lanelet::ConstLanelet current_lane;
    if (!planner_data_->route_handler->getClosestLaneletWithinRoute(current_pose, &current_lane)) {
        ErrorLogThrottle(5000, "failed to find closest lanelet within route!!!");
        return reference_path;  // TODO(Horibe)
    }

    // For current_lanes with desired length
    const auto current_lanes = planner_data_->route_handler->getLaneletSequence(
        current_lane, current_pose, p.backward_path_length, p.forward_path_length);
    const auto drivable_lanes = util::generateDrivableLanes(current_lanes);
    if (current_lanes.empty()) {
        return reference_path;
    }

    // calculate path with backward margin to avoid end points' instability by spline interpolation
    constexpr double extra_margin = 10.0;
    const double backward_length =
        std::max(p.backward_path_length, p.backward_path_length + extra_margin);
    const auto current_lanes_with_backward_margin =
        util::calcLaneAroundPose(route_handler, current_pose, p.forward_path_length, backward_length);

    reference_path = util::getCenterLinePath(
        *route_handler, current_lanes_with_backward_margin, current_pose, backward_length,
        p.forward_path_length, p);
    auto offset = planner_data_->init_offset;
    // std::cout << " recovery module offset :: " << offset << std::endl;
    // 根据offset修正对应的x,y坐标和shift_length
    if (fabs(offset) > 1.0e-8) {
        for (auto & point : reference_path.points) {
            constexpr double BASE_OFFSET_THR = 1.0e-4;
            if (std::abs(offset) > BASE_OFFSET_THR) {
                double yaw = tf2::getYaw(point.point.pose.orientation);
                point.point.pose.position.x -= std::sin(yaw) * offset;
                point.point.pose.position.y += std::cos(yaw) * offset;
            }
        }
    }
    return reference_path;
}

void DeviationRecoveryModule::generateShiftPath()
{
    PathWithLaneId reference_path = getReferencePath();
    const auto current_pose = planner_data_->self_pose->pose;
    const auto p = planner_data_->parameters;

    const double current_offset = std::abs(motion_utils::calcLateralOffset(
        reference_path.points, current_pose.position));
    if (std::abs(current_offset) > 0.2) {
        shift_path_ = generateSplineByCurrentPose(current_pose, reference_path);
        // std::cout << "  产生了新的path " << shift_path_.points.size() << std::endl;
    }

    // clip backward length
    const size_t current_seg_idx = findEgoSegmentIndex(shift_path_.points);
    util::clipPathLength(
        shift_path_, current_seg_idx, p.forward_path_length, p.backward_path_length);
    lanelet::ConstLanelet current_lane;
    if (!planner_data_->route_handler->getClosestLaneletWithinRoute(current_pose, &current_lane)) {
        ErrorLogThrottle(5000, "failed to find closest lanelet within route!!!");
    }
    const auto current_lanes = planner_data_->route_handler->getLaneletSequence(
        current_lane, current_pose, p.backward_path_length, p.forward_path_length);
    const auto drivable_lanes = util::generateDrivableLanes(current_lanes);
    const auto expanded_lanes = util::expandLanelets(
        drivable_lanes, parameters_.drivable_area_left_bound_offset,
        parameters_.drivable_area_right_bound_offset);
    shift_path_.drivable_area = util::generateDrivableArea(
        shift_path_, expanded_lanes, p.drivable_area_resolution, p.vehicle_length, planner_data_);
}

PathWithLaneId DeviationRecoveryModule::generateSplineByCurrentPose(
    const AC_ROS::geometry_msgs::msg::Pose & current_pose, PathWithLaneId & reference_path)
{
    // TODO 先确定 center_point reference_path 非空，否则直接返回ref
    // 当前点对于目标path的横向距离 distance
    
    /** param */
    const double lane_change_prepare_duration = 0.0;
    const double lane_changing_duration = 3.0;
    /** input */
    const auto current_twist = planner_data_->self_odometry->twist.twist;
    double acceleration = 0.0;
    const double v0 = util::l2Norm(current_twist.linear);

    /** complete */

    const double v1 = v0 + acceleration * lane_change_prepare_duration;
    // const double v2 = v1 + acceleration * lane_changing_duration;

    // const double straight_distance = v0 * lane_change_prepare_duration + 0.5 * acceleration * std::pow(lane_change_prepare_duration, 2);
    double lane_change_distance = 30 + v1 * lane_changing_duration + 0.5 * acceleration * std::pow(lane_changing_duration, 2);
    // std::cout << " lane_change_distance: " << lane_change_distance << std::endl;
    // TODO
    // const double reference_dist = 120;

    // 2 shift_line generate
    // s_start, s_end
    // 之前的求法都是先找dis，再通过函数找到laneletseq的对应centerline， 再使用centerline的起点或终点，求得对应的三次样条，但是这么做就太麻烦了
    // 目前都是由 getCenterLinePath 采样得到，可以通过当前点位置得到 reference_path center_point reference_path对应索引
    // 通过该索引计算目标点的索引， 将 该reference_path进行计算目标点的索引， 将 该reference_path的 point作为初始条件，生成shift point
    
    auto lane_change_point_index = motion_utils::findNearestIndex(reference_path.points, current_pose);
    reference_path = util::resamplePathWithSpline(reference_path, 2.0);
    
    // @why 增加轨迹点距离输出
    double reference_dist_two_points = 5;
    if (reference_path.points.size() > 3) {
        reference_dist_two_points = motion_utils::calcSignedArcLength(
            reference_path.points, 
            reference_path.points.at(1).point.pose.position,
            reference_path.points.at(2).point.pose.position);
        // std:cout << "@@@ why reference_dist_two_points is " << reference_dist_two_points << std::endl;
        std::cout << "reference_dist_two_points:" << reference_dist_two_points << std::endl;
    }
    // size_t straight_index_nums = static_cast<size_t>(straight_distance / reference_dist_two_points);
    int lane_change_index_nums = static_cast<int>(lane_change_distance / reference_dist_two_points);

    // 把这里改成当前车辆位置，做一个通用状态
    const Pose lane_change_start_on_self_lane = current_pose;
    
    // TODO 这里需要加上对于reference_path.points.size的最大值 检测
    const Pose & lane_change_end_on_target_lane = reference_path.points.at(
        std::min(*lane_change_point_index + lane_change_index_nums, reference_path.points.size() - 1)).point.pose;
    end_pose_ = lane_change_end_on_target_lane;

    // auto dx = lane_change_end_on_target_lane.position.x - lane_change_start_on_self_lane.position.x;
    // auto dy = lane_change_end_on_target_lane.position.y - lane_change_start_on_self_lane.position.y;
    // double reference_dist = std::sqrt(dx*dx + dy*dy);

    // std::cout << "reference_dist:" << reference_dist << std::endl;

    ShiftLine shift_line;
    {
        const double lane_change_start_on_self_lane_arc_distance = motion_utils::calcLateralOffset(
            reference_path.points, lane_change_start_on_self_lane.position);

        // shift_line.length = lane_change_start_on_self_lane_arc_distance;//横向距离 0212 现在的版本中已经没有length了
        // std::cout << "@ 当前位置到输入path的横向距离 " << lane_change_start_on_self_lane_arc_distance
        //           << std::endl;

        shift_line.start = lane_change_start_on_self_lane;  // 当前位置 pose
        shift_line.end = lane_change_end_on_target_lane;    // 换道的目标点pose

        // 这里不太合适，应该计算一下对应的里程
        shift_line.end_shift_length = lane_change_start_on_self_lane_arc_distance;


        shift_line.start_idx = motion_utils::findNearestIndex(
            reference_path.points, lane_change_start_on_self_lane.position);
        shift_line.end_idx = motion_utils::findNearestIndex(
            reference_path.points, lane_change_end_on_target_lane.position);
        std::cout << "@ 换道起点的位置索引= " << shift_line.start_idx << " end = " << shift_line.end_idx
                  << std::endl;
    }

    PathShifter path_shifter;
    path_shifter.setPath(reference_path);
    path_shifter.addShiftLine(shift_line);
    ShiftedPath shifted_path;
    bool offset_back = false;
    if (!path_shifter.generate(&shifted_path, offset_back)) {
        ErrorLogStream("WTF?? failed to generate shifted path.");
    }

    PathWithLaneId truck_avoidance_path;
    truck_avoidance_path.points.insert(truck_avoidance_path.points.end(), shifted_path.path.points.begin(),
                                       shifted_path.path.points.end());

    // const double lane_change_start_on_truck_avoidance_path_arc_distance = motion_utils::calcLateralOffset(truck_avoidance_path.points, lane_change_start_on_self_lane.position);

    // debug:
    // auto shifted_path_dx = shifted_path.path.points.back().point.pose.position.x - shifted_path.path.points.front().point.pose.position.x;
    // auto shifted_path_dy = shifted_path.path.points.back().point.pose.position.y - shifted_path.path.points.front().point.pose.position.y;

    // auto reference_path_dx = reference_path.points.back().point.pose.position.x - reference_path.points.front().point.pose.position.x;
    // auto reference_path_dy = reference_path.points.back().point.pose.position.y - reference_path.points.front().point.pose.position.y;

    // add  reference
    // 测试了之后发现， shifted_path 就是到reference最后一个点的， 不需要再进行拼接，但是这里也不会有啥问题
    auto truck_avoidance_end_idx = motion_utils::findNearestIndex(
        reference_path.points, shifted_path.path.points.back().point.pose);

    for (auto i = truck_avoidance_end_idx.get(); i < reference_path.points.size(); i++) {
        truck_avoidance_path.points.push_back(reference_path.points.at(i));
    }
    if (truck_avoidance_path.points.empty()) {
    } else {
        reference_path = truck_avoidance_path;
    }
    return reference_path;
}

}  // namespace behavior_path_planner

