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

#include "behavior_path_planner/scene_module/lane_following/lane_following_module.h"

#include "behavior_path_planner/path_utilities.h"
#include "behavior_path_planner/utilities.h"

#include <lanelet2_extension/utility/utilities.h>

#include <memory>
#include <string>

namespace behavior_path_planner
{
LaneFollowingModule::LaneFollowingModule(exec::Runnable& r,const std::string & name,
  const LaneFollowingParameters & parameters, int domain_id)
: SceneModuleInterface{r,name},
  parameters_{parameters}
{
  pub_debug_marker_ = r.startModule<SceneInterface_LaneFollowingModule>(name, domain_id);
  initParam();
}

void LaneFollowingModule::initParam()
{
  clearWaitingApproval();  // no need approval
}

bool LaneFollowingModule::isExecutionRequested() const { return true; }

bool LaneFollowingModule::isExecutionReady() const { return true; }

BT::NodeStatus LaneFollowingModule::updateState()
{
  current_state_ = BT::NodeStatus::SUCCESS;
  return current_state_;
}

BehaviorModuleOutput LaneFollowingModule::plan()
{
  BehaviorModuleOutput output;
  output.path = std::make_shared<PathWithLaneId>(getReferencePath());
  return output;
}
CandidateOutput LaneFollowingModule::planCandidate() const
{
  return CandidateOutput(getReferencePath());
}
void LaneFollowingModule::onEntry()
{
  initParam();
  current_state_ = BT::NodeStatus::RUNNING;
  DebugLog("LANE_FOLLOWING onEntry");
}
void LaneFollowingModule::onExit()
{
  initParam();
  current_state_ = BT::NodeStatus::SUCCESS;
  DebugLog("LANE_FOLLOWING onExit");
}

void LaneFollowingModule::setParameters(const LaneFollowingParameters & parameters)
{
  parameters_ = parameters;
}

PathWithLaneId LaneFollowingModule::getReferencePath() const
{
  PathWithLaneId reference_path{};

  const auto & route_handler = planner_data_->route_handler;
  const auto current_pose = planner_data_->self_pose->pose;
  const auto p = planner_data_->parameters;

  // Set header
  reference_path.header = route_handler->getRouteHeader();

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


  auto init_offset_ = planner_data_->init_offset;
  
  // @why ��reference_pathȥ�� ������
  reference_path = util::resamplePathWithSpline(reference_path, 2.0);
  
  if (fabs(init_offset_) > 1.0e-8) {
      for (auto & point : reference_path.points) {
          constexpr double BASE_OFFSET_THR = 1.0e-4;
          if (std::abs(init_offset_) > BASE_OFFSET_THR) {
              double yaw = tf2::getYaw(point.point.pose.orientation);
              point.point.pose.position.x -= std::sin(yaw) * init_offset_;
              point.point.pose.position.y += std::cos(yaw) * init_offset_;
          }
      }
  }
  // clip backward length
  const size_t current_seg_idx = findEgoSegmentIndex(reference_path.points);
  util::clipPathLength(
    reference_path, current_seg_idx, p.forward_path_length, p.backward_path_length);

  {
    const int num_lane_change =
      std::abs(route_handler->getNumLaneToPreferredLane(current_lanes.back()));
    double optional_lengths{0.0};
    const auto isInIntersection = util::checkLaneIsInIntersection(
      *route_handler, reference_path, current_lanes, p, num_lane_change, optional_lengths);
    if (isInIntersection) {
      reference_path = util::getCenterLinePath(
        *route_handler, current_lanes, current_pose, p.backward_path_length, p.forward_path_length,
        p, optional_lengths);
    }

    const double buffer = p.backward_length_buffer_for_end_of_lane;
    const double lane_change_buffer =
      num_lane_change * (p.minimum_lane_change_length + buffer) + optional_lengths;

    reference_path = util::setDecelerationVelocity(
      *route_handler, reference_path, current_lanes, parameters_.lane_change_prepare_duration,
      lane_change_buffer);
  }

  const auto expanded_lanes = util::expandLanelets(
    drivable_lanes, parameters_.drivable_area_left_bound_offset,
    parameters_.drivable_area_right_bound_offset);

  reference_path.drivable_area = util::generateDrivableArea(
    reference_path, expanded_lanes, p.drivable_area_resolution, p.vehicle_length, planner_data_);

  return reference_path;
}
}  // namespace behavior_path_planner
