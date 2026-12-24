// Copyright 2022 TIER IV, Inc.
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

#include "behavior_path_planner/scene_module/pull_out/pull_out_module.h"

#include "behavior_path_planner/path_utilities.h"
#include "behavior_path_planner/scene_module/pull_out/util.h"
#include "behavior_path_planner/util/create_vehicle_footprint.h"
#include "behavior_path_planner/utilities.h"

#include <lanelet2_extension/utility/utilities.h>

#include <tier4_autoware_utils/tier4_autoware_utils.h>

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using motion_utils::calcLongitudinalOffsetPose;
using tier4_autoware_utils::calcOffsetPose;
using namespace AC_ROS::autoware_adapi_v1_msgs::msg;
using namespace AC_ROS::autoware_auto_vehicle_msgs::msg;
namespace behavior_path_planner
{
PullOutModule::PullOutModule(exec::Runnable& r,const std::string & name,
  const PullOutParameters & parameters, int domain_id)
: SceneModuleInterface{r,name},
  parameters_{parameters},
  vehicle_info_{vehicle_info_util::VehicleInfoUtil().getVehicleInfo()}
{
  pub_debug_marker_ = r.startModule<SceneInterface_PullOutModule>(name, domain_id);
  rtc_interface_ptr_ = r.startModule<RTCInterface_PullOutModule>("pull_out", domain_id);
  steering_factor_interface_ptr_ = r.startModule<SteeringFactorInterface_PullOutModule>("pull_out", domain_id);
  lane_departure_checker_ = std::make_shared<LaneDepartureChecker>();
  lane_departure_checker_->setVehicleInfo(vehicle_info_);

  // set enabled planner
  if (parameters_.enable_shift_pull_out) {
    pull_out_planners_.push_back(
      std::make_shared<ShiftPullOut>(parameters, lane_departure_checker_));
  }
  if (parameters_.enable_geometric_pull_out) {
    pull_out_planners_.push_back(
      std::make_shared<GeometricPullOut>(parameters, getGeometricPullOutParameters()));
  }
  if (pull_out_planners_.empty()) {
    DebugLog("Not found enabled planner");
  }
}

BehaviorModuleOutput PullOutModule::run()
{
  current_state_ = BT::NodeStatus::RUNNING;
  return plan();
}

void PullOutModule::onEntry()
{
  DebugLog("PULL_OUT onEntry");
  current_state_ = BT::NodeStatus::SUCCESS;

  // initialize when receiving new route
  if (
    last_route_received_time_ == nullptr // ||
    // *last_route_received_time_ != planner_data_->route_handler->getRouteHeader().stamp
  ) {
    InfoLog("Receive new route, so reset status");
    resetStatus();
    updatePullOutStatus();
  }
  last_route_received_time_ =
    std::make_unique<Time>(planner_data_->route_handler->getRouteHeader().stamp);

  // for preventing chattering between back and pull_out
  if (!status_.back_finished) {
    if (last_pull_out_start_update_time_ == nullptr) {
      last_pull_out_start_update_time_ = std::make_unique<Time>(migration_utils::getTimeStampNow());
    }
    const auto elapsed_time = migration_utils::getSecFromDuration(migration_utils::getDuration(migration_utils::getTimeStampNow(),*last_pull_out_start_update_time_));
    if (elapsed_time < parameters_.backward_path_update_duration) {
      return;
    }
    last_pull_out_start_update_time_ = std::make_unique<Time>(migration_utils::getTimeStampNow());
  }

  updatePullOutStatus();
}

void PullOutModule::onExit()
{
  clearWaitingApproval();
  removeRTCStatus();
  steering_factor_interface_ptr_->clearSteeringFactors();
  current_state_ = BT::NodeStatus::SUCCESS;
  DebugLog("PULL_OUT onExit");
}

bool PullOutModule::isCurrentPoseOnMiddleOfTheRoad() const
{
    const Pose & current_pose = planner_data_->self_odometry->pose.pose;
    const lanelet::ConstLanelets current_lanes = util::getCurrentLanes(planner_data_);
    const double lateral_distance_to_center_lane =
        lanelet::utils::getArcCoordinates(current_lanes, current_pose).distance;
    // std::cout<<"lateral_distance_to_center_lane--->"<<lateral_distance_to_center_lane<<std::endl;
    return std::abs(lateral_distance_to_center_lane) < 0.5;
}

bool PullOutModule::isExecutionRequested() const
{
  if (current_state_ == BT::NodeStatus::RUNNING) {
    return true;
  }

  const bool is_stopped = util::l2Norm(planner_data_->self_odometry->twist.twist.linear) <
                          parameters_.th_arrived_distance;
  if (!is_stopped) {
    return false;
  }

  // Create vehicle footprint
  const auto local_vehicle_footprint = createVehicleFootprint(vehicle_info_);
  const auto vehicle_footprint = transformVector(
    local_vehicle_footprint, tier4_autoware_utils::pose2transform(planner_data_->self_pose->pose));

  // Check if ego is not out of lanes
  const auto current_lanes = util::getExtendedCurrentLanes(planner_data_);
  const auto pull_out_lanes = pull_out_utils::getPullOutLanes(planner_data_);
  auto lanes = current_lanes;

  // if (LaneDepartureChecker::isOutOfLane(lanes, vehicle_footprint)) {
  //     return false;//daism TODO
  // }
  // std::cout<<"lateral_distance_to_center_lane---> 33"<<std::endl;

  // Check if any of the footprint points are in the shoulder lane
  //是否偏离道路中心
  if (!isCurrentPoseOnMiddleOfTheRoad()) {
    return true;
  } 
  else {
    //pull out
    lanelet::Lanelet closest_shoulder_lanelet;
    if (lanelet::utils::query::getClosestLanelet(
            planner_data_->route_handler->getShoulderLanelets(), planner_data_->self_pose->pose,
            &closest_shoulder_lanelet)) {
        return false;
    }
    if (!isOverlappedWithLane(closest_shoulder_lanelet, vehicle_footprint)) {
        return false;
    }
  }
  return true;
}

bool PullOutModule::isExecutionReady() const { return true; }

// this runs only when RUNNING
BT::NodeStatus PullOutModule::updateState()
{
  DebugLog("PULL_OUT updateState");

  if (hasFinishedPullOut()) {
    current_state_ = BT::NodeStatus::SUCCESS;
    return current_state_;
  }

  checkBackFinished();

  return current_state_;
}

BehaviorModuleOutput PullOutModule::plan()
{
  if (isWaitingApproval()) {
    clearWaitingApproval();
    // save current_pose when approved for start_point of turn_signal for backward driving
    last_approved_pose_ = std::make_unique<Pose>(planner_data_->self_pose->pose);
  }

  BehaviorModuleOutput output;
  if (!status_.is_safe) {
    std::cout << " pullout not safe! " << std::endl;
    return output;
  }

  PathWithLaneId path;
  if (status_.back_finished) {
    if (hasFinishedCurrentPath()) {
      InfoLog("Increment path index");
      incrementPathIndex();
    }
    path = getCurrentPath();
  } else {
    path = status_.backward_path;
  }

  const auto expanded_lanes = util::expandLanelets(
    status_.lanes, parameters_.drivable_area_left_bound_offset,
    parameters_.drivable_area_right_bound_offset);
  path.drivable_area = util::generateDrivableArea(
    path, expanded_lanes, planner_data_->parameters.drivable_area_resolution,
    planner_data_->parameters.vehicle_length, planner_data_);

  output.path = std::make_shared<PathWithLaneId>(path);
  output.turn_signal_info = calcTurnSignalInfo();

  const uint16_t steering_factor_direction = std::invoke([&output]() {
    if (output.turn_signal_info.turn_signal.command == TurnIndicatorsCommand_Constants::ENABLE_LEFT) {
      return SteeringFactor_Constants::LEFT;
    } else if (output.turn_signal_info.turn_signal.command == TurnIndicatorsCommand_Constants::ENABLE_RIGHT) {
      return SteeringFactor_Constants::RIGHT;
    }
    return SteeringFactor_Constants::STRAIGHT;
  });

  if (status_.back_finished) {
    const double start_distance = motion_utils::calcSignedArcLength(
      path.points, planner_data_->self_pose->pose.position,
      status_.pull_out_path.start_pose.position);
    const double finish_distance = motion_utils::calcSignedArcLength(
      path.points, planner_data_->self_pose->pose.position,
      status_.pull_out_path.end_pose.position);
    updateRTCStatus(start_distance, finish_distance);
    // TODO(tkhmy) add handle status TRYING
    steering_factor_interface_ptr_->updateSteeringFactor(
      {status_.pull_out_path.start_pose, status_.pull_out_path.end_pose},
      {start_distance, finish_distance}, SteeringFactor_Constants::PULL_OUT, steering_factor_direction,
      SteeringFactor_Constants::TURNING, "");
  } else {
    const double distance = motion_utils::calcSignedArcLength(
      path.points, planner_data_->self_pose->pose.position,
      status_.pull_out_path.start_pose.position);
    updateRTCStatus(0.0, distance);
    // TODO(tkhmy) add handle status TRYING
    steering_factor_interface_ptr_->updateSteeringFactor(
      {status_.pull_out_path.start_pose, status_.pull_out_path.end_pose}, {0.0, distance},
      SteeringFactor_Constants::PULL_OUT, steering_factor_direction, SteeringFactor_Constants::TURNING, "");
  }

  // setDebugData();

  return output;
}

CandidateOutput PullOutModule::planCandidate() const { return CandidateOutput{}; }

std::shared_ptr<PullOutPlannerBase> PullOutModule::getCurrentPlanner() const
{
  for (const auto & planner : pull_out_planners_) {
    if (status_.planner_type == planner->getPlannerType()) {
      return planner;
    }
  }
  return nullptr;
}

PathWithLaneId PullOutModule::getFullPath() const
{
  const auto pull_out_planner = getCurrentPlanner();
  if (pull_out_planner == nullptr) {
    return PathWithLaneId{};
  }

  // combine partial pull out path
  PathWithLaneId pull_out_path;
  for (const auto & partial_path : status_.pull_out_path.partial_paths) {
    pull_out_path.points.insert(
      pull_out_path.points.end(), partial_path.points.begin(), partial_path.points.end());
  }

  if (status_.back_finished) {
    // not need backward path or finish it
    return pull_out_path;
  }

  // concat back_path and pull_out_path and
  auto full_path = status_.backward_path;
  full_path.points.insert(
    full_path.points.end(), pull_out_path.points.begin(), pull_out_path.points.end());
  return full_path;
}

BehaviorModuleOutput PullOutModule::planWaitingApproval()
{
  waitApproval();

  BehaviorModuleOutput output;
  const auto current_lanes = util::getExtendedCurrentLanes(planner_data_);
  const auto pull_out_lanes = pull_out_utils::getPullOutLanes(planner_data_);
  const auto drivable_lanes =
    util::generateDrivableLanesWithShoulderLanes(current_lanes, pull_out_lanes);

  const auto expanded_lanes = util::expandLanelets(
    drivable_lanes, parameters_.drivable_area_left_bound_offset,
    parameters_.drivable_area_right_bound_offset);

  auto candidate_path = status_.back_finished ? getCurrentPath() : status_.backward_path;
  candidate_path.drivable_area = util::generateDrivableArea(
    candidate_path, expanded_lanes, planner_data_->parameters.drivable_area_resolution,
    planner_data_->parameters.vehicle_length, planner_data_);
  auto stop_path = candidate_path;
  for (auto & p : stop_path.points) {
    p.point.longitudinal_velocity_mps = 0.0;
  }

  output.path = std::make_shared<PathWithLaneId>(stop_path);
  output.turn_signal_info = calcTurnSignalInfo();
  output.path_candidate = std::make_shared<PathWithLaneId>(candidate_path);

  const uint16_t steering_factor_direction = std::invoke([&output]() {
    if (output.turn_signal_info.turn_signal.command == TurnIndicatorsCommand_Constants::ENABLE_LEFT) {
      return SteeringFactor_Constants::LEFT;
    } else if (output.turn_signal_info.turn_signal.command == TurnIndicatorsCommand_Constants::ENABLE_RIGHT) {
      return SteeringFactor_Constants::RIGHT;
    }
    return SteeringFactor_Constants::STRAIGHT;
  });

  if (status_.back_finished) {
    const double start_distance = motion_utils::calcSignedArcLength(
      candidate_path.points, planner_data_->self_pose->pose.position,
      status_.pull_out_path.start_pose.position);
    const double finish_distance = motion_utils::calcSignedArcLength(
      candidate_path.points, planner_data_->self_pose->pose.position,
      status_.pull_out_path.end_pose.position);
    updateRTCStatus(start_distance, finish_distance);
    steering_factor_interface_ptr_->updateSteeringFactor(
      {status_.pull_out_path.start_pose, status_.pull_out_path.end_pose},
      {start_distance, finish_distance}, SteeringFactor_Constants::PULL_OUT, steering_factor_direction,
      SteeringFactor_Constants::APPROACHING, "");
  } else {
    const double distance = motion_utils::calcSignedArcLength(
      candidate_path.points, planner_data_->self_pose->pose.position,
      status_.pull_out_path.start_pose.position);
    updateRTCStatus(0.0, distance);
    steering_factor_interface_ptr_->updateSteeringFactor(
      {status_.pull_out_path.start_pose, status_.pull_out_path.end_pose}, {0.0, distance},
      SteeringFactor_Constants::PULL_OUT, steering_factor_direction, SteeringFactor_Constants::APPROACHING, "");
  }

  setDebugData();

  return output;
}

void PullOutModule::resetStatus()
{
  PullOutStatus initial_status;
  status_ = initial_status;
}

ParallelParkingParameters PullOutModule::getGeometricPullOutParameters() const
{
  ParallelParkingParameters params{};

  params.th_arrived_distance = parameters_.th_arrived_distance;
  params.th_stopped_velocity = parameters_.th_stopped_velocity;
  params.arc_path_interval = parameters_.arc_path_interval;
  params.departing_velocity = parameters_.geometric_pull_out_velocity;
  params.departing_lane_departure_margin = parameters_.lane_departure_margin;
  params.max_steer_angle = parameters_.pull_out_max_steer_angle;

  return params;
}

void PullOutModule::incrementPathIndex()
{
  status_.current_path_idx =
    std::min(status_.current_path_idx + 1, status_.pull_out_path.partial_paths.size() - 1);
}

PathWithLaneId PullOutModule::getCurrentPath() const
{
  return status_.pull_out_path.partial_paths.at(status_.current_path_idx);
}

void PullOutModule::planWithPriorityOnEfficientPath(
  const std::vector<Pose> & start_pose_candidates, const Pose & goal_pose)
{
  status_.is_safe = false;

  // plan with each planner
  for (const auto & planner : pull_out_planners_) {
    for (size_t i = 0; i < start_pose_candidates.size(); ++i) {
      // pull out start pose is current_pose
      if (i == 0) {
        status_.back_finished = true;
      }
      const auto & pull_out_start_pose = start_pose_candidates.at(i);
      planner->setPlannerData(planner_data_);
      const auto pull_out_path = planner->plan(pull_out_start_pose, goal_pose);
      if (pull_out_path) {  // found safe path
        status_.is_safe = true;
        status_.pull_out_path = *pull_out_path;
        status_.pull_out_start_pose = pull_out_start_pose;
        status_.planner_type = planner->getPlannerType();
        break;
      }
      // pull out start pose is not current_pose(index > 0), so need back.
      status_.back_finished = false;
    }
    if (status_.is_safe) {
      break;
    }
  }
}

void PullOutModule::planWithPriorityOnShortBackDistance(
  const std::vector<Pose> & start_pose_candidates, const Pose & goal_pose)
{
  status_.is_safe = false;

  for (size_t i = 0; i < start_pose_candidates.size(); ++i) {
    // pull out start pose is current_pose
    if (i == 0) {
      status_.back_finished = true;
    }
    const auto & pull_out_start_pose = start_pose_candidates.at(i);
    // plan with each planner
    for (const auto & planner : pull_out_planners_) {
      planner->setPlannerData(planner_data_);
      const auto pull_out_path = planner->plan(pull_out_start_pose, goal_pose);
      if (pull_out_path) {  // found safe path
        status_.is_safe = true;
        status_.pull_out_path = *pull_out_path;
        status_.pull_out_start_pose = pull_out_start_pose;
        status_.planner_type = planner->getPlannerType();
        break;
      }
    }
    if (status_.is_safe) {
      break;
    }
    // pull out start pose is not current_pose(index > 0), so need back.
    status_.back_finished = false;
  }
}

void PullOutModule::updatePullOutStatus()
{
  const auto & route_handler = planner_data_->route_handler;
  const auto & current_pose = planner_data_->self_pose->pose;
  const auto & goal_pose = planner_data_->route_handler->getGoalPose();

  status_.current_lanes = util::getExtendedCurrentLanes(planner_data_);
  status_.pull_out_lanes = util::getExtendedCurrentLanes(planner_data_);//pull_out_utils::getPullOutLanes(planner_data_);

  // combine road and shoulder lanes
  status_.lanes =
    util::generateDrivableLanesWithShoulderLanes(status_.current_lanes, status_.pull_out_lanes);

  // search pull out start candidates backward
  std::vector<Pose> start_pose_candidates;
  {
    if (parameters_.enable_back) {
      // the first element is current_pose
      start_pose_candidates = searchBackedPoses();
    } else {
      // pull_out_start candidate is only current pose
      start_pose_candidates.push_back(current_pose);
    }
  }

  if (parameters_.search_priority == "efficient_path") {
    planWithPriorityOnEfficientPath(start_pose_candidates, goal_pose);
  } else if (parameters_.search_priority == "short_back_distance") {
    planWithPriorityOnShortBackDistance(start_pose_candidates, goal_pose);
  } else {
    ErrorLog("search_priority should be efficient_path or short_back_distance, but %s is given.",
      parameters_.search_priority.c_str());
  }

  if (!status_.is_safe) {
    ErrorLogThrottle(5000, "Not found safe pull out path");
    status_.is_safe = false;
    return;
  }

  checkBackFinished();
  if (!status_.back_finished) {
    status_.backward_path = pull_out_utils::getBackwardPath(
      *route_handler, status_.pull_out_lanes, current_pose, status_.pull_out_start_pose,
      parameters_.backward_velocity);
  }

  // Update status
  status_.lane_follow_lane_ids = util::getIds(status_.current_lanes);
  status_.pull_out_lane_ids = util::getIds(status_.pull_out_lanes);
}

// make this class?
std::vector<Pose> PullOutModule::searchBackedPoses()
{
  const auto current_pose = planner_data_->self_pose->pose;

  // get backward shoulder path
  const auto arc_position_pose =
    lanelet::utils::getArcCoordinates(status_.pull_out_lanes, current_pose);
  const double check_distance = parameters_.max_back_distance + 30.0;  // buffer
  auto backward_shoulder_path = planner_data_->route_handler->getCenterLinePath(
    status_.pull_out_lanes, arc_position_pose.length - check_distance,
    arc_position_pose.length + check_distance);

  // lateral shift to current_pose
  const double distance_from_center_line = arc_position_pose.distance;
  for (auto & p : backward_shoulder_path.points) {
    p.point.pose = calcOffsetPose(p.point.pose, 0, distance_from_center_line, 0);
  }

  // check collision between footprint and object at the backed pose
  const auto local_vehicle_footprint = createVehicleFootprint(vehicle_info_);
  std::vector<Pose> backed_poses;
  for (double back_distance = 0.0; back_distance <= parameters_.max_back_distance;
       back_distance += parameters_.backward_search_resolution) {
    const auto backed_pose = calcLongitudinalOffsetPose(
      backward_shoulder_path.points, current_pose.position, -back_distance);
    if (!backed_pose) {
      continue;
    }

    if (util::checkCollisionBetweenFootprintAndObjects(
          local_vehicle_footprint, *backed_pose, *(planner_data_->dynamic_object),
          parameters_.collision_check_margin)) {
      break;  // poses behind this has a collision, so break.
    }

    backed_poses.push_back(*backed_pose);
  }
  return backed_poses;
}

bool PullOutModule::isOverlappedWithLane(
  const lanelet::ConstLanelet & candidate_lanelet,
  const tier4_autoware_utils::LinearRing2d & vehicle_footprint)
{
  for (const auto & point : vehicle_footprint) {
    if (boost::geometry::within(point, candidate_lanelet.polygon2d().basicPolygon())) {
      return true;
    }
  }

  return false;
}

bool PullOutModule::hasFinishedPullOut() const
{
  if (!status_.back_finished) {
    return false;
  }

  // check ego car is close enough to goal pose
  const auto current_pose = planner_data_->self_pose->pose;
  const auto arclength_current =
    lanelet::utils::getArcCoordinates(status_.current_lanes, current_pose);
  const auto arclength_pull_out_end =
    lanelet::utils::getArcCoordinates(status_.current_lanes, status_.pull_out_path.end_pose);

  // has passed pull out end point
  return arclength_current.length - arclength_pull_out_end.length >
         parameters_.pull_out_finish_judge_buffer;
}

void PullOutModule::checkBackFinished()
{
  // check ego car is close enough to pull out start pose
  const auto current_pose = planner_data_->self_pose->pose;
  const auto distance =
    tier4_autoware_utils::calcDistance2d(current_pose, status_.pull_out_start_pose);

  const bool is_near = distance < parameters_.th_arrived_distance;
  const double ego_vel = util::l2Norm(planner_data_->self_odometry->twist.twist.linear);
  const bool is_stopped = ego_vel < parameters_.th_stopped_velocity;

  if (!status_.back_finished && is_near && is_stopped) {
    InfoLog("back finished");
    status_.back_finished = true;

    // request pull_out approval
    waitApproval();
    removeRTCStatus();
    uuid_ = generateUUID();
    current_state_ = BT::NodeStatus::SUCCESS;  // for breaking loop
  }
}

bool PullOutModule::isStopped()
{
  odometry_buffer_.push_back(planner_data_->self_odometry);
  // Delete old data in buffer
  while (true) {
    const auto time_diff = migration_utils::getDuration(
      odometry_buffer_.back()->header.stamp,odometry_buffer_.front()->header.stamp);
    if (migration_utils::getSecFromDuration(time_diff) < parameters_.th_stopped_time) {
      break;
    }
    odometry_buffer_.pop_front();
  }
  bool is_stopped = true;
  for (const auto & odometry : odometry_buffer_) {
    const double ego_vel = util::l2Norm(odometry->twist.twist.linear);
    if (ego_vel > parameters_.th_stopped_velocity) {
      is_stopped = false;
      break;
    }
  }
  return is_stopped;
}

bool PullOutModule::hasFinishedCurrentPath()
{
  const auto current_path = getCurrentPath();
  const auto current_path_end = current_path.points.back();
  const auto self_pose = planner_data_->self_pose->pose;
  const bool is_near_target = tier4_autoware_utils::calcDistance2d(current_path_end, self_pose) <
                              parameters_.th_arrived_distance;

  return is_near_target && isStopped();
}

TurnSignalInfo PullOutModule::calcTurnSignalInfo() const
{
  TurnSignalInfo turn_signal{};  // output
  const auto & current_pose = planner_data_->self_pose->pose;

  // turn on hazard light when backward driving
  if (!status_.back_finished) {
    turn_signal.hazard_signal.command = HazardLightsCommand_Constants::ENABLE;
    const auto back_start_pose = isWaitingApproval() ? current_pose : *last_approved_pose_;
    turn_signal.desired_start_point = back_start_pose;
    turn_signal.required_start_point = back_start_pose;
    // pull_out start_pose is same to backward driving end_pose
    turn_signal.required_end_point = status_.pull_out_path.start_pose;
    turn_signal.desired_end_point = status_.pull_out_path.start_pose;
    return turn_signal;
  }

  // turn on right signal until passing pull_out end point
  const auto path = getFullPath();
  // pull out path does not overlap
  const double distance_from_end = motion_utils::calcSignedArcLength(
    path.points, status_.pull_out_path.end_pose.position, current_pose.position);
  if (distance_from_end < parameters_.pull_out_finish_judge_buffer) {
    turn_signal.turn_signal.command = TurnIndicatorsCommand_Constants::ENABLE_RIGHT;
  } else {
    turn_signal.turn_signal.command = TurnIndicatorsCommand_Constants::DISABLE;
  }

  turn_signal.desired_start_point = status_.pull_out_path.start_pose;
  turn_signal.required_start_point = status_.pull_out_path.start_pose;
  turn_signal.required_end_point = status_.pull_out_path.end_pose;
  turn_signal.desired_end_point = status_.pull_out_path.end_pose;

  return turn_signal;
}

void PullOutModule::setDebugData() const
{
  using marker_utils::createPathMarkerArray;
  using marker_utils::createPoseMarkerArray;

  const auto add = [this](const MarkerArray & added) {
    tier4_autoware_utils::appendMarkerArray(added, &debug_marker_);
  };

  debug_marker_.markers.clear();
  add(createPoseMarkerArray(status_.pull_out_start_pose, "pull_out_start_pose", 0, 0.9, 0.3, 0.3));
  add(createPathMarkerArray(getFullPath(), "full_path", 0, 0.0, 0.5, 0.9));
}
}  // namespace behavior_path_planner
