#include "scenario_selector.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"

#include <lanelet2_extension/utility/message_conversion.h>
#include <lanelet2_extension/utility/query.h>

#include <lanelet2_core/geometry/BoundingBox.h>
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/LineString.h>
#include <lanelet2_core/geometry/Point.h>
#include <lanelet2_core/geometry/Polygon.h>

#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace
{
template <class T>
void onData(const T & data, T * buffer)
{
  *buffer = data;
}

std::shared_ptr<lanelet::ConstPolygon3d> findNearestParkinglot(
  const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
  const lanelet::BasicPoint2d & current_position)
{
  const auto all_parking_lots = lanelet::utils::query::getAllParkingLots(lanelet_map_ptr);

  const auto linked_parking_lot = std::make_shared<lanelet::ConstPolygon3d>();
  const auto result = lanelet::utils::query::getLinkedParkingLot(
    current_position, all_parking_lots, linked_parking_lot.get());

  if (result) {
    return linked_parking_lot;
  } else {
    return {};
  }
}

std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> getCurrentPose()
{
  AC_ROS::geometry_msgs::msg::TransformStamped tf_current_pose;

  std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> p = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>();
  p->header = tf_current_pose.header;
  p->pose.orientation = tf_current_pose.transform.rotation;
  p->pose.position.x = tf_current_pose.transform.translation.x;
  p->pose.position.y = tf_current_pose.transform.translation.y;
  p->pose.position.z = tf_current_pose.transform.translation.z;

  return p;
}

bool isInParkingLotGenId(
    const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
    const AC_ROS::geometry_msgs::msg::Pose & current_pose ,int & current_parking_id)
{
    const auto & p = current_pose.position;
    const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);

    const auto nearest_parking_lot = 
        findNearestParkinglot(lanelet_map_ptr, search_point.basicPoint2d());

    if (!nearest_parking_lot) {
        return false;
    }
    current_parking_id = nearest_parking_lot->id();

    return lanelet::geometry::within(search_point, nearest_parking_lot->basicPolygon());
}

bool isInLane(
  const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
  const AC_ROS::geometry_msgs::msg::Point & current_pos)
{
  const auto & p = current_pos;
  const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);

  std::vector<std::pair<double, lanelet::Lanelet>> nearest_lanelets =
    lanelet::geometry::findNearest(lanelet_map_ptr->laneletLayer, search_point.basicPoint2d(), 1);

  if (nearest_lanelets.empty()) {
    return false;
  }

  const auto nearest_lanelet = nearest_lanelets.front().second;

  return lanelet::geometry::within(search_point, nearest_lanelet.polygon3d());
}

bool isInParkingLot(
  const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
  const AC_ROS::geometry_msgs::msg::Pose & current_pose)
{
  const auto & p = current_pose.position;
  const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);

  const auto nearest_parking_lot =
    findNearestParkinglot(lanelet_map_ptr, search_point.basicPoint2d());

  if (!nearest_parking_lot) {
    return false;
  }

  return lanelet::geometry::within(search_point, nearest_parking_lot->basicPolygon());
}

bool isNearTrajectoryEnd(
  const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> trajectory,
  const AC_ROS::geometry_msgs::msg::Pose & current_pose, const double th_dist)
{
  if (!trajectory || trajectory->points.empty()) {
    return false;
  }

  const auto & p1 = current_pose.position;
  const auto & p2 = trajectory->points.back().pose.position;

  const auto dist = std::hypot(p1.x - p2.x, p1.y - p2.y);

  return dist < th_dist;
}

bool isStopped(
  const std::deque<std::shared_ptr<AC_ROS::geometry_msgs::msg::TwistStamped>> & twist_buffer,
  const double th_stopped_velocity_mps)
{
  for (const auto & twist : twist_buffer) {
    if (std::abs(twist->twist.linear.x) > th_stopped_velocity_mps) {
      return false;
    }
  }
  return true;
}

}  // namespace

namespace planning
{
namespace scenario_selector
{
std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory>
Scenario_selector::getScenarioTrajectory(const std::string & scenario)
{
  if (scenario == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::LANEDRIVING) {
    return lane_driving_trajectory_;
  }
  if (scenario == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING) {
    return parking_trajectory_;
  }
  ErrorLogStream("invalid scenario argument: " << scenario);
  return lane_driving_trajectory_;
}

std::string Scenario_selector::selectScenarioByPosition()
{
  const auto is_in_lane = isInLane(lanelet_map_ptr_, current_pose_->pose.position);
  const auto is_goal_in_lane = isInLane(lanelet_map_ptr_, route_->goal_pose.position);
  const auto is_in_parking_lot = isInParkingLot(lanelet_map_ptr_, current_pose_->pose);

  if (current_scenario_ == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::EMPTY) {
    if (is_in_lane && is_goal_in_lane) {
      return AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::LANEDRIVING;
    } else if (is_in_parking_lot) {
      return AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING;
    } else {
      return AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::LANEDRIVING;
    }
  }

  if (current_scenario_ == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::LANEDRIVING) {
    if (is_in_parking_lot && !is_goal_in_lane) {
      return AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING;
    }
  }

  if (current_scenario_ == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING) {
    if (is_parking_completed_ && is_in_lane) {
      is_parking_completed_ = false;
      return AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::LANEDRIVING;
    }
  }

  return current_scenario_;
}

void Scenario_selector::updateCurrentScenario()
{
  const auto prev_scenario = current_scenario_;

  const auto scenario_trajectory = getScenarioTrajectory(current_scenario_);
  const auto is_near_trajectory_end =
    isNearTrajectoryEnd(scenario_trajectory, current_pose_->pose, th_arrived_distance_m_);

  const auto is_stopped = isStopped(twist_buffer_, th_stopped_velocity_mps_);

  if (is_near_trajectory_end && is_stopped) {
    current_scenario_ = selectScenarioByPosition();
    InfoLogStream("current_scenario_: " << current_scenario_);
  }

  if (current_scenario_ != prev_scenario) {
    InfoLogStream("scenario changed: " << prev_scenario << " -> " << current_scenario_);
  }
}

void Scenario_selector::onMap(
  const std::shared_ptr<AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin> msg)
{
  lanelet_map_ptr_ = std::make_shared<lanelet::LaneletMap>();
  lanelet::utils::conversion::fromBinMsg(
    *msg, lanelet_map_ptr_, &traffic_rules_ptr_, &routing_graph_ptr_);
  route_handler_ = std::make_shared<route_handler::RouteHandler>(*msg);
}

void Scenario_selector::onRoute(
  const std::shared_ptr<AC_ROS::autoware_planning_msgs::msg::LaneletRoute> msg)
{
  parking_trajectory_ = nullptr;
  route_ = msg;
  current_scenario_ = AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::EMPTY;
}

void Scenario_selector::onOdom(const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> msg)
{
  auto twist = std::make_shared<AC_ROS::geometry_msgs::msg::TwistStamped>();
  twist->header = msg->header;
  twist->twist = msg->twist.twist;

  twist_ = twist;
  twist_buffer_.push_back(twist);

  current_pose_ = std::make_shared<AC_ROS::geometry_msgs::msg::PoseStamped>(); 
  current_pose_->header = msg->header;
  current_pose_->pose = msg->pose.pose;

  // std::cout << " current_pose_:x = "  << current_pose_->pose.position.x 
  //         << " :y = " << current_pose_->pose.position.y
  //         << std::endl;

  // Delete old data in buffer
  
  while (true) {
    const auto time_diff = migration_utils::getDuration(msg->header.stamp,twist_buffer_.front()->header.stamp);

    if (migration_utils::getSecFromDuration(time_diff) < th_stopped_time_sec_ 
        && migration_utils::getSecFromDuration(time_diff) >= 0.0) {
      break;
    }

    twist_buffer_.pop_front();
  }
}

void Scenario_selector::onParkingState(const std::shared_ptr<AC_ROS::std_msgs::msg::Bool> msg)
{
  is_parking_completed_ = msg->data;
}

bool Scenario_selector::isDataReady()
{
  // std::cout << " isDataReady:::" << merge_state_ << std::endl;
  if (!current_pose_) {
    InfoLogThrottle(5000,"Waiting for current pose.");
    // std::cout << " Waiting for current pose." << std::endl;
    return false;
  }

  if (!twist_) {
    InfoLogThrottle(5000,"Waiting for twist.");
    return false;
  }

  if (!lanelet_map_ptr_) {
    InfoLogThrottle(5000,"Waiting for lanelet map.");
    // std::cout << " Waiting for lanelet map." << std::endl;
    return false;
  }

  // pub pose in map event route is not ready;
  ACRT::kq_msgs::msg::PoseInMap pose_in_map;
  lanelet::ConstLanelets current_lanelets;
  int current_parking_id = -1;
  const auto is_in_lane = isInLaneGenId(lanelet_map_ptr_, current_pose_->pose,current_lanelets);
  const auto is_in_parking_lot = isInParkingLotGenId(lanelet_map_ptr_, current_pose_->pose,current_parking_id);
  if(!is_in_lane){
      pose_in_map.lanelet_ids.clear();
  }else{
    for(const auto& lanelet : current_lanelets){
      pose_in_map.lanelet_ids.push_back(lanelet.id());
    }
  }

  if(!is_in_parking_lot){
      pose_in_map.parking_lot_id = -1;
  }else{
    pose_in_map.parking_lot_id = current_parking_id;
  }
  pose_in_map.prepare_to_dispose = 0;

  if (!route_) {
    InfoLogThrottle(5000,"Waiting for route.");
    m_poseInMapPubProvider.sendEvent(&pose_in_map);
    return false;
  }

  // Check route handler is ready
  route_handler_->setRoute(*route_);
  if (!route_handler_->isHandlerReady()) {
    WarnLogThrottle(5000, "Waiting for route handler.");
    return false;
  }

  // 1.pub pre request pose in map if current_pose is route's prepare_lanelet
  // 2.pub dist if current_pose is in route;
  if (!current_lanelets.empty()) {
    // check if current_lanelet is in route
    bool found_current_lanelet = false;
    double finish_distance = 0.0;
    for (auto llt : current_lanelets) {
      for (const auto & segment : route_->segments) {
        for (const auto & primitive : segment.primitives) {

          if (found_current_lanelet) {
            //calc the meta meterial total length
            lanelet::ConstLanelet lanelet = lanelet_map_ptr_->laneletLayer.get(primitive.id);
            finish_distance += lanelet::utils::getLaneletLength3d(lanelet);
            continue;
          }

          if (primitive.id == llt.id()) {
            found_current_lanelet = true;
            //check if the lanelet need to require dispose pose
            int current_prepare_dispose = 0;
            const auto & attributes = llt.attributes();

            for (const auto & [key, value] : attributes) {
              if (key == "prepare_dispose") {
                // std::string str = static_cast<std::ostringstream&>(std::ostringstream() << value).str();
                current_prepare_dispose = std::stoll(value.value());
                break;
              }
            }

            if (current_prepare_dispose != 0) {
              //check if distance is less than the threshold
              double dist = 0.0;
              lanelet::ArcCoordinates arc_coordinates;
              //check if lanelet's arc coordinates
              double dist_threshold = 0.0;
              const auto & centerline_2d = lanelet::utils::to2D(llt.centerline());
              auto lanelet_length = static_cast<double>(boost::geometry::length(centerline_2d));
              const auto lanelet_point = lanelet::utils::conversion::toLaneletPoint(current_pose_->pose.position);
              arc_coordinates = lanelet::geometry::toArcCoordinates(centerline_2d, lanelet::utils::to2D(lanelet_point).basicPoint());
              dist = lanelet_length - arc_coordinates.length;
              // std::cout << "in prepare dispose lane:dist:" << dist << ", dist_threshold: " << dist_threshold << "dist_to_goal_temp:" << std::endl;
              if (dist > dist_to_goal_temp_) {
                current_prepare_dispose = 0;
              }
            }
            pose_in_map.prepare_to_dispose = current_prepare_dispose;

            lanelet::ConstLanelet lanelet = lanelet_map_ptr_->laneletLayer.get(primitive.id);
            lanelet::ArcCoordinates arc_coordinates;
            const auto & centerline_2d = lanelet::utils::to2D(lanelet.centerline());
            auto lanelet_length = static_cast<double>(boost::geometry::length(centerline_2d));
            const auto lanelet_point = lanelet::utils::conversion::toLaneletPoint(current_pose_->pose.position);
            arc_coordinates = lanelet::geometry::toArcCoordinates(centerline_2d, lanelet::utils::to2D(lanelet_point).basicPoint());
            finish_distance = lanelet_length - arc_coordinates.length;
          }
        }
      }
    }
    pose_in_map.finish_distance = finish_distance;
  }
  m_poseInMapPubProvider.sendEvent(&pose_in_map);
  return true;
}

double getPoint2LineMinDist(AC_ROS::geometry_msgs::msg::Pose pose,
  std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> traj_ptr){
    double mindis = 100000;
    if(traj_ptr == nullptr) return mindis;
    auto points = traj_ptr->points;
    for (int i = 0; i < int(points.size()); i++) {
        double x1 = pose.position.x;
        double y1 = pose.position.y;
        double x2 = points[i].pose.position.x;
        double y2 = points[i].pose.position.y;
        double dis = std::hypot(x2 - x1, y2 - y1);
        if(mindis > dis) mindis = dis;
    }
    return mindis;
}

double getPointDist(AC_ROS::geometry_msgs::msg::Pose pose1,AC_ROS::geometry_msgs::msg::Pose pose2){
    return std::hypot(pose1.position.x - pose2.position.x, pose1.position.y - pose2.position.y);
}

bool Scenario_selector::parkingEndisGoal2(){
    if((parking_trajectory_ == nullptr)|| (goal2_pose_ == nullptr)) return false;
    return getPointDist(parking_trajectory_->points.back().pose,goal2_pose_->pose) < 1.0;
}

bool Scenario_selector::parkingStartisGoal1(){
    if(parking_trajectory_ == nullptr) return false;
    return getPointDist(parking_trajectory_->points[0].pose,route_->goal_pose) < 1.0;
}

// size_t Scenario_selector::onwhichTrajectory(int direction){
//     size_t onTrajectory = ON_LD_TRAJECTORY;
//     if(lane_driving_trajectory_ == nullptr) return ON_PARKING_TRAJECTORY;
//     if(parking_trajectory_ == nullptr) return ON_LD_TRAJECTORY;
//     auto toLDDist = getPoint2LineMinDist( current_pose_->pose,lane_driving_trajectory_);
//     auto toParkingDist = getPoint2LineMinDist( current_pose_->pose,parking_trajectory_);
//     if(toParkingDist < toLDDist){
//         onTrajectory = ON_PARKING_TRAJECTORY;
//     }
//     auto p1 = current_pose_->pose.position;
//     auto p2 = goal2_pose_->pose.position;
//     auto p3 =parking_trajectory_->points[1].pose.position;
//
//     if((toLDDist < 1.0)&&(toParkingDist < 1.0)){
//         if(direction == PARKING_MERGE_LD){
//             p3 = parking_trajectory_->points[parking_trajectory_->points.size() - 2].pose.position;
//         }
//         double dx1 = p2.x - p1.x;
//         double dy1 = p2.y - p1.y;
//         double dx2 = p3.x - p2.x;
//         double dy2 = p3.y - p2.y;
//         double cross = dx1*dy2 - dy1*dx2;//向量叉乘
//         if(cross > 0){//右角
//             onTrajectory = ON_PARKING_TRAJECTORY;
//         }else{
//             onTrajectory = ON_LD_TRAJECTORY;
//         }
//     }
//     return onTrajectory;
// }

size_t Scenario_selector::onwhichTrajectory(int direction){
    if(lane_driving_trajectory_ == nullptr) return ON_PARKING_TRAJECTORY;
    if((parking_trajectory_ == nullptr)||(parking_trajectory_->points.size() < 2)) return ON_LD_TRAJECTORY;
    if(direction == PARKING_MERGE_LD){
        auto cur_idx = motion_utils::findNearestIndex(parking_trajectory_->points, current_pose_->pose,2.0);
        auto goal2_idx = motion_utils::findNearestIndex(parking_trajectory_->points, goal2_pose_->pose,2.0);
        if(cur_idx == boost::none) return ON_LD_TRAJECTORY;
        return (*cur_idx < *goal2_idx)? ON_PARKING_TRAJECTORY : ON_LD_TRAJECTORY;
    }else{
        auto cur_idx = motion_utils::findNearestIndex(parking_trajectory_->points, current_pose_->pose,2.0);
        if(cur_idx == boost::none) return ON_LD_TRAJECTORY;
        return (*cur_idx > 1)? ON_PARKING_TRAJECTORY : ON_LD_TRAJECTORY;
    }
}

size_t findNearestPointIndex(std::shared_ptr<Trajectory> trajectory,
    AC_ROS::geometry_msgs::msg::Pose pose){
    double min_dist = 10000;
    size_t index = 0;
    for(size_t i = 0; i < trajectory->points.size(); i++){
        double dist = getPointDist(trajectory->points[i].pose,pose);
        if(min_dist >dist) {
            min_dist = dist;
            index = i;
        }
    }
    return index;
}

void Scenario_selector::pubGoal1(){
    ACRT::geometry_msgs::msg::PoseStamped goal_pose;
    std::cout<<"pub goal1----route:"<<route_->goal_pose.position.x<<","<<route_->goal_pose.position.y<<std::endl;
    std::cout<<"pub goal1----goal1:"<<goal1_pose_->pose.position.x<<","<<goal1_pose_->pose.position.y<<std::endl;
    goal_pose.header = twist_->header;
    // goal_pose.pose = goal1_pose_->pose;
    goal_pose.pose = goal1_pose_->pose;
    m_goalPubProvider.sendEvent(&goal_pose);
}

bool Scenario_selector::isInLaneGenId(
    const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
    const AC_ROS::geometry_msgs::msg::Pose & current_pos,lanelet::ConstLanelets & current_lanelets)
{
    const auto & p = current_pos.position;
    const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);

    lanelet::ConstLanelets all_lanelets = lanelet::utils::query::laneletLayer(lanelet_map_ptr);
    lanelet::ConstLanelets road_lanelets = lanelet::utils::query::roadLanelets(all_lanelets);
    // lanelet::ConstLanelets current_lanelets;
    return lanelet::utils::query::getCurrentLanelets(road_lanelets, current_pos, current_lanelets);
    
}

void Scenario_selector::getMergedTraj(int8_t direction,std::shared_ptr<Trajectory> merged_traj_ptr){
    if (direction == PARKING_MERGE_LD){//parking 拼接 LD
        merged_traj_ptr->header = parking_trajectory_->header;
        for (auto& point : parking_trajectory_->points) {
            merged_traj_ptr->points.push_back(point);
        }

        auto idx =findNearestPointIndex(lane_driving_trajectory_,merged_traj_ptr->points.back().pose);//获取拼接点的索引

        //判断goal2是否在LD轨迹上，如果在，则与LD轨迹拼接
        if(getPointDist(goal2_pose_->pose,lane_driving_trajectory_->points[idx].pose) < 1.0){
            for(auto& point : merged_traj_ptr->points){
                point.pose.position.z = lane_driving_trajectory_->points[idx].pose.position.z;
            }
            merged_traj_ptr->points.back().longitudinal_velocity_mps = th_connection_point_velocity_/3.6;//修改PARKING轨迹最后一个点速度为5km/h
            for (size_t i = idx; i < lane_driving_trajectory_->points.size(); i++) {
                // 拼接时跳过重复点
                if(getPointDist(merged_traj_ptr->points.back().pose,lane_driving_trajectory_->points[i].pose) < 0.5) continue;

                merged_traj_ptr->points.push_back(lane_driving_trajectory_->points[i]);
                //将拼接轨迹的速度限制为5km/h 需求
                // if(lane_driving_trajectory_->points[i].longitudinal_velocity_mps < 5.0/3.6) {
                //     merged_traj_ptr->points.back().longitudinal_velocity_mps = 5.0/3.6;
                // }
            }
        }
    }else if(direction == LD_MERGE_PARKING){//LD 拼接 Parking
        merged_traj_ptr->header = lane_driving_trajectory_->header;
        for (auto& point : lane_driving_trajectory_->points) {
            merged_traj_ptr->points.push_back(point);
        }
        merged_traj_ptr->points.back().longitudinal_velocity_mps = th_connection_point_velocity_/3.6;

        for (auto& point : parking_trajectory_->points) {
            auto dst = getPointDist(point.pose,merged_traj_ptr->points.back().pose);
            if(dst < 0.5) continue;
            merged_traj_ptr->points.push_back(point);
            merged_traj_ptr->points.back().pose.position.z = lane_driving_trajectory_->points.back().pose.position.z;
        }
    }
}

bool goal1isRouteGoal(const AC_ROS::geometry_msgs::msg::Point & goal1, const AC_ROS::geometry_msgs::msg::Point & route_goal){
    double dist = std::hypot(goal1.x - route_goal.x, goal1.y - route_goal.y);
    return dist < 2.0;
}

void Scenario_selector::changeScenario(){
    if(parking_trajectory_ != nullptr){
        if(parkingEndisGoal2()&&isInLane(lanelet_map_ptr_, goal2_pose_->pose.position)){
            if(current_scenario_ == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING){//处于PARKING轨迹的最后一段，切换为LANEDRIVING
                current_scenario_ = AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::LANEDRIVING;
            }else if(recv_new_goal1_ && goal1isRouteGoal(goal1_pose_->pose.position,route_->goal_pose.position)){//处于PARKING轨迹的后一段，场景切换完后，发布goal1，生成LD轨迹
                recv_new_goal1_ = false;
                if(recved_goal2_){
                    recved_goal2_ = false;
                    pubGoal1();
                }
            }
        }
    }
}

void Scenario_selector::LD2Parking(){
    // LD 拼接 Parking
    getMergedTraj(LD_MERGE_PARKING,merged_traj_ptr_);
    merge_state_ = MergeStateEnum::LD2PARKING_MERGE;
    publishTrajectory(merged_traj_ptr_);
    if (onwhichTrajectory(LD_MERGE_PARKING) == ON_PARKING_TRAJECTORY){//在parking轨迹上
        current_scenario_ = AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING;
        std::cout<<"---test----xx--select scenario  parking"<<std::endl;
    }
}

void Scenario_selector::parking2LD(){
    // Parking 轨迹拼接 LD轨迹
    if(onwhichTrajectory(PARKING_MERGE_LD) == ON_LD_TRAJECTORY){//车辆当前在LD轨迹上，则只发布LD轨迹
        merge_state_ = MergeStateEnum::PARKING2LD_LD;
        publishTrajectory(lane_driving_trajectory_);
        return;
    }
    merge_state_ = MergeStateEnum::PARKING2LD_MERGE;
    getMergedTraj(PARKING_MERGE_LD,merged_traj_ptr_);//否则，车辆在parking轨迹上，则拼接parking和LD轨迹
    publishTrajectory(merged_traj_ptr_);
}

void Scenario_selector::mergeTrajectory(){
    if(current_scenario_ == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::LANEDRIVING){
        if(isInLane(lanelet_map_ptr_, goal2_pose_->pose.position)){//goal2 在车道内，从freespace 驶离的场景
            parking2LD();
        }else{
            if(parkingStartisGoal1()){//freespace 驶入的场景
                LD2Parking();
            }else{//处理轨迹无法拼接的情况
                if(!isInLane(lanelet_map_ptr_, current_pose_->pose.position)){//重新给定freespace内的起点
                    current_scenario_ = AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING;
                    std::cout<<"---test------select scenario  parking"<<std::endl;
                }else{
                    merge_state_ = MergeStateEnum::GOAL1ERRORSTATE_LD;//重新给定LD上的起点
                    publishTrajectory(lane_driving_trajectory_);
                }
            }
        }
    }else if(current_scenario_ == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING){
        merge_state_ = MergeStateEnum::LDPARKING_PARKING;//处于freespace内,发送parking轨迹
        publishTrajectory(parking_trajectory_);//只发送parking轨迹
    }
}

//拼接主函数 LD为LaneDriving简写
void Scenario_selector::mergeTrajmain(){
    merged_traj_ptr_ = std::make_shared<Trajectory>();

    if((lane_driving_trajectory_ != nullptr)&& (parking_trajectory_!= nullptr)){
        mergeTrajectory();//需要对轨迹进行拼接
    }else if(lane_driving_trajectory_ != nullptr){//正常结构化行驶场景
        if(current_scenario_ == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::LANEDRIVING){
            merge_state_ = MergeStateEnum::LD_LD;//LD场景下，不需要拼接轨迹
            publishTrajectory(lane_driving_trajectory_);
        }
    }else if(parking_trajectory_ != nullptr){//只在freespace行驶场景
        if(current_scenario_ == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING){
            merge_state_ = MergeStateEnum::PARKING_PARKING;//FreeSpace场景下，不需要拼接轨迹
            publishTrajectory(parking_trajectory_);
        }
    }
    //对于停出场景，当前轨迹为PARKING是后一段时，先切换为LANEDRIVING再发布goal1
    changeScenario();
}

void Scenario_selector::onTimer(const core::ContextInfo& context, services::Timer::CycleId cycle)
{
  // current_pose_ = getCurrentPose();move into -->onOdom(...)

  if (!isDataReady()) {
    return;
  }

  // Initialize Scenario
  if (current_scenario_ == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::EMPTY) {
    current_scenario_ = selectScenarioByPosition();
  }

  updateCurrentScenario();
  ACRT::tier4_planning_msgs::msg::Scenario scenario;
  scenario.current_scenario = current_scenario_;

  if (current_scenario_ == AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING) {
    scenario.activating_scenarios.push_back(current_scenario_);
  }
  m_scenarioPubProvider.sendEvent(&scenario);
  mergeTrajmain();
  ACRT::std_msgs::msg::Bool pub_data;
  pub_data.data = isInLane(lanelet_map_ptr_, current_pose_->pose.position);
  m_isInLanePubProvider.sendEvent(&pub_data);
}

void Scenario_selector::onLaneDrivingTrajectory(
  const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> msg)
{
  lane_driving_trajectory_ = msg;
}

void Scenario_selector::onParkingTrajectory(
  const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> msg)
{
  parking_trajectory_ = msg;
}

std::ostream& operator<<(std::ostream& os, const MergeStateEnum& state) {
    switch (state) {
        case MergeStateEnum::DEFAULT_VALUE:
            os << "DEFAULT_VALUE";
            break;
        case MergeStateEnum::PARKING2LD_LD:
            os << "PARKING2LD_LD";
            break;
        case MergeStateEnum::PARKING2LD_MERGE:
            os << "PARKING2LD_MERGE";
            break;
        case MergeStateEnum::LD2PARKING_MERGE:
            os << "LD2PARKING_MERGE";
            break;
        case MergeStateEnum::GOAL1ERRORSTATE_LD:
            os << "GOAL1ERRORSTATE_LD";
            break;
        case MergeStateEnum::LDPARKING_PARKING:
            os << "LDPARKING_PARKING";
            break;
        case MergeStateEnum::PARKING_PARKING:
            os << "PARKING_PARKING";
            break;
        case MergeStateEnum::LD_LD:
            os << "LD_LD";
            break;
        default:
            os << "Unknown State";
            break;
    }
    return os;
}

void Scenario_selector::publishTrajectory(
  const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> msg)
{
    if(merge_state_ != pre_merge_state_){
        std::cout<<"merge_state_:"<<merge_state_<<std::endl;
        pre_merge_state_ = merge_state_;
    }
    ACRT::autoware_auto_planning_msgs::msg::Trajectory pub_event_;
    pub_event_.header = msg->header;
    pub_event_.points = msg->points;
    m_trajectoryPubProvider.sendEvent(&pub_event_);
}

//Initialize the runnable instance when it starts
bool Scenario_selector::init() noexcept
{
    auto ret = Scenario_selectorBase::init();
    if (!ret)
    {
        ErrorLog("Scenario_selector runnable init failure !");
        return false;
    }
    std::cout << " Scenario_selector::init() !!!" << std::endl;  
    current_scenario_ = AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::EMPTY;

    acfw::cs::client::CSClient& cs_client = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = cs_client.start("conf/user_parameters.json");
    if (result == acfw::cs::client::ErrorCode::SUCCESS){
        InfoLog("Scenario_selector cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED){
        InfoLog("Scenario_selector cs is already");
    }
    else{
        WarnLog("Scenario_selector cs init fail : %d", (int)result);
    }
    update_rate_ = 
          cs_client.get({ScenarioSelector, "update_rate"});
    th_max_message_delay_sec_ = 
          cs_client.get({ScenarioSelector, "th_max_message_delay_sec"});
    th_arrived_distance_m_ = 
          cs_client.get({ScenarioSelector, "th_arrived_distance_m"});
    th_stopped_time_sec_ = 
          cs_client.get({ScenarioSelector, "th_stopped_time_sec"});
    th_stopped_velocity_mps_ = 
          cs_client.get({ScenarioSelector, "th_stopped_velocity_mps"});
    is_parking_completed_ = 
          cs_client.get({ScenarioSelector, "is_parking_completed"});
    dist_to_goal_temp_ = 
          cs_client.get({ScenarioSelector, "dist_to_goal_temp"});
    th_connection_point_velocity_ = 
          cs_client.get({ScenarioSelector, "waypoints_velocity"});

    // Start timer
    const auto period_ms = (update_rate_ > 0)?(1000/update_rate_):(100);
    if (!initTimer(period_ms, 0)){
        ErrorLog("failed to init timer");
        return false;
    }
    return true;
}

bool Scenario_selector::initTimer(const int &period_ms, const int &delay)
{
    timer_.create(*this,
        std::chrono::milliseconds(period_ms),
        utils::FunctionBuilder(&Scenario_selector::onTimer, *this));
    timer_.startAfter(std::chrono::seconds(delay));

    return true;
}

//Export the runnable(Scenario_selector) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Scenario_selector)


}
}