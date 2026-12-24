#include "mission_planner.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/utils/Json.h"
#include <tier4_autoware_utils/tier4_autoware_utils.h>
#include "geometry_msgs.h"
#include "autoware_auto_planning_msgs.h"

#include <boost/optional/optional_io.hpp>
#include <motion_utils/trajectory/trajectory.h>

using namespace migration_utils;
using namespace AC_ROS::autoware_adapi_v1_msgs::msg;

namespace planning
{
using AC_ROS::autoware_planning_msgs::msg::LaneletPrimitive;
using AC_ROS::autoware_planning_msgs::msg::LaneletSegment;

namespace mission_planner
{
using motion_utils::calcLongitudinalOffsetToSegment;
//Initialize the runnable instance when it starts
bool Mission_planner::init() noexcept
{
    // Read domain_id from configuration
    auto configModule = getModule<module::ConfigurationModule>();
    auto parameters_ = configModule->parameters();
    std::string err;
    auto res = acfw::rte::utils::Json::parse(parameters_, err);
    auto domain_params = res["domain"];
    int domain_id = 0;
    if (domain_params.isNull()) {
        ErrorLog("parameters_: domain is null. Using domain_id 0");
    } else {
        domain_id = static_cast<int>(domain_params.numberValue());
        InfoLog("Using domain_id: %d", domain_id);
    }

    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");
    
    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("Mission_planner init, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("Mission_planner init, cs is already");
    }
    else
    {
        WarnLog("Mission_planner init, cs init fail : %d", (int)result);
    }
    auto ret = Mission_plannerBase::init();
    if (!ret)
    {
        ErrorLog("Mission_planner runnable init failure !");
        return false;
    }
    std::cout << " Mission_planner::init() !!!" << std::endl;

    forward_arrival_params = paramClient.get({MISSION_PLANNER_PARAM_SPACE, "forward_arrival_params"});
    backward_arrival_params = paramClient.get({MISSION_PLANNER_PARAM_SPACE, "backward_arrival_params"});

    planner_ = std::make_shared<planning::mission_planner::DefaultPlanner>();
    planner_->initialize();

    odometry_ = nullptr;
    init_offset_ = 0.0;

    arrival_checker_.vehicle_stop_checker_ = startModule<motion_utils::VehicleStateCheckerModule>(domain_id);
    if (arrival_checker_.vehicle_stop_checker_ == nullptr){
        std::cout << " start arrival_checker_.vehicle_stop_checker_ error !!!" << std::endl;
    }

    goal_pose_visualizer_ = startModule<GoalPoseVisualizer>(domain_id);
    if (goal_pose_visualizer_ == nullptr){
      std::cout << " start GoalPoseVisualizer error !!!" << std::endl;
    }

    vehicle_info_ = VehicleInfoUtil().getVehicleInfo();
    change_state(RouteState_Constants::UNSET);

    return true;
}

std::shared_ptr<lanelet::ConstPolygon3d> Mission_planner::findNearestParkingLot(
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

bool Mission_planner::isInLane(
    const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
    const AC_ROS::geometry_msgs::msg::Point & current_pos)
{
    const auto p = current_pos;
    const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);

    std::vector<std::pair<double, lanelet::Lanelet>> nearest_lanelets =
        lanelet::geometry::findNearest(lanelet_map_ptr->laneletLayer, search_point.basicPoint2d(), 1);

    if (nearest_lanelets.empty()) {
        return false;
    }

    const auto nearest_lanelet = nearest_lanelets.front().second;

    return lanelet::geometry::within(search_point, nearest_lanelet.polygon3d());
}

bool Mission_planner::isInParkingLot(
    const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
    const AC_ROS::geometry_msgs::msg::Pose & current_pose)
{
    const auto p = current_pose.position;
    const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);

    const auto nearest_parking_lot =
        findNearestParkingLot(lanelet_map_ptr, search_point.basicPoint2d());
    if (!nearest_parking_lot) {
        return false;
    }

    return lanelet::geometry::within(search_point, nearest_parking_lot->basicPolygon());
}

void Mission_planner::on_uniform_compaction(
    const AC_ROS::std_msgs::msg::Float64* msg)
{
    init_offset_ = msg->data;
}

double Mission_planner::calcDistance_(
    const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory &current_scenario_trajectory_,
    const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> msg, const AC_ROS::geometry_msgs::msg::PoseStamped &goal,
    const std::vector<double> &arrival_params, bool is_driving_forward)
{
    PoseStamped pose;
    pose.header = msg->header;
    pose.pose = msg->pose.pose;

    std::vector<AC_ROS::geometry_msgs::msg::Point> segment_points(2);

    segment_points.at(0) =
        current_scenario_trajectory_.points.at(current_scenario_trajectory_.points.size() - 1)
            .pose.position;
    segment_points.at(1) = goal.pose.position;

    double label_dist =
        tier4_autoware_utils::calcDistance2d(segment_points.at(0), segment_points.at(1));
    const double dist =
        motion_utils::calcLongitudinalOffsetToSegment(segment_points, 0, pose.pose.position);
    // std::cout << "dist: " << dist << std::endl;
    // std::cout << "label_dist: " << label_dist << std::endl;

    const double distance_ = is_driving_forward
                                 ? (dist <= label_dist ? arrival_params[0] : arrival_params[1])
                                 : (dist >= label_dist ? arrival_params[0] : arrival_params[1]);

    return distance_;
}


PoseStamped Mission_planner::transform_pose(const PoseStamped & input)
{
  PoseStamped output;
  output.header = input.header;
  output.pose = input.pose;
  return output;
}

void Mission_planner::change_route()
{
  arrival_checker_.reset_goal();
}  

void Mission_planner::change_route(const LaneletRoute & route)
{
  // arrival_checker_.reset_goal();
  PoseStamped goal;
  goal.header = route.header;
  goal.pose = route.goal_pose;
  arrival_checker_.reset_goal(goal);

  ACRT::autoware_planning_msgs::msg::LaneletRoute route_event;
  route_event.header = route.header;
  route_event.start_pose = route.start_pose;
  route_event.goal_pose = route.goal_pose;
  route_event.segments = route.segments;
  route_event.uuid = route.uuid;
  m_routePubProvider.sendEvent(&route_event);// pub_route_->publish(route);
  recv_route_ = true;
  AC_ROS::visualization_msgs::msg::MarkerArray marker_event_ = planner_->visualize(route);
  ACRT::visualization_msgs::msg::MarkerArray marker_event;
  marker_event.markers = marker_event_.markers;
  m_markerArrayPubProvider.sendEvent(&marker_event);// pub_marker_->publish(planner_->visualize(route));

  // 计算 route 的 centerline 长度
  double total_length = 0.0;
  if (route.segments.size() == 0) {
      std::cout<<"route segment size is 0"<<std::endl;
      return;
  }
  for (const auto & segment : route.segments) {
      for (const auto & primitive : segment.primitives) {
          lanelet::ConstLanelet lanelet = planner_->getLaneletPtr()->laneletLayer.get(primitive.id);
          total_length += lanelet::utils::getLaneletLength3d(lanelet);
      }
  }

  std::cout<<"mission plan length:"<<total_length<<std::endl;

  // 发布 route 的 centerline 长度
  ACRT::std_msgs::msg::Float64 length_msg;
  length_msg.data = total_length;
  m_routeLengthPubProvider.sendEvent(&length_msg);
}

void Mission_planner::change_state(std::uint16_t state)
{
  state_.stamp = migration_utils::getTimeStampNow();
  state_.state = state;
  ACRT::autoware_adapi_v1_msgs::msg::RouteState route_state_event;
  route_state_event.stamp = state_.stamp;
  route_state_event.state = state_.state;
  m_routeStatePubProvider.sendEvent(&route_state_event);// pub_state_->publish(state_);
}

LinearRing2d create_vehicle_footprint(
    const AC_ROS::geometry_msgs::msg::Pose &pose, const vehicle_info_util::VehicleInfo &vehicle_info,
    const double margin = 0.0)
{
    const auto &i = vehicle_info;

    const double x_front = i.front_overhang_m + i.wheel_base_m + margin;
    const double x_rear = -(i.rear_overhang_m + margin);
    const double y_left = i.wheel_tread_m / 2.0 + i.left_overhang_m + margin;
    const double y_right = -(i.wheel_tread_m / 2.0 + i.right_overhang_m + margin);

    std::vector<AC_ROS::geometry_msgs::msg::Point> geom_points;
    geom_points.push_back(tier4_autoware_utils::calcOffsetPose(pose, x_front, y_left, 0.0).position);
    geom_points.push_back(tier4_autoware_utils::calcOffsetPose(pose, x_front, y_right, 0.0).position);
    geom_points.push_back(tier4_autoware_utils::calcOffsetPose(pose, x_rear, y_right, 0.0).position);
    geom_points.push_back(tier4_autoware_utils::calcOffsetPose(pose, x_rear, y_left, 0.0).position);

    LinearRing2d footprint;
    for (const auto &geom_point : geom_points) {
        footprint.push_back(Point2d{geom_point.x, geom_point.y});
    }
    footprint.push_back(footprint.back());
    boost::geometry::correct(footprint);
    return footprint;
}

Pose Mission_planner::change_goal_to_centerline_with_init_offset(
    const std::shared_ptr<lanelet::LaneletMap> &lanelet_map_ptr,
    Pose goal_pose,
    double init_offset_) 
{
    // const lanelet::Point3d search_point(
    //     lanelet::InvalId, 
    //     goal_pose.position.x, 
    //     goal_pose.position.y, 
    //     goal_pose.position.z
    // );

    // std::vector<std::pair<double, lanelet::Lanelet>> nearest_lanelets =
    //     lanelet::geometry::findNearest(
    //         lanelet_map_ptr->laneletLayer, 
    //         search_point.basicPoint2d(), 
    //         1
    //     );

    lanelet::ConstLanelets all_lanelets = lanelet::utils::query::laneletLayer(lanelet_map_ptr);
    lanelet::ConstLanelets road_lanelets = lanelet::utils::query::roadLanelets(all_lanelets);
    lanelet::Lanelet goal_lanelet;
    if (!lanelet::utils::query::getClosestLanelet(road_lanelets, goal_pose, &goal_lanelet)) {
        std::cout<<"change_goal_to_centerline_with_init_offset1: goal_pose is not in road_lanelets"<<std::endl;
        return goal_pose;
    }

    // if (nearest_lanelets.empty()) {
    //     return goal_pose;
    // }
    // const auto nearest_lanelet = nearest_lanelets.front().second;
    
    lanelet::BasicPoint3d goal_basic_point(
        goal_pose.position.x, 
        goal_pose.position.y, 
        goal_pose.position.z
    );

    if (!lanelet::geometry::within(goal_basic_point, goal_lanelet.polygon3d())) {
        return goal_pose;
    }

    Pose center_pose =
        lanelet::utils::getClosestCenterPose(goal_lanelet, goal_pose.position);
    
    // 根据目标点位姿，修正偏移
    // create right/left bound
    tier4_autoware_utils::LineString2d right_bound;
    tier4_autoware_utils::LineString2d left_bound;

    for (const auto &point : goal_lanelet.rightBound()) {
    boost::geometry::append(right_bound, Point2d(point.x(), point.y()));
    }
    for (const auto &point : goal_lanelet.leftBound()) {
    boost::geometry::append(left_bound, Point2d(point.x(), point.y()));
    }

    double min_dist_to_left = std::numeric_limits<double>::max();
    double min_dist_to_right = std::numeric_limits<double>::max();
    // 在route中引入 vehicle_info
    const auto footprint_poly = create_vehicle_footprint(center_pose, vehicle_info_);
    // std::cout<<" planner_data_->parameters.vehicle_info.wheel_tread_m "<<planner_data_->parameters.vehicle_info.wheel_tread_m 
    // << " planner_data_->parameters.vehicle_info.left_overhang_m "<<planner_data_->parameters.vehicle_info.left_overhang_m
    // << std::endl;
    const double dist_to_right = boost::geometry::distance(footprint_poly, right_bound);
    const double dist_to_left = boost::geometry::distance(footprint_poly, left_bound);

    // 设置安全阈值 0.5
    min_dist_to_left = std::max(dist_to_left - 0.5, 0.0);
    min_dist_to_right = std::max(dist_to_right - 0.5, 0.0);

    if (init_offset_ < 0.0) {
        if (-min_dist_to_right > init_offset_) {
            std::cout << "min_dist_to_right " << min_dist_to_right << " min_dist_to_left " << min_dist_to_left << std::endl;
            std::cout << "before fix init_offset : " << init_offset_ << std::endl;
            init_offset_ = std::max(-min_dist_to_right, init_offset_);
            std::cout << "fix init_offset change right : " << init_offset_ << std::endl;
        }
    }
    if (init_offset_ > 0.0) {
        if (min_dist_to_left < init_offset_) {
            std::cout << "min_dist_to_right " << min_dist_to_right << " min_dist_to_left " << min_dist_to_left << std::endl;
            std::cout << "before fix init_offset : " << init_offset_ << std::endl;
            init_offset_ = std::min(min_dist_to_left, init_offset_);
            std::cout << "fix init_offset change left : " << init_offset_ << std::endl;
        }
    }

    std::cout << "refine goal without offset:: center_pose.position.x is " 
              << center_pose.position.x 
              << " center_pose.position.y is " 
              << center_pose.position.y 
              << std::endl;

    constexpr double BASE_OFFSET_THR = 1.0e-4;
    if (std::abs(init_offset_) > BASE_OFFSET_THR) {

        double yaw = tf2::getYaw(center_pose.orientation);
        center_pose.position.x -= std::sin(yaw) * init_offset_;
        center_pose.position.y += std::cos(yaw) * init_offset_;

        std::cout << "change_goal_to_centerline_with_init_offset:: init_offset_ is " 
                  << init_offset_ 
                  << std::endl;
        std::cout << "refine goal with offset:: center_pose.position.x is " 
                  << center_pose.position.x 
                  << " center_pose.position.y is " 
                  << center_pose.position.y 
                  << std::endl;
    }
    return center_pose;
}

Pose Mission_planner::change_goal_to_centerline( 
  const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,Pose goal_pose){
    const lanelet::Point3d search_point(lanelet::InvalId, goal_pose.position.x, goal_pose.position.y, goal_pose.position.z);

    std::vector<std::pair<double, lanelet::Lanelet>> nearest_lanelets = 
        lanelet::geometry::findNearest(lanelet_map_ptr->laneletLayer, search_point.basicPoint2d(), 1);

    if (nearest_lanelets.empty()) {
        return goal_pose;
    }
    const auto nearest_lanelet = nearest_lanelets.front().second;
    if(!lanelet::geometry::within(search_point, nearest_lanelet.polygon3d())){
        return goal_pose;
    }

    lanelet::ConstLanelets all_lanelets = lanelet::utils::query::laneletLayer(lanelet_map_ptr);
    lanelet::ConstLanelets road_lanelets = lanelet::utils::query::roadLanelets(all_lanelets);
    lanelet::Lanelet goal_lanelet;
    if (!lanelet::utils::query::getClosestLanelet(road_lanelets, goal_pose, &goal_lanelet)) {
        std::cout<<"change_goal_to_centerline1: goal_pose is not in road_lanelets"<<std::endl;
        return goal_pose;
    }
    std::cout<<"change_goal_to_centerline1: beafore goal_lanelet.id()"<<nearest_lanelet<<" after goal_lanelet.id()"<<goal_lanelet.id()<<std::endl;

    Pose center_pose = 
        lanelet::utils::getClosestCenterPose(goal_lanelet, goal_pose.position);

    return center_pose;
}

void Mission_planner::on_goal2(const std::shared_ptr<PoseStamped> msg)
{
    goal2_ptr_ = std::make_shared<PoseStamped>(*msg);
    if (((autoware_state_ == 2)||(state_.state == RouteState_Constants::UNSET)) &&
        (planner_->ready())&& odometry_ &&planner_->getLaneletPtr()){ //plan and pub route

        // using ResponseCode = autoware_adapi_v1_msgs::srv::SetRoutePoints::Response;
        DefaultPlanner::RoutePoints points;
        points.push_back(odometry_->pose.pose);
        points.push_back(goal2_ptr_->pose);

        LaneletRoute route = planner_->plan(points,1);
        if (route.segments.empty()) {
            return;
            // throw component_interface_utils::ServiceException(
            //     ResponseCode::ERROR_PLANNER_FAILED, "The planned route is empty.");
        }
        route.header.stamp = goal2_ptr_->header.stamp;
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({MISSION_PLANNER_PARAM_SPACE, "mission_planner_map_frame"});
        map_frame_ = static_cast<acfw::cs::client::String>(csValue);
        route.header.frame_id = map_frame_;

        change_route(route);
        change_state(RouteState_Constants::SET);
    }

    //publish goal2_fine
    ACRT::geometry_msgs::msg::PoseStamped pose_fine;
    pose_fine.header = goal2_ptr_->header;
    //pose_fine.pose = change_goal_to_centerline(planner_->getLaneletPtr(),transform_pose(*msg).pose);
    pose_fine.pose = change_goal_to_centerline_with_init_offset(
        planner_->getLaneletPtr(),transform_pose(*msg).pose, init_offset_);
    m_goal2FinePubProvider.sendEvent(&pose_fine);
} 

void Mission_planner::on_goal1(const std::shared_ptr<PoseStamped> msg)
{
    std::cout<<" on_goal1 start !!! "<<std::endl;
    ACRT::autoware_adapi_v1_msgs::srv::ClearRouteParams req_;
    auto result = m_clearRouteCliCaller.call(&req_, std::chrono::seconds(3), 
        utils::FunctionBuilder(&Mission_planner::onCallMethodClearroutecliReply, *this));
    
    if (!planner_->ready()) {
        //   throw component_interface_utils::ServiceException(
        //     ResponseCode::ERROR_PLANNER_UNREADY, "The planner is not ready.");
        ErrorLog("The planner is not ready.");
        // std::cout<<"The planner is not ready."<<std::endl;
        return; 
    }
    if (!odometry_) {
        //   throw component_interface_utils::ServiceException(
        //     ResponseCode::ERROR_PLANNER_UNREADY, "The vehicle pose is not received.");
        ErrorLog("The vehicle pose is not received.");
        // std::cout<<"The vehicle pose is not received."<<std::endl;
        return;
    }
    if(!planner_->getLaneletPtr()) {
        ErrorLog("The lanelet_map_ptr_ is not received.");
        // throw component_interface_utils::ServiceException(
        //     ResponseCode::ERROR_PLANNER_UNREADY, "The lanelet_map_ptr_ is not received.");
        // std::cout<<"The lanelet_map_ptr_ is not received."<<std::endl;
        return;
    }

    const auto is_in_lane = isInLane(planner_->getLaneletPtr(), odometry_->pose.pose.position);
    bool is_goal2_in_lane = false;
    if(goal2_ptr_ != nullptr){
        is_goal2_in_lane = isInLane(planner_->getLaneletPtr(), goal2_ptr_->pose.position);
    }
    // Convert route points.
    DefaultPlanner::RoutePoints points;
    if ((is_goal2_in_lane)&&(is_in_lane==false)){//按照场景，初始点设置为goal2
        std::cout<<"is goal2 in lane--"<<std::endl;
        PoseStamped pose2;
        pose2.header = goal2_ptr_->header;
        pose2.pose = goal2_ptr_->pose;
        points.push_back(change_goal_to_centerline(planner_->getLaneletPtr(),transform_pose(pose2).pose));
    }
    else{
        points.push_back(odometry_->pose.pose);
    }

    PoseStamped goal1pose;
    goal1pose.header = msg->header;
    goal1pose.pose = msg->pose;

    //publish goal1_fine 发送得到的goal1至freespace
    ACRT::geometry_msgs::msg::PoseStamped pose_fine;
    pose_fine.header = goal1pose.header;
    // pose_fine.pose = change_goal_to_centerline(planner_->getLaneletPtr(),transform_pose(goal1pose).pose);
    pose_fine.pose = change_goal_to_centerline_with_init_offset(
        planner_->getLaneletPtr(),transform_pose(goal1pose).pose, init_offset_);
    m_goal1FinePubProvider.sendEvent(&pose_fine);
    
    // points.push_back(change_goal_to_centerline(planner_->getLaneletPtr(),transform_pose(goal1pose).pose));
    points.push_back((pose_fine).pose);
    //-----------------------------------------------------------------------------

    // Plan route.
    DefaultPlanner::LaneletRoute route = planner_->plan(points,0);
    if (route.segments.empty()) {
        ErrorLog("The planned route is empty.");
        return;
    }
    route.header.stamp = goal1pose.header.stamp;
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({MISSION_PLANNER_PARAM_SPACE, "mission_planner_map_frame"});
    map_frame_ = static_cast<acfw::cs::client::String>(csValue);
    route.header.frame_id = map_frame_;
    // Update route.
    change_route(route);
    change_state(RouteState_Constants::SET);
}


//Export the runnable(Mission_planner) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Mission_planner)


}
}