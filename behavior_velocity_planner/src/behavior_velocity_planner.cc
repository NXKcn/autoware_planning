#include "behavior_velocity_planner.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/utils/Json.h"
#include <iostream>

namespace wch_design
{
namespace planning
{

namespace
{
AC_ROS::autoware_auto_planning_msgs::msg::Path to_path(
  const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & path_with_id)
{
  AC_ROS::autoware_auto_planning_msgs::msg::Path path;
  for (const auto & path_point : path_with_id.points) {
    path.points.push_back(path_point.point);
  }
  return path;
}
}  // namespace

//Initialize the runnable instance when it starts
bool Behavior_velocity_planner::init() noexcept
{
    auto ret = Behavior_velocity_plannerBase::init();
    if (!ret)
    {
        ErrorLog("Behavior_velocity_planner runnable init failure !");
        return false;
    }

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

    // TODO: add other init code here by need
    tf2_listener_ = startModule<tf2_acos::TransformListener>(domain_id);
    if (tf2_listener_ == nullptr)
    {
        ErrorLog("start tf2_listener_ error");
        return false;
    }

    // set velocity smoother param
    onParam();
    // Parameters - 使用CS客户端获取参数
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    forward_path_length_ = paramClient.get({PARAM_SPACE, "forward_path_length"});
    backward_path_length_ = paramClient.get({PARAM_SPACE, "backward_path_length"});
    
    // Parameter not in config, using default value
    // planner_data_.stop_line_extend_length = paramClient.get({PARAM_SPACE, "stop_line_extend_length"});
    planner_data_.stop_line_extend_length = stop_line_extend_length;
    InfoLog("forward_path_length_= %f", forward_path_length_);
    InfoLog("backward_path_length_= %f", backward_path_length_);
    InfoLog("stop_line_extend_length_= %f", planner_data_.stop_line_extend_length);
    
    planner_data_.ego_nearest_dist_threshold = paramClient.get({PARAM_SPACE_COMMON, "ego_nearest_dist_threshold"});
    planner_data_.ego_nearest_yaw_threshold = paramClient.get({PARAM_SPACE_COMMON, "ego_nearest_yaw_threshold"});
    
    InfoLog("ego_nearest_dist_threshold_= %f", planner_data_.ego_nearest_dist_threshold);
    InfoLog("ego_nearest_yaw_threshold_= %f", planner_data_.ego_nearest_yaw_threshold);

    // Initialize PlannerManager - 使用CS客户端获取参数
    launch_crosswalk = paramClient.get({PARAM_SPACE, "launch_crosswalk"});
    if (launch_crosswalk) {
      InfoLog("Start launching crosswalk module!");
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::CrosswalkModuleManager>(*this, domain_id));
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::WalkwayModuleManager>(*this, domain_id));
    }
    
	  launch_traffic_light = paramClient.get({PARAM_SPACE, "launch_traffic_light"});
    if (launch_traffic_light) {
      InfoLog("Start launching traffic_light module!");
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::TrafficLightModuleManager>(*this, domain_id));
    }
    
    launch_intersection = paramClient.get({PARAM_SPACE, "launch_intersection"});
    if (launch_intersection) {
      InfoLog("Start launching intersection module!");
      // intersection module should be before merge from private to declare intersection parameters
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::IntersectionModuleManager>(*this, domain_id));
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::MergeFromPrivateModuleManager>(*this, domain_id));
    }

    launch_speed_bump = paramClient.get({PARAM_SPACE, "launch_speed_bump"});
    if (launch_speed_bump) {
      InfoLog("Start launching speed_bump module!");
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::SpeedBumpModuleManager>(*this, domain_id));
    }
    
    launch_blind_spot = paramClient.get({PARAM_SPACE, "launch_blind_spot"});
    if (launch_blind_spot) {
      InfoLog("Start launching blind_spot module!");
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::BlindSpotModuleManager>(*this, domain_id));
    }
    
    launch_detection_area = paramClient.get({PARAM_SPACE, "launch_detection_area"});
    if (launch_detection_area) {
      InfoLog("Start launching detection_area module!");
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::DetectionAreaModuleManager>(*this, domain_id));
    }
    
    launch_virtual_traffic_light = paramClient.get({PARAM_SPACE, "launch_virtual_traffic_light"});
    if (launch_virtual_traffic_light) {
      InfoLog("Start launching virtual_traffic_light module!");
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::VirtualTrafficLightModuleManager>(*this, domain_id));
    }

    // this module requires all the stop line.Therefore this modules should be placed at the bottom.
    launch_no_stopping_area = paramClient.get({PARAM_SPACE, "launch_no_stopping_area"});
    if (launch_no_stopping_area) {
      InfoLog("Start launching no_stopping_area module!");
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::NoStoppingAreaModuleManager>(*this, domain_id));
    }

    // permanent stop line module should be after no stopping area
    launch_stop_line = paramClient.get({PARAM_SPACE, "launch_stop_line"}); 
    if (launch_stop_line) {
      InfoLog("Start launching stop_line module!");
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::StopLineModuleManager>(*this, domain_id));
    }

    // to calculate ttc it's better to be after stop line
    launch_occlusion_spot = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "launch_occlusion_spot"});
    if (launch_occlusion_spot) {
      InfoLog("Start launching occlusion_spot module!");
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::OcclusionSpotModuleManager>(*this, domain_id));
    }
    
    launch_run_out = paramClient.get({PARAM_SPACE, "launch_run_out"});
    if (launch_run_out) {
      InfoLog("Start launching run_out module!");
      planner_manager_.launchSceneModule(std::make_shared<behavior_velocity_planner::RunOutModuleManager>(*this, domain_id));
    }

    return true;
}

// NOTE: argument planner_data must not be referenced for multithreading
bool Behavior_velocity_planner::isDataReady(
  const PlannerData planner_data) const
{
  const auto & d = planner_data;

  // from tf
  if (d.current_pose.header.frame_id == "") {
    InfoLogThrottle(3000, "Frame id of current pose is missing");
    return false;
  }

  // from callbacks
  if (!d.current_velocity) {
    InfoLogThrottle(3000, "Waiting for current velocity");
    return false;
  }
  if (!d.current_acceleration) {
    InfoLogThrottle(3000, "Waiting for current acceleration");
    return false;
  }
  if (!d.predicted_objects) {
    InfoLogThrottle(3000, "Waiting for predicted_objects");
    return false;
  }
  // if (!d.no_ground_pointcloud) {
  //   InfoLogThrottle(3000, "Waiting for pointcloud");
  //   return false;
  // }
  if (!d.route_handler_) {
    InfoLogThrottle(3000, "Waiting for the initialization of route_handler");
    return false;
  }
  if (!d.route_handler_->isMapMsgReady()) {
    InfoLogThrottle(3000, "Waiting for the initialization of map");
    return false;
  }
  if (!d.velocity_smoother_) {
    InfoLogThrottle(3000, "Waiting for the initialization of velocity smoother");
    return false;
  }
  if (!d.route_handler_->isHandlerReady()) {
    InfoLogThrottle(3000, "Waiting for the initialization of route !!!! ");
    return false;
  }
  return true;
}

void Behavior_velocity_planner::onParam()
{
  planner_data_.velocity_smoother_ =
    std::make_unique<motion_velocity_smoother::AnalyticalJerkConstrainedSmoother>();
    InfoLog("link motion_velocity_smoother libraries success: %f", planner_data_.velocity_smoother_->getMinJerk());
  return;
}

AC_ROS::autoware_auto_planning_msgs::msg::Path Behavior_velocity_planner::generatePath(
  const std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId> input_path_msg,
  const PlannerData & planner_data)
{
  AC_ROS::autoware_auto_planning_msgs::msg::Path output_path_msg;

  // TODO(someone): support backward path
  const auto is_driving_forward = motion_utils::isDrivingForward(input_path_msg->points);
  is_driving_forward_ = is_driving_forward ? is_driving_forward.get() : is_driving_forward_;
  if (!is_driving_forward_) {
    WarnLogThrottle(3000, "Backward path is NOT supported. just converting path_with_lane_id to path");
    output_path_msg = to_path(*input_path_msg);
    output_path_msg.header.frame_id = "map";
    output_path_msg.header.stamp = migration_utils::getTimeStampNow();
    output_path_msg.drivable_area = input_path_msg->drivable_area;
    return output_path_msg;
  }

  // Plan path velocity
  const auto velocity_planned_path = planner_manager_.planPathVelocity(
    std::make_shared<const PlannerData>(planner_data), *input_path_msg);

  // screening
  const auto filtered_path = behavior_velocity_planner::filterLitterPathPoint(to_path(velocity_planned_path));

  // interpolation
  const auto interpolated_path_msg = behavior_velocity_planner::interpolatePath(filtered_path, forward_path_length_);

  // check stop point
  output_path_msg = behavior_velocity_planner::filterStopPathPoint(interpolated_path_msg);

  output_path_msg.header.frame_id = "map";
  output_path_msg.header.stamp = migration_utils::getTimeStampNow();

  // TODO(someone): This must be updated in each scene module, but copy from input message for now.
  output_path_msg.drivable_area = input_path_msg->drivable_area;

  return output_path_msg;
}

void Behavior_velocity_planner::publishDebugMarker(
  const AC_ROS::autoware_auto_planning_msgs::msg::Path & path)
{
  auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(m_debug_viz_pubProvider.get());
  for (size_t i = 0; i < path.points.size(); ++i) {
    AC_ROS::visualization_msgs::msg::Marker marker;
    marker.header = path.header;
    marker.id = i;
    marker.type = AC_ROS::visualization_msgs::msg::Marker_Constants::ARROW;
    marker.pose = path.points.at(i).pose;
    marker.scale.y = marker.scale.z = 0.05;
    marker.scale.x = 0.25;
    marker.action = AC_ROS::visualization_msgs::msg::Marker_Constants::ADD;
    marker.lifetime = migration_utils::getDurationFromSec(0.5);
    marker.color.a = 0.999;  // Don't forget to set the alpha!
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    event->markers.push_back(marker);
  }
  m_debug_viz_pubProvider->sendEvent(event);
  ACRT::visualization_msgs::msg::MarkerArray::free(event, m_debug_viz_pubProvider.get());
}

//Export the runnable(Behavior_velocity_planner) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Behavior_velocity_planner)


}
}