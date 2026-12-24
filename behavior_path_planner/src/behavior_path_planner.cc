#include "behavior_path_planner.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"

#include "module_utils/scene_interface.h"
#include "module_utils/side_shift.h"
#include "module_utils/pull_over.h"
#include "acfw/rte/exec/ExecConfig.h"
#include "autoware_utils_visualization/marker_helper.h"

#include <filesystem> 

using namespace behavior_path_planner;
using namespace AC_ROS::tier4_planning_msgs::msg;
using namespace AC_ROS::autoware_adapi_v1_msgs::msg;
using namespace AC_ROS::autoware_auto_vehicle_msgs::msg;
using namespace autoware_utils_visualization;

namespace planning
{
namespace behavior_path_planner_
{

using AC_ROS::tier4_planning_msgs::msg::PathChangeModuleId;
using vehicle_info_util::VehicleInfoUtil;
//Initialize the runnable instance when it starts
bool Behavior_path_planner::init() noexcept
{
    auto configModule = getModule<module::ConfigurationModule>();
    auto parameters_ = configModule->parameters();

    std::string err;
    auto res = acfw::rte::utils::Json::parse(parameters_, err);
    if (!err.empty())
    {
        ErrorLog("parameters_: parse error: %s", err.c_str());
        return false;
    }
    auto domain_params = res["domain"];
    int domain_id = 0;
    if (domain_params.isNull()) {
      ErrorLog("parameters_: domain is null. Using domain_id 0");
    }
    else
    {
      domain_id = static_cast<int>(domain_params.numberValue());
      InfoLog("Using domain_id: %ld", domain_id);
    }
    
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");
    
    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("Behavior_path_planner constructor, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("Behavior_path_planner constructor, cs is already");
    }
    else
    {
        WarnLog("Behavior_path_planner constructor, cs init fail : %d", (int)result);
    }
    
    auto ret = Behavior_path_plannerBase::init();
    if (!ret)
    {
        ErrorLog("Behavior_path_planner runnable init failure !");
        return false;
    }

    std::cout << " Behavior_path_planner::init() !!!" << std::endl;
    
    // data_manager
    {
      planner_data_ = std::make_shared<PlannerData>();
      planner_data_->parameters = getCommonParam();
      planner_data_->self_pose = new PoseStamped();
      planner_data_->self_odometry = new Odometry();
      planner_data_->self_acceleration = new AccelWithCovarianceStamped();
      planner_data_->dynamic_object = new PredictedObjects();
      planner_data_->occupancy_grid = new OccupancyGrid();
      current_scenario_ = new Scenario();
    }
    // get Parameters
    {
    avoidance_param_ptr = std::make_shared<AvoidanceParameters>(getAvoidanceParam());
    lane_change_param_ptr = std::make_shared<LaneChangeParameters>(getLaneChangeParam());
    }
    // behavior tree manager
    {
      mutex_bt_.lock();

      bt_manager_ = std::make_shared<BehaviorTreeManager>(getBehaviorTreeManagerParam());

      auto side_shift_module =
        std::make_shared<SideShiftModule>(*this, "SideShift", getSideShiftParam(), domain_id);
      bt_manager_->registerSceneModule(side_shift_module);

      auto avoidance_module =
      std::make_shared<AvoidanceModule>(*this, "Avoidance", avoidance_param_ptr, domain_id);
      bt_manager_->registerSceneModule(avoidance_module);

      auto lane_following_module =
        std::make_shared<LaneFollowingModule>(*this, "LaneFollowing", getLaneFollowingParam(), domain_id);
      bt_manager_->registerSceneModule(lane_following_module);

      auto lane_change_module =
      std::make_shared<LaneChangeModule>(*this, "LaneChange", lane_change_param_ptr, domain_id);
      bt_manager_->registerSceneModule(lane_change_module);

      auto pull_over_module =
        std::make_shared<PullOverModule>(*this, "PullOver", getPullOverParam(), domain_id);
      bt_manager_->registerSceneModule(pull_over_module);

      auto pull_out_module =
        std::make_shared<PullOutModule>(*this, "PullOut", getPullOutParam(), domain_id);
      bt_manager_->registerSceneModule(pull_out_module);

      auto deviation_recovery_module =
        std::make_shared<DeviationRecoveryModule>(*this, "DeviationRecovery", getDeviationRecoveryParam(), domain_id);
      bt_manager_->registerSceneModule(deviation_recovery_module);

      bt_manager_->createBehaviorTree();

      mutex_bt_.unlock();
    }  

    // turn signal decider
    {
      const double turn_signal_intersection_search_distance =
        planner_data_->parameters.turn_signal_intersection_search_distance;
      const double turn_signal_intersection_angle_threshold_deg =
        planner_data_->parameters.turn_signal_intersection_angle_threshold_deg;
      const double turn_signal_search_time = planner_data_->parameters.turn_signal_search_time;
      turn_signal_decider_.setParameters(
        planner_data_->parameters.base_link2front, turn_signal_intersection_search_distance,
        turn_signal_search_time, turn_signal_intersection_angle_threshold_deg);
    }

    steering_factor_interface_ptr_ = startModule<SteeringFactorInterface>("intersection", domain_id);

    pub_drivable_area_marker_ = startModule<SceneInterface_DrivableArea>("DrivableArea", domain_id);
    pub_bound_marker_ = startModule<SceneInterface_Bound>("Bound", domain_id);

    // Start timer
    if (!initTimer(100, 0))
    {
        ErrorLog("failed to init timer");
        return false;
    }

    return true;
}
bool Behavior_path_planner::initTimer(const int &period_ms, const int &delay)
{
    timer_.create(*this,
        std::chrono::milliseconds(period_ms),
        utils::FunctionBuilder(&Behavior_path_planner::run, *this));
    timer_.startAfter(std::chrono::seconds(delay));

    return true;
}

BehaviorPathPlannerParameters Behavior_path_planner::getCommonParam()
{
  BehaviorPathPlannerParameters p{};

  // vehicle info
  const auto vehicle_info = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();
  p.vehicle_info = vehicle_info;
  p.vehicle_width = vehicle_info.vehicle_width_m;
  p.vehicle_length = vehicle_info.vehicle_length_m;
  p.wheel_tread = vehicle_info.wheel_tread_m;
  p.wheel_base = vehicle_info.wheel_base_m;
  p.front_overhang = vehicle_info.front_overhang_m;
  p.rear_overhang = vehicle_info.rear_overhang_m;
  p.left_over_hang = vehicle_info.left_overhang_m;
  p.right_over_hang = vehicle_info.right_overhang_m;
  p.base_link2front = vehicle_info.max_longitudinal_offset_m;
  p.base_link2rear = p.rear_overhang;

  // NOTE: backward_path_length is used not only calculating path length but also calculating the
  // size of a drivable area.
  //       The drivable area has to cover not the base link but the vehicle itself. Therefore
  //       rear_overhang must be added to backward_path_length. In addition, because of the
  //       area has to be a little longer than the backward_path_length parameter by adding
  //       min_backward_offset.
  constexpr double min_backward_offset = 1.0;
  const double backward_offset = p.rear_overhang + min_backward_offset;

  // ROS parameters
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM, "backward_path_length"});
  double backward_path_length   = csValue;
  p.backward_path_length        = backward_path_length + backward_offset;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "forward_path_length"});
  p.forward_path_length = csValue;  
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "backward_length_buffer_for_end_of_lane"});            
  p.backward_length_buffer_for_end_of_lane = csValue;       
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "backward_length_buffer_for_end_of_pull_over"});            
  p.backward_length_buffer_for_end_of_pull_over = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "backward_length_buffer_for_end_of_pull_out"});            
  p.backward_length_buffer_for_end_of_pull_out = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "minimum_lane_change_length"});      
  p.minimum_lane_change_length = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "minimum_pull_over_length"});            
  p.minimum_pull_over_length = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "drivable_area_resolution"});
  p.drivable_area_resolution = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "drivable_lane_forward_length"});
  p.drivable_lane_forward_length = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "drivable_lane_backward_length"});
  p.drivable_lane_backward_length = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "drivable_lane_margin"});
  p.drivable_lane_margin = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "drivable_area_margin"});
  p.drivable_area_margin = csValue;   

  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "refine_goal_search_radius_range"});
  p.refine_goal_search_radius_range = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "turn_signal_intersection_search_distance"});
  p.turn_signal_intersection_search_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "turn_signal_intersection_angle_threshold_deg"});
  p.turn_signal_intersection_angle_threshold_deg = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "turn_signal_minimum_search_distance"});
  p.turn_signal_minimum_search_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "turn_signal_search_time"});
  p.turn_signal_search_time = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "turn_signal_shift_length_threshold"});
  p.turn_signal_shift_length_threshold = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "path_interval"});
  p.path_interval = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "visualize_drivable_area_for_shared_linestrings_lanelet"});  
  p.visualize_drivable_area_for_shared_linestrings_lanelet = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "ego_nearest_dist_threshold"});
  p.ego_nearest_dist_threshold = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "ego_nearest_yaw_threshold"});  // 45deg
  p.ego_nearest_yaw_threshold = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lateral_distance_max_threshold"});
  p.lateral_distance_max_threshold = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "longitudinal_distance_min_threshold"});
  p.longitudinal_distance_min_threshold = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "expected_front_deceleration"});
  p.expected_front_deceleration = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "expected_rear_deceleration"});
  p.expected_rear_deceleration = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "expected_front_deceleration_for_abort"});
  p.expected_front_deceleration_for_abort = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "expected_rear_deceleration_for_abort"});
  p.expected_rear_deceleration_for_abort = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "rear_vehicle_reaction_time"});
  p.rear_vehicle_reaction_time = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "rear_vehicle_safety_time_margin"});
  p.rear_vehicle_safety_time_margin = csValue;

  return p;
}

SideShiftParameters Behavior_path_planner::getSideShiftParam()
{
  SideShiftParameters p{};

  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM, "side_shift_min_distance_to_start_shifting"});
  p.min_distance_to_start_shifting = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "side_shift_time_to_start_shifting"});
  p.time_to_start_shifting = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "side_shift_shifting_lateral_jerk"});
  p.shifting_lateral_jerk = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "side_shift_min_shifting_distance"});
  p.min_shifting_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "side_shift_min_shifting_speed"});
  p.min_shifting_speed = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "side_shift_shift_request_time_limit"});    
  p.shift_request_time_limit = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "side_shift_drivable_area_right_bound_offset"});
  p.drivable_area_right_bound_offset = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "side_shift_drivable_area_left_bound_offset"});
  p.drivable_area_left_bound_offset = csValue;

  return p;
}

AvoidanceParameters Behavior_path_planner::getAvoidanceParam()
{
  AvoidanceParameters p{};

  // basic parameters
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_resample_interval_for_planning"});
  p.resample_interval_for_planning = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_resample_interval_for_output"});
  p.resample_interval_for_output = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_detection_area_right_expand_dist"});
  p.detection_area_right_expand_dist = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_detection_area_left_expand_dist"});
  p.detection_area_left_expand_dist = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_enable_avoidance_over_same_direction"});
  p.enable_avoidance_over_same_direction = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_enable_avoidance_over_opposite_direction"});
  p.enable_avoidance_over_opposite_direction = csValue;

  // object detection parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_threshold_distance_object_is_on_center"});
  p.threshold_distance_object_is_on_center = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_threshold_speed_object_is_stopped"});
  p.threshold_speed_object_is_stopped = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_threshold_time_object_is_moving"});
  p.threshold_time_object_is_moving = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_object_check_forward_distance"});
  p.object_check_forward_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_object_check_backward_distance"});
  p.object_check_backward_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_object_envelope_buffer"});
  p.object_envelope_buffer = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_lateral_collision_margin"});
  p.lateral_collision_margin = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_lateral_collision_safety_buffer"});
  p.lateral_collision_safety_buffer = csValue;

  // avoidance parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_prepare_time"});
  p.prepare_time = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_min_prepare_distance"});
  p.min_prepare_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_min_avoidance_distance"});
  p.min_avoidance_distance = csValue;  

  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_min_nominal_avoidance_speed"});
  p.min_nominal_avoidance_speed = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_min_sharp_avoidance_speed"});
  p.min_sharp_avoidance_speed = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_road_shoulder_safety_margin"}); 
  p.road_shoulder_safety_margin = csValue;

  // motion parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_max_right_shift_length"});
  p.max_right_shift_length = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_max_left_shift_length"});
  p.max_left_shift_length = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_nominal_lateral_jerk"});
  p.nominal_lateral_jerk = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_max_lateral_jerk"});
  p.max_lateral_jerk = csValue;

  // collision detection parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_longitudinal_collision_margin_min_distance"});
  p.longitudinal_collision_margin_min_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_longitudinal_collision_margin_time"});
  p.longitudinal_collision_margin_time = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_object_last_seen_threshold"});
  p.object_last_seen_threshold = csValue;

  // acceleration parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_min_avoidance_speed_for_acc_prevention"});
  p.min_avoidance_speed_for_acc_prevention = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_max_avoidance_acceleration"});
  p.max_avoidance_acceleration = csValue;

  // debug parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_publish_debug_marker"});
  p.publish_debug_marker = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_print_debug_info"});
  p.print_debug_info = csValue;

  // target object parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_target_object_car"});
  p.avoid_car = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_target_object_truck"});
  p.avoid_truck = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_target_object_bus"});
  p.avoid_bus = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_target_object_trailer"});
  p.avoid_trailer = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_target_object_unknown"});
  p.avoid_unknown = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_target_object_bicycle"});
  p.avoid_bicycle = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_target_object_motorcycle"});
  p.avoid_motorcycle = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_target_object_pedestrian"});
  p.avoid_pedestrian = csValue;

  // drivable area parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_drivable_area_right_bound_offset"});
  p.drivable_area_right_bound_offset = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_drivable_area_left_bound_offset"});
  p.drivable_area_left_bound_offset = csValue;

  // execution parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_avoidance_execution_lateral_threshold"});
  p.avoidance_execution_lateral_threshold = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_turn_signal_on_swerving"});
  p.turn_signal_on_swerving = csValue;

  return p;
}

LaneFollowingParameters Behavior_path_planner::getLaneFollowingParam()
{
  LaneFollowingParameters p{};

  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_following_drivable_area_right_bound_offset"});
  p.drivable_area_right_bound_offset = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_following_drivable_area_left_bound_offset"});
  p.drivable_area_left_bound_offset = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_following_lane_change_prepare_duration"});
  p.lane_change_prepare_duration = csValue;

  return p;
}

LaneChangeParameters Behavior_path_planner::getLaneChangeParam()
{
  LaneChangeParameters p{};

  // basic parameters
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_lane_change_prepare_duration"});
  p.lane_change_prepare_duration = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_lane_changing_duration"});
  p.lane_changing_duration = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_minimum_lane_change_prepare_distance"});
  p.minimum_lane_change_prepare_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_lane_change_finish_judge_buffer"});
  p.lane_change_finish_judge_buffer = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_minimum_lane_change_velocity"});
  p.minimum_lane_change_velocity = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_prediction_time_resolution"});
  p.prediction_time_resolution = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_maximum_deceleration"});
  p.maximum_deceleration = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_lane_change_sampling_num"});
  p.lane_change_sampling_num = csValue;

  // abort parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_abort_lane_change_velocity_thresh"});
  p.abort_lane_change_velocity_thresh = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_abort_lane_change_angle_thresh"});
  p.abort_lane_change_angle_thresh = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_abort_lane_change_distance_thresh"});
  p.abort_lane_change_distance_thresh = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_prepare_phase_ignore_target_speed_thresh"});
  p.prepare_phase_ignore_target_speed_thresh = csValue;

  // enable parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_enable_abort_lane_change"});
  p.enable_abort_lane_change = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_enable_collision_check_at_prepare_phase"});
  p.enable_collision_check_at_prepare_phase = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_use_predicted_path_outside_lanelet"});
  p.use_predicted_path_outside_lanelet = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_use_all_predicted_path"});
  p.use_all_predicted_path = csValue;

  // debug parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_publish_debug_marker"});
  p.publish_debug_marker = csValue;

  // drivable area parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_drivable_area_right_bound_offset"});
  p.drivable_area_right_bound_offset = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_drivable_area_left_bound_offset"});
  p.drivable_area_left_bound_offset = csValue;

  return p;
}

PullOverParameters Behavior_path_planner::getPullOverParam()
{
  PullOverParameters p;

  // basic parameters
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_request_length"});
  p.request_length = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_th_stopped_velocity"});
  p.th_stopped_velocity = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_th_arrived_distance"});
  p.th_arrived_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_th_stopped_time"});
  p.th_stopped_time = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_margin_from_boundary"});
  p.margin_from_boundary = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_decide_path_distance"});
  p.decide_path_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_dmaximum_deceleration"});
  p.maximum_deceleration = csValue;

  // goal search parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_enable_goal_research"});
  p.enable_goal_research = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_search_priority"});
  p.search_priority = static_cast<acfw::cs::client::String>(csValue);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_forward_goal_search_length"});
  p.forward_goal_search_length = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_backward_goal_search_length"});
  p.backward_goal_search_length = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_goal_search_interval"});
  p.goal_search_interval = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_max_lateral_offset"});
  p.max_lateral_offset = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_lateral_offset_interval"});
  p.lateral_offset_interval = csValue;

  // occupancy grid parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_use_occupancy_grid"});
  p.use_occupancy_grid = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_use_occupancy_grid_for_longitudinal_margin"});
  p.use_occupancy_grid_for_longitudinal_margin = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_occupancy_grid_collision_check_margin"});
  p.occupancy_grid_collision_check_margin = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_theta_size"});
  p.theta_size = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_obstacle_threshold"});
  p.obstacle_threshold = csValue;

  // object recognition parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_use_object_recognition"});
  p.use_object_recognition = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_object_recognition_collision_check_margin"});
  p.object_recognition_collision_check_margin = csValue;

  // shift path parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_enable_shift_parking"});
  p.enable_shift_parking = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_pull_over_sampling_num"});
  p.pull_over_sampling_num = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_maximum_lateral_jerk"});
  p.maximum_lateral_jerk = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_minimum_lateral_jerk"});
  p.minimum_lateral_jerk = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_deceleration_interval"});
  p.deceleration_interval = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_pull_over_velocity"});
  p.pull_over_velocity = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_pull_over_minimum_velocity"});
  p.pull_over_minimum_velocity = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_after_pull_over_straight_distance"});
  p.after_pull_over_straight_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_before_pull_over_straight_distance"});
  p.before_pull_over_straight_distance = csValue;

  // parallel parking parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_enable_arc_forward_parking"});
  p.enable_arc_forward_parking = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_enable_arc_backward_parking"});
  p.enable_arc_backward_parking = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_after_forward_parking_straight_distance"});
  p.after_forward_parking_straight_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_after_backward_parking_straight_distance"});
  p.after_backward_parking_straight_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_forward_parking_velocity"});
  p.forward_parking_velocity = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_backward_parking_velocity"});
  p.backward_parking_velocity = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_forward_parking_lane_departure_margin"});
  p.forward_parking_lane_departure_margin = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_backward_parking_lane_departure_margin"});
  p.backward_parking_lane_departure_margin = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_arc_path_interval"});
  p.arc_path_interval = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_pull_over_max_steer_angle"});
  p.pull_over_max_steer_angle = csValue;

  // hazard parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_hazard_on_threshold_distance"});
  p.hazard_on_threshold_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_hazard_on_threshold_velocity"});
  p.hazard_on_threshold_velocity = csValue;

  // dynamic object safety parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_pull_over_duration"});
  p.pull_over_duration = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_pull_over_prepare_duration"});
  p.pull_over_prepare_duration = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_min_stop_distance"});
  p.min_stop_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_stop_time"});
  p.stop_time = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_hysteresis_buffer_distance"});
  p.hysteresis_buffer_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_prediction_time_resolution"});
  p.prediction_time_resolution = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_enable_collision_check_at_prepare_phase"});
  p.enable_collision_check_at_prepare_phase = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_use_predicted_path_outside_lanelet"});
  p.use_predicted_path_outside_lanelet = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_use_all_predicted_path"});
  p.use_all_predicted_path = csValue;

  // drivable area parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_drivable_area_right_bound_offset"});
  p.drivable_area_right_bound_offset = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_over_drivable_area_left_bound_offset"});
  p.drivable_area_left_bound_offset = csValue;

  // validation of parameters
  if (p.pull_over_sampling_num < 1) {
    Fatal("pull_over_sampling_num must be positive integer. Given parameter: %d \r\n Terminating the program...\r\n",
                        p.pull_over_sampling_num);
    exit(EXIT_FAILURE);
  }
  if (p.maximum_deceleration < 0.0) {
    Fatal("maximum_deceleration cannot be negative value. Given parameter: %f \r\n Terminating the program...\r\n",
                        p.maximum_deceleration);
    exit(EXIT_FAILURE);
  }

  return p;
}

DeviationRecoveryParameters Behavior_path_planner::getDeviationRecoveryParam() {

  DeviationRecoveryParameters p;

  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM, "deviation_recovery_finish_judge_buffer"});
  p.finish_judge_buffer = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "deviation_recovery_deviation_threshold"});
  p.deviation_threshold = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "deviation_recovery_drivable_area_left_bound_offset"});
  p.drivable_area_left_bound_offset = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "deviation_recovery_drivable_area_right_bound_offset"});
  p.drivable_area_right_bound_offset = csValue;

  return p;
}

PullOutParameters Behavior_path_planner::getPullOutParam()
{
  PullOutParameters p;

  // basic parameters
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_th_arrived_distance"});
  p.th_arrived_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_th_stopped_velocity"});
  p.th_stopped_velocity = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_th_stopped_time"});
  p.th_stopped_time = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_collision_check_margin"});
  p.collision_check_margin = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_pull_out_finish_judge_buffer"});
  p.pull_out_finish_judge_buffer = csValue;

  // shift pull out parameters
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_enable_shift_pull_out"});
  p.enable_shift_pull_out = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_shift_pull_out_velocity"});
  p.shift_pull_out_velocity = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_pull_out_sampling_num"});
  p.pull_out_sampling_num = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_before_pull_out_straight_distance"});
  p.before_pull_out_straight_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_minimum_shift_pull_out_distance"});
  p.minimum_shift_pull_out_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_maximum_lateral_jerk"});
  p.maximum_lateral_jerk = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_minimum_lateral_jerk"});
  p.minimum_lateral_jerk = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_deceleration_interval"});
  p.deceleration_interval = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_enable_geometric_pull_out"});
  p.enable_geometric_pull_out = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_enable_geometric_pull_out"});
  p.geometric_pull_out_velocity = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_arc_path_interval"});
  p.arc_path_interval = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_lane_departure_margin"});
  p.lane_departure_margin = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_backward_velocity"});
  p.backward_velocity = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_pull_out_max_steer_angle"});
  p.pull_out_max_steer_angle = csValue;

  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_enable_back"});
  p.enable_back = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_search_priority"});
  p.search_priority = static_cast<acfw::cs::client::String>(csValue);
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_max_back_distance"});
  p.max_back_distance = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_backward_search_resolution"});
  p.backward_search_resolution = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "pull_out_backward_path_update_duration"});
  p.backward_path_update_duration = csValue;

  if (p.pull_out_sampling_num < 1) {
    Fatal("pull_out_sampling_num must be positive integer. Given parameter: %d \r\n Terminating the program...\r\n",
                      p.pull_out_sampling_num);
    exit(EXIT_FAILURE);
  }

  return p;
}

BehaviorTreeManagerParam Behavior_path_planner::getBehaviorTreeManagerParam()
{
  auto configModule = getModule<module::ConfigurationModule>();
  auto parameters_ = configModule->parameters();
 
  std::string err;
  auto res = utils::Json::parse(parameters_, err);
  if (!err.empty()) {
    DebugLog("parameters_: parse error: %s", err.c_str());
    exit(-1);
  }

  auto bt_tree_xml_path = res["bt_tree_xml_path"];
  if (bt_tree_xml_path.isNull()) {
    DebugLog("parameters_: xml_path is null");
    exit(-1);
  }
  std::string execRootPath = acfw::rte::exec::GetAppPath();

  std::string bt_tree_config_path = execRootPath + bt_tree_xml_path.stringValue();
  
  // std::cout << "Current working directory: " << std::filesystem::current_path() << std::endl;
  // std::cout << " bt_tree_config_path " << bt_tree_config_path << std::endl;
  BehaviorTreeManagerParam p{};

  p.bt_tree_config_path = bt_tree_config_path;
  p.groot_zmq_publisher_port = 1666;
  p.groot_zmq_server_port = 1667;

  return p;
}

LinearRing2d create_vehicle_footprint(
  const AC_ROS::geometry_msgs::msg::Pose & pose, const vehicle_info_util::VehicleInfo & vehicle_info,
  const double margin = 0.0)
{
  const auto & i = vehicle_info;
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
  for (const auto & geom_point : geom_points) {
      footprint.push_back(Point2d(geom_point.x, geom_point.y));
  }
  footprint.push_back(footprint.back());
  boost::geometry::correct(footprint);
  return footprint;
}


// wait until mandatory data is ready
bool Behavior_path_planner::isDataReady()
{
  const auto missing = [this](const auto & name) {
    InfoLogThrottle(5000, "waiting for %s", name);
    mutex_pd_.unlock();
    return false;
  };

  mutex_pd_.lock();  // for planner_data_
  if (!current_scenario_) {
    // std::cout << " waiting for scenario_topic " << std::endl;
    return missing("scenario_topic");
  }

  if (!planner_data_->route_handler->isHandlerReady()) {
    // std::cout << " waiting for route " << std::endl;
    return missing("route");
  }

  if (!planner_data_->dynamic_object) {
    // std::cout << " waiting for dynamic_object " << std::endl;
    return missing("dynamic_object");
  }

  if (!planner_data_->self_odometry) {
    // std::cout << " waiting for self_odometry " << std::endl;
    return missing("self_odometry");
  }

  if (!planner_data_->self_acceleration) {
    // std::cout << " waiting for self_acceleration " << std::endl;
    return missing("self_acceleration");
  }

  // planner_data_->self_pose = self_pose_listener_;
  if (!planner_data_->self_pose) {
    // std::cout << " waiting for self_pose " << std::endl;
    return missing("self_pose");
  }

  mutex_pd_.unlock();
  return true;
}

std::vector<AC_ROS::geometry_msgs::msg::Point> get_path_bound(
    const lanelet::CompoundLineString3d &lanelet_bound,
    const lanelet::CompoundLineString2d &lanelet_centerline,const double s_start,
    const double s_end)
{
    const auto lanelet_bound_2d = lanelet::utils::to2D(lanelet_bound);
    const auto s_bound_start =
        lanelet::geometry::toArcCoordinates(
            lanelet_bound_2d,
            lanelet::geometry::interpolatedPointAtDistance(lanelet_centerline, s_start)
        ).length;

    const auto s_bound_end =
        lanelet::geometry::toArcCoordinates(
            lanelet_bound_2d,
            lanelet::geometry::interpolatedPointAtDistance(lanelet_centerline, s_end)
        ).length;

    std::vector<AC_ROS::geometry_msgs::msg::Point> path_bound{};
    auto s = 0.;

    for (auto it = lanelet_bound.begin(); it != std::prev(lanelet_bound.end()); ++it) {
        s += lanelet::geometry::distance2d(*it, *std::next(it));
        if (s < s_bound_start) {
            continue;
        }
        if (path_bound.empty()) {
          const auto interpolated_point = 
             lanelet::geometry::interpolatedPointAtDistance(lanelet_bound, s_bound_start);
          path_bound.push_back(lanelet::utils::conversion::toGeomMsgPt(interpolated_point));
        }
        else{
          path_bound.push_back(lanelet::utils::conversion::toGeomMsgPt(*it));
        }

        if (s >= s_bound_end) {
            const auto interpolated_point = 
              lanelet::geometry::interpolatedPointAtDistance(lanelet_bound, s_bound_end);
            path_bound.push_back(lanelet::utils::conversion::toGeomMsgPt(interpolated_point));
            break;
        }
    }
    return path_bound;
}

void Behavior_path_planner::run(const core::ContextInfo& context, services::Timer::CycleId cycle)
{
  if (!onSetParam()){
    return;
  }
  if (!isDataReady()) {
    return;
  }
  InfoLog("----- Behavior_path_planner start -----");
  mutex_bt_.lock();  // for bt_manager_
  mutex_pd_.lock();  // for planner_data_

  // behavior_path_planner runs only in LANE DRIVING scenario.
  if (current_scenario_->current_scenario != Scenario_Constants::LANEDRIVING) {
    mutex_bt_.unlock();  // for bt_manager_
    mutex_pd_.unlock();  // for planner_data_
    return;
  }
  // update planner data
  // planner_data_->self_pose = self_pose_listener_.getCurrentPose();// 从sub端直接获取

  lanelet::ConstLanelet current_lane;
  if (!planner_data_->route_handler->getClosestLaneletWithinRoute(planner_data_->self_pose->pose, &current_lane)) {
      // std::cout << "failed to find closest lanelet within route!!!" << std::endl;
      return;
  }
  const auto current_lanes = planner_data_->route_handler->getLaneletSequence(
      current_lane, planner_data_->self_pose->pose, planner_data_->parameters.backward_path_length,
      planner_data_->parameters.forward_path_length);
  auto reference_path = util::getCenterLinePath(
      *planner_data_->route_handler, current_lanes, planner_data_->self_pose->pose,
      planner_data_->parameters.backward_path_length, planner_data_->parameters.forward_path_length,
      planner_data_->parameters, 0.0, false);

  tier4_autoware_utils::LineString2d right_bound;
  tier4_autoware_utils::LineString2d left_bound;
  for(const auto & lanelet : current_lanes){
    for (const auto & point : lanelet.rightBound()) {
        boost::geometry::append(right_bound, Point2d(point.x(), point.y()));
    }
    for (const auto & point : lanelet.leftBound()) {
        boost::geometry::append(left_bound, Point2d(point.x(), point.y()));
    }
  }

  // calculate the distance between footprint and right/left bounds
  double min_dist_to_left = std::numeric_limits<double>::max();
  double min_dist_to_right = std::numeric_limits<double>::max();
  // todo 在这里增加延迟判断，经过一半之后再进行更新，并且当路径中包含route中的goal1,goal2时，不进行偏移
  // todo @why 在mission中增加单词人物的左右最大值，并更新；
  for (size_t i = 0; i < reference_path.points.size(); ++i) {
      const auto & traj_point = reference_path.points.at(i);
      const auto footprint_poly = create_vehicle_footprint(traj_point.point.pose, planner_data_->parameters.vehicle_info);
      const double dist_to_right = boost::geometry::distance(footprint_poly, right_bound);
      const double dist_to_left = boost::geometry::distance(footprint_poly, left_bound);
      if (dist_to_right < min_dist_to_right) {
          min_dist_to_right = dist_to_right;
      }
      if (dist_to_left < min_dist_to_left) {
          min_dist_to_left = dist_to_left;
      }
  }

  // 设置安全阈值 0.5
  min_dist_to_left = std::max(min_dist_to_left - 0.5, 0.0);
  min_dist_to_right = std::max(min_dist_to_right - 0.5, 0.0);

  if (planner_data_->init_offset < 0.0) {
      if (-min_dist_to_right > planner_data_->init_offset) {
          std::cout << " min_dist_to_right " << min_dist_to_right << " min_dist_to_left " << min_dist_to_left << std::endl;
          std::cout << " before fix  init_offset ::" << planner_data_->init_offset << std::endl;
          planner_data_->init_offset = std::max(-min_dist_to_right, planner_data_->init_offset);
          std::cout << " fix  init_offset  change right ::" << planner_data_->init_offset << std::endl;

          planner_data_->right_max_width = std::min(planner_data_->right_max_width, min_dist_to_right);
      }
  }
  if (planner_data_->init_offset > 0.0) {
      if (min_dist_to_left < planner_data_->init_offset) {
          std::cout << " min_dist_to_right " << min_dist_to_right << " min_dist_to_left " << min_dist_to_left << std::endl;
          std::cout << " before fix  init_offset ::" << planner_data_->init_offset << std::endl;
          planner_data_->init_offset = std::min(min_dist_to_left, planner_data_->init_offset);
          std::cout << " fix  init_offset  change left ::" << planner_data_->init_offset << std::endl;

          planner_data_->left_max_width = std::min(planner_data_->left_max_width, min_dist_to_left);
      }
  }

  // 单次任务最终输出
  bool cheack_bounds = false;
  if(cheack_bounds){
      std::cout<<" planner_data_->init_offset "<<planner_data_->init_offset<<std::endl;
      if(planner_data_->init_offset < 0.0){
          std::cout<<" planner_data_->right_max_width "<<planner_data_->right_max_width<<std::endl;
      }
      if (planner_data_->init_offset > 0.0){
          std::cout<<" planner_data_->left_max_width "<<planner_data_->left_max_width<<std::endl;
      }
      if (planner_data_->init_offset == 0.0){
          std::cout<<" planner_data_->left_max_width "<<planner_data_->left_max_width<<std::endl;
          std::cout<<" planner_data_->right_max_width "<<planner_data_->right_max_width<<std::endl;
      }
  }

  const auto planner_data = planner_data_;
  // run behavior planner
  const auto output = bt_manager_->run(planner_data);
  // std::cout << " output::path->points.size() = " << (int)output.path_candidate->points.size() << std::endl;
  // path handling
  auto path = getPath(output, planner_data);

  // update planner data
  planner_data_->prev_output_path = path;
  mutex_pd_.unlock();

  // PathWithLaneId clipped_path;
  // const auto module_status_ptr_vec = bt_manager_->getModulesStatus();
  // if (skipSmoothGoalConnection(module_status_ptr_vec)) {
  //   clipped_path = *path;
  // } else {
  //   clipped_path = modifyPathForSmoothGoalConnection(*path);
  // }
 
  const size_t target_idx = findEgoIndex(path->points);
  util::clipPathLength(*path, target_idx, planner_data_->parameters);

  if (!path->points.empty()) {
    for(auto ptr = path->drivable_area.data.begin();ptr < path->drivable_area.data.end();ptr++){
      if(*ptr == 100){*ptr = 0;}
    }
    publishPathwithlaneid(path);
    // std::cout << " start Behavior_path_planner !!! "<< std::endl;
    // std::cout << " self_pose::x: " << planner_data_->self_pose->pose.position.x
    //           << " y: " << planner_data_->self_pose->pose.position.y
    //           << std::endl;

    // std::cout << " drivable_area.info.height: " << path->drivable_area.info.height
    //           << " width: " << path->drivable_area.info.width
    //           << " resolution: " << path->drivable_area.info.resolution
    //           << " origin.x: " << path->drivable_area.info.origin.position.x
    //           << " origin.y: " << path->drivable_area.info.origin.position.y
    //           << std::endl;
    // std::cout << " path->drivable_area.data.size() = " << (int)path->drivable_area.data.size() << std::endl;
    // for(auto ptr = path->drivable_area.data.begin();ptr < path->drivable_area.data.end();ptr++){
    //   std::cout << " data = " << *ptr << std::endl;
    // }
    // @why 0605 在这里增加对于pathwithlaneid的处理， 增加道路左右边界信息，并生成path，
    // 注意:这里需要将当前的autoware_auto_planning_msgs::msg::PathWithLaneId 
    // 转换为autoware_internal_planning_msgs::msg::PathWithLaneId， 再生成autoware_planning_msgs::msg::Path
    // @why 0606 这里的代码需要移植到behavior_velocity_planner DONE :该部分代码已经移植到behavior_velocity_planner中， 
    // 并在behavior_velocity_planner_node.cpp中进行了调用。目前暂时封闭。
    bool get_path_bounds = true; // 这里需要根据实际情况进行修改， 目前默认不进行处理
    if(get_path_bounds){
      AC_ROS::autoware_internal_planning_msgs::msg::PathWithLaneId add_bounds_path_with_lane_id{};

      const auto current_lanes_with_backward_margin =
          util::calcLaneAroundPose(planner_data_->route_handler, 
                            planner_data_->self_pose->pose, 
                            planner_data_->parameters.forward_path_length, 
                            planner_data_->parameters.backward_path_length);

      const lanelet::LaneletSequence extended_lanelet_sequence(current_lanes_with_backward_margin);

      auto s_start = planner_data_->parameters.backward_path_length;
      auto s_end = planner_data_->parameters.forward_path_length;
      const auto s_bound_start = s_start - planner_data_->parameters.vehicle_info.max_longitudinal_offset_m;
      const auto s_bound_end = s_end + planner_data_->parameters.vehicle_info.max_longitudinal_offset_m;
      auto s_offset = 0.0;

      const auto s_bound_start_offset = std::max(0.0, s_offset + s_bound_start);
      const auto s_bound_end_offset = std::max(0.0, s_offset + s_bound_end);
      add_bounds_path_with_lane_id.left_bound = get_path_bound(
          extended_lanelet_sequence.leftBound(), extended_lanelet_sequence.centerline2d(),
          s_bound_start_offset, s_bound_end_offset);
      add_bounds_path_with_lane_id.right_bound = get_path_bound(
          extended_lanelet_sequence.rightBound(), extended_lanelet_sequence.centerline2d(),
          s_bound_start_offset, s_bound_end_offset);

      constexpr double scale_x = 0.2;
      constexpr double scale_y = 0.2;
      constexpr double scale_z = 0.2;
      constexpr double color_r = 0.0 / 256.0;
      constexpr double color_g = 148.0 / 256.0;
      constexpr double color_b = 205.0 / 256.0;
      constexpr double color_a = 0.999;

      const auto current_time = path->header.stamp;
      auto left_marker = autoware_utils_visualization::create_default_marker(
          "map", current_time, "left_bound", 0L, AC_ROS::visualization_msgs::msg::Marker_Constants::LINE_STRIP,
          autoware_utils_visualization::create_marker_scale(scale_x, scale_y, scale_z),
          autoware_utils_visualization::create_marker_color(color_r, color_g, color_b, color_a));
      for (const auto lb : add_bounds_path_with_lane_id.left_bound) {
          left_marker.points.push_back(lb);
      }

      auto right_marker = autoware_utils_visualization::create_default_marker(
          "map", current_time, "right_bound", 0L, AC_ROS::visualization_msgs::msg::Marker_Constants::LINE_STRIP,
          autoware_utils_visualization::create_marker_scale(scale_x, scale_y, scale_z),
          autoware_utils_visualization::create_marker_color(color_r, color_g, color_b, color_a));
      for (const auto rb : add_bounds_path_with_lane_id.right_bound) {
          right_marker.points.push_back(rb);
      }

      AC_ROS::visualization_msgs::msg::MarkerArray msg;
      msg.markers.push_back(left_marker);
      msg.markers.push_back(right_marker);
      pub_bound_marker_->publishMarkerArray(&msg);

      // 转换为path
      ACRT::autoware_planning_msgs::msg::Path output_path_msg{};
      for (const auto &path_point : path->points) {
          // 这里还不能直接转换， 需要一个中间的格式来接 point
          AC_ROS::autoware_planning_msgs::msg::PathPoint point;
          point.pose = path_point.point.pose;
          point.longitudinal_velocity_mps = path_point.point.longitudinal_velocity_mps;
          point.lateral_velocity_mps = path_point.point.lateral_velocity_mps;
          point.heading_rate_rps = path_point.point.heading_rate_rps;
          point.is_final = path_point.point.is_final;

          output_path_msg.points.push_back(point);
      }

      output_path_msg.header.frame_id = "map";
      output_path_msg.header.stamp = path->header.stamp;
      output_path_msg.left_bound = add_bounds_path_with_lane_id.left_bound;
      output_path_msg.right_bound = add_bounds_path_with_lane_id.right_bound;
      bool publish_path_by_behavior_path_planner = false;
      if(publish_path_by_behavior_path_planner){
          m_pathOptimizerPubProvider.sendEvent(&output_path_msg);
      }
      // std::cout<< "@@@@ pub opt path @@@@"<<std::endl;
  }


  } else {
    ErrorLogThrottle(5000, "behavior path output is empty! Stop publish.");
  }

  const auto path_candidate = getPathCandidate(output, planner_data);
  Path path_candidate_pub_ = util::toPath(*path_candidate);
  publishPath(&path_candidate_pub_);

  // for turn signal
  {
    TurnIndicatorsCommand turn_signal;
    HazardLightsCommand hazard_signal;
    if (output.turn_signal_info.hazard_signal.command == HazardLightsCommand_Constants::ENABLE) {
      turn_signal.command = TurnIndicatorsCommand_Constants::DISABLE;
      hazard_signal.command = output.turn_signal_info.hazard_signal.command;
    } else {
      turn_signal =
        turn_signal_decider_.getTurnSignal(planner_data, *path, output.turn_signal_info);
      hazard_signal.command = HazardLightsCommand_Constants::DISABLE;
    }
    turn_signal.stamp = migration_utils::getTimeStampNow();
    hazard_signal.stamp = migration_utils::getTimeStampNow();
    publishTurnindicatorscommand(&turn_signal);
    publishHazardlightscommand(&hazard_signal);

    publish_steering_factor(turn_signal);
  }

  publishSceneModuleDebugMsg();

  if (planner_data->parameters.visualize_drivable_area_for_shared_linestrings_lanelet) {
    auto drivable_area_lines = marker_utils::createFurthestLineStringMarkerArray(
      util::getDrivableAreaForAllSharedLinestringLanelets(planner_data));
    pub_drivable_area_marker_->publishMarkerArray(&drivable_area_lines);
  }

  mutex_bt_.unlock();
    DebugLog("----- behavior path planner end -----\n\n");
}

void Behavior_path_planner::publish_steering_factor(const TurnIndicatorsCommand & turn_signal)
{
  const auto [intersection_flag, approaching_intersection_flag] =
    turn_signal_decider_.getIntersectionTurnSignalFlag();
  if (intersection_flag || approaching_intersection_flag) {
    const uint16_t steering_factor_direction = std::invoke([&turn_signal]() {
      if (turn_signal.command == TurnIndicatorsCommand_Constants::ENABLE_LEFT) {
        return SteeringFactor_Constants::LEFT;
      }
      return SteeringFactor_Constants::RIGHT;
    });

    const auto [intersection_pose, intersection_distance] =
      turn_signal_decider_.getIntersectionPoseAndDistance();
    const uint16_t steering_factor_state = std::invoke([&intersection_flag]() {
      if (intersection_flag) {
        return SteeringFactor_Constants::TURNING;
      }
      return SteeringFactor_Constants::TRYING;
    });

    steering_factor_interface_ptr_->updateSteeringFactor(
      {intersection_pose, intersection_pose}, {intersection_distance, intersection_distance},
      SteeringFactor_Constants::INTERSECTION, steering_factor_direction, steering_factor_state, "");
  } else {
    steering_factor_interface_ptr_->clearSteeringFactors();
  }
  steering_factor_interface_ptr_->publishSteeringFactor(migration_utils::getTimeStampNow());
}

void Behavior_path_planner::publishSceneModuleDebugMsg()
{
  {
    const auto debug_messages_data_ptr = bt_manager_->getAllSceneModuleDebugMsgData();
    const auto avoidance_debug_message = debug_messages_data_ptr->getAvoidanceModuleDebugMsg();
    if (avoidance_debug_message) {
      publishAvoidancedebugmsgarray(avoidance_debug_message);
    }

    const auto lane_change_debug_message = debug_messages_data_ptr->getLaneChangeModuleDebugMsg();
    if (lane_change_debug_message) {
      publishLanechangedebugmsgarray(lane_change_debug_message);
    }
  }
}

std::shared_ptr<PathWithLaneId> Behavior_path_planner::getPath(
  const BehaviorModuleOutput & bt_output, const std::shared_ptr<PlannerData> planner_data)
{
  // TODO(Horibe) do some error handling when path is not available.

  auto path = bt_output.path ? bt_output.path : planner_data->prev_output_path;
  path->header = planner_data->route_handler->getRouteHeader();
  path->header.stamp = migration_utils::getTimeStampNow();
  DebugLog("BehaviorTreeManager: output is %s.", bt_output.path ? "FOUND" : "NOT FOUND");
  
  PathWithLaneId connected_path;
  const auto module_status_ptr_vec = bt_manager_->getModulesStatus();
  if (skipSmoothGoalConnection(module_status_ptr_vec)) {
    connected_path = *path;
  } else {
    connected_path = *path;
    // connected_path = modifyPathForSmoothGoalConnection(*path);
  }

  const auto resampled_path =
    util::resamplePathWithSpline(connected_path, planner_data_->parameters.path_interval);
  return std::make_shared<PathWithLaneId>(resampled_path);
}

std::shared_ptr<PathWithLaneId> Behavior_path_planner::getPathCandidate(
  const BehaviorModuleOutput & bt_output, const std::shared_ptr<PlannerData> planner_data)
{
  auto path_candidate =
    bt_output.path_candidate ? bt_output.path_candidate : std::make_shared<PathWithLaneId>();

  if (isForcedCandidatePath()) {
    for (auto & path_point : path_candidate->points) {
      path_point.point.longitudinal_velocity_mps = 0.0;
    }
  }

  path_candidate->header = planner_data->route_handler->getRouteHeader();
  path_candidate->header.stamp = migration_utils::getTimeStampNow();
  DebugLog("BehaviorTreeManager: path candidate is %s.",
    bt_output.path_candidate ? "FOUND" : "NOT FOUND");
  return path_candidate;
}

bool Behavior_path_planner::isForcedCandidatePath() const
{
  const auto & module_status_ptr_vec = bt_manager_->getModulesStatus();
  for (const auto & module_status_ptr : module_status_ptr_vec) {
    if (!module_status_ptr) {
      continue;
    }
    if (module_status_ptr->module_name != "LaneChange") {
      continue;
    }
    const auto & is_waiting_approval = module_status_ptr->is_waiting_approval;
    const auto & is_execution_ready = module_status_ptr->is_execution_ready;
    if (is_waiting_approval && !is_execution_ready) {
      return true;
    }
    break;
  }
  return false;
}

bool Behavior_path_planner::skipSmoothGoalConnection(
  const std::vector<std::shared_ptr<SceneModuleStatus>> & statuses) const
{
  const auto target_module = "PullOver";

  for (auto & status : statuses) {
    if (status->is_waiting_approval || status->status == BT::NodeStatus::RUNNING) {
      if (target_module == status->module_name) {
        return true;
      }
    }
  }
  return false;
}

void Behavior_path_planner::onUniformCompaction(const AC_ROS::std_msgs::msg::Float64* msg)
{
    std::lock_guard<std::mutex> lock(mutex_pd_);
    planner_data_->init_offset = msg->data;
}

void Behavior_path_planner::onVelocity(const Odometry* msg)
{
  std::lock_guard<std::mutex> lock(mutex_pd_);
  *(planner_data_->self_odometry) = *msg;
}
void Behavior_path_planner::onAcceleration(const AccelWithCovarianceStamped* msg)
{
  std::lock_guard<std::mutex> lock(mutex_pd_);
  *(planner_data_->self_acceleration) = *msg;
}
void Behavior_path_planner::onCurrentLatErr(const Float32Stamped* msg)
{
  std::lock_guard<std::mutex> lock(mutex_pd_);
  planner_data_->current_lat_err = msg->data;
}
void Behavior_path_planner::onPerception(const PredictedObjects* msg)
{
  std::lock_guard<std::mutex> lock(mutex_pd_);
  *(planner_data_->dynamic_object) = *msg;
}
void Behavior_path_planner::onOccupancyGrid(const OccupancyGrid* msg)
{
  std::lock_guard<std::mutex> lock(mutex_pd_);
  *(planner_data_->occupancy_grid) = *msg;
}
void Behavior_path_planner::onPoseStamped(const PoseStamped* msg)
{
  std::lock_guard<std::mutex> lock(mutex_pd_);
  *(planner_data_->self_pose) = *msg;
}
void Behavior_path_planner::onExternalApproval(const ApprovalMsg* msg)
{
  std::lock_guard<std::mutex> lock(mutex_pd_);
  planner_data_->approval.is_approved.data = msg->approval;
  // TODO(wep21): Replace msg stamp after {stamp: now} is implemented in ros2 topic pub
  planner_data_->approval.is_approved.stamp = migration_utils::getTimeStampNow();
}
void Behavior_path_planner::onForceApproval(const PathChangeModule* msg)
{
  std::lock_guard<std::mutex> lock(mutex_pd_);
  auto getModuleName = [](PathChangeModuleId module) {
    if (module.type == PathChangeModuleId_Constants::FORCE_LANE_CHANGE) {
      return "ForceLaneChange";
    } else {
      return "NONE";
    }
  };
  planner_data_->approval.is_force_approved.module_name = getModuleName(msg->module_0);
  planner_data_->approval.is_force_approved.stamp = msg->header.stamp;
}
void Behavior_path_planner::onMap(const HADMapBin* msg)
{
  std::lock_guard<std::mutex> lock(mutex_pd_);
  planner_data_->route_handler->setMap(*msg);

  // std::cout << " onMap::planner_data_->route_handler->isHandlerReady() = " 
  //         << planner_data_->route_handler->isHandlerReady() << std::endl;
}
void Behavior_path_planner::onRoute(const LaneletRoute* msg)
{
  std::lock_guard<std::mutex> lock(mutex_pd_);
  const bool is_first_time = !(planner_data_->route_handler->isHandlerReady());

  planner_data_->route_handler->setRoute(*msg);

  // @why todo 在这里更新单词人物的左右最大值

  planner_data_->left_max_width = std::numeric_limits<double>::max();
  planner_data_->right_max_width = std::numeric_limits<double>::max();

  // std::cout << " onRoute::planner_data_->route_handler->isHandlerReady() = " 
  //       << planner_data_->route_handler->isHandlerReady() << std::endl;

  // Reset behavior tree when new route is received,
  // so that the each modules do not have to care about the "route jump".
  if (!is_first_time) {
    DebugLog("new route is received. reset behavior tree.");
    bt_manager_->resetBehaviorTree();
  }
}

bool Behavior_path_planner::onSetParam()
{
  if (!lane_change_param_ptr && !avoidance_param_ptr) {
    DebugLog("lane_change or avoidance param not initialized.");
    return false;
  }
  acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM, "avoidance_publish_debug_marker"});
  avoidance_param_ptr->publish_debug_marker = csValue;
  csValue = acfw::cs::client::CSClient::instance().get({PARAM, "lane_change_publish_debug_marker"});
  lane_change_param_ptr->publish_debug_marker = csValue;
  // std::cout << " publish_debug_marker:avoidance = " << (int)avoidance_param_ptr->publish_debug_marker
  //       << " lane_change = " << (int)lane_change_param_ptr->publish_debug_marker << std::endl;
  return true;
}

PathWithLaneId Behavior_path_planner::modifyPathForSmoothGoalConnection(
  const PathWithLaneId & path) const
{
  const auto goal = planner_data_->route_handler->getGoalPose();
  const auto goal_lane_id = planner_data_->route_handler->getGoalLaneId();

  auto refined_path = util::refinePathForGoal(
    planner_data_->parameters.refine_goal_search_radius_range, M_PI * 0.5, path, goal,
    goal_lane_id);
  refined_path.header.frame_id = "map";
  refined_path.header.stamp = migration_utils::getTimeStampNow();

  return refined_path;
}

Behavior_path_planner::~Behavior_path_planner() {
    delete planner_data_->self_pose;
    delete planner_data_->self_odometry;
    delete planner_data_->self_acceleration;
    delete planner_data_->dynamic_object;
    delete planner_data_->occupancy_grid;
    delete current_scenario_;
}

//Export the runnable(Behavior_path_planner) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Behavior_path_planner)


}
}
