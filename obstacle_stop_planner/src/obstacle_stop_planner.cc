#include "obstacle_stop_planner.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/utils/Json.h"
#include <algorithm>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using namespace transform_frame_ac;

namespace motion_planning
{

using motion_utils::calcLongitudinalOffsetPose;
using motion_utils::calcLongitudinalOffsetToSegment;
using motion_utils::calcSignedArcLength;
using motion_utils::findFirstNearestIndexWithSoftConstraints;
using motion_utils::findFirstNearestSegmentIndexWithSoftConstraints;
using tier4_autoware_utils::calcDistance2d;
using tier4_autoware_utils::createPoint;
using tier4_autoware_utils::getPoint;
using tier4_autoware_utils::getPose;
using tier4_autoware_utils::getRPY;

namespace bg = boost::geometry;
using Pointbg = bg::model::d2::point_xy<double>;
using Polygon = bg::model::polygon<Pointbg, false>;
using Line = bg::model::linestring<Pointbg>;
bool is_first_idx = false;

namespace
{
// & add this
Pointbg convertPointRosToBoost(const AC_ROS::geometry_msgs::msg::Point & point)
{
    const Pointbg point2d(point.x, point.y);
    return point2d;
}
// & add this
AC_ROS::geometry_msgs::msg::Vector3 rpyFromQuat(const AC_ROS::geometry_msgs::msg::Quaternion & q)
{
    tf2::Quaternion quat(q.x, q.y, q.z, q.w);
    tf2::Matrix3x3 mat(quat);
    double roll, pitch, yaw;
    mat.getRPY(roll, pitch, yaw);
    AC_ROS::geometry_msgs::msg::Vector3 rpy;
    rpy.x = roll;
    rpy.y = pitch;
    rpy.z = yaw;
    return rpy;
}

// searchObstacleWithObject use tool
Polygon getPolygon(
  const AC_ROS::geometry_msgs::msg::Pose & pose, const AC_ROS::geometry_msgs::msg::Vector3 & size,
  const double center_offset, const double l_margin = 0.0, const double w_margin = 0.0)
{
    Polygon obj_poly;
    AC_ROS::geometry_msgs::msg::Vector3 obj_rpy = rpyFromQuat(pose.orientation);

    double l = size.x * std::cos(obj_rpy.y) + l_margin;
    double w = size.y * std::cos(obj_rpy.x) + w_margin;
    double co = center_offset;
    bg::exterior_ring(obj_poly) = boost::assign::list_of<Pointbg>(l / 2.0 + co, w / 2.0)(
    -l / 2.0 + co, w / 2.0)(-l / 2.0 + co, -w / 2.0)(l / 2.0 + co, -w / 2.0)(l / 2.0 + co, w / 2.0);

    // rotate polygon
    bg::strategy::transform::rotate_transformer<bg::radian, double, 2, 2> rotate(
    -obj_rpy.z);  // original:clockwise rotation
    Polygon rotate_obj_poly;
    bg::transform(obj_poly, rotate_obj_poly, rotate);
    // translate polygon
    bg::strategy::transform::translate_transformer<double, 2, 2> translate(
    pose.position.x, pose.position.y);
    Polygon translate_obj_poly;
    bg::transform(rotate_obj_poly, translate_obj_poly, translate);
    return translate_obj_poly;
}
}  // namespace

//Initialize the runnable instance when it starts
bool Obstacle_stop_planner::init() noexcept
{
    // Read domain_id from configuration
    auto configModule = getModule<module::ConfigurationModule>();
    auto parameters_ = configModule->parameters();
    std::string err;
    auto res_json = acfw::rte::utils::Json::parse(parameters_, err);
    auto domain_params = res_json["domain"];
    int domain_id = 0;
    if (domain_params.isNull()) {
        ErrorLog("parameters_: domain is null. Using domain_id 0");
    } else {
        domain_id = static_cast<int>(domain_params.numberValue());
        InfoLog("Using domain_id: %d", domain_id);
    }

    arrival_checker_ = std::make_unique<planning::mission_planner::ArrivalChecker>();
    auto ret = Obstacle_stop_plannerBase::init();
    if (!ret)
    {
        ErrorLog("Obstacle_stop_planner runnable init failure !");
        return false;
    }

    // Paramater declaration
    vehicle_info_ = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();
    const auto & i = vehicle_info_;
    declareParameters();

    // Initializer of AdaptiveCruiseController
    acc_controller_ = startModule<AdaptiveCruiseController>(i.vehicle_width_m, i.vehicle_length_m, i.max_longitudinal_offset_m);
    acc_controller_->show_debug_info_ = stop_param_.is_showing_debug_info_;
    bool acc_controller_flag = true;
    acc_controller_flag = acc_controller_flag && (acc_controller_ != nullptr);
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec
            = configModule->getServiceSpecification("ACCa_pub",
                module::ConfigurationModule::ServiceRole::Server);
        InfoLog("AdaptiveCruiseController provider spec is %s.", spec);
        acc_controller_flag = acc_controller_flag && (acc_controller_->initAccaPub(spec));

        spec = configModule->getServiceSpecification("outa_pub",
                module::ConfigurationModule::ServiceRole::Server);
        InfoLog("AdaptiveCruiseController provider spec is %s.", spec);
        acc_controller_flag = acc_controller_flag && (acc_controller_->initOutaPub(spec));

        spec = configModule->getServiceSpecification("CAHa_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("AdaptiveCruiseController provider spec is %s.", spec);
        acc_controller_flag = acc_controller_flag && (acc_controller_->initCahaPub(spec));

        spec = configModule->getServiceSpecification("IIDMa_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("AdaptiveCruiseController provider spec is %s.", spec);
        acc_controller_flag = acc_controller_flag && (acc_controller_->initIidmaPub(spec));
        
        spec = configModule->getServiceSpecification("cutina_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("AdaptiveCruiseController provider spec is %s.", spec);
        acc_controller_flag = acc_controller_flag && (acc_controller_->initCutinaPub(spec));

        spec = configModule->getServiceSpecification("doCutin_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("AdaptiveCruiseController provider spec is %s.", spec);
        acc_controller_flag = acc_controller_flag && (acc_controller_->initDocutinPub(spec));

        spec = configModule->getServiceSpecification("acc_debug_values_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("AdaptiveCruiseController provider spec is %s.", spec);
        acc_controller_flag = acc_controller_flag && (acc_controller_->initAccDebugValuesPub(spec));
    }
    if (!acc_controller_flag)
    {
        ErrorLog("AdaptiveCruiseController init failure.");
        return false;
    }
    
    // Initializer of ObstacleStopPlannerDebugNode
    debug_ptr_ = startModule<ObstacleStopPlannerDebugNode>(i.max_longitudinal_offset_m);
    bool debug_ptr_flag = true;
    debug_ptr_flag = debug_ptr_flag && (debug_ptr_ != nullptr);
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec
            = configModule->getServiceSpecification("virtual_wall_pub",
                module::ConfigurationModule::ServiceRole::Server);
        InfoLog("ObstacleStopPlannerDebugNode provider spec is %s.", spec);
        debug_ptr_flag = debug_ptr_flag && (debug_ptr_->initVirtualWallPub(spec));

        spec = configModule->getServiceSpecification("debug_marker_array_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("ObstacleStopPlannerDebugNode provider spec is %s.", spec);
        debug_ptr_flag = debug_ptr_flag && (debug_ptr_->initDebugMarkerArrayPub(spec));

        spec = configModule->getServiceSpecification("stop_reasons_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("ObstacleStopPlannerDebugNode provider spec is %s.", spec);
        debug_ptr_flag = debug_ptr_flag && (debug_ptr_->initStopReasonsPub(spec));
        
        spec = configModule->getServiceSpecification("obstacle_stop_debug_values_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("ObstacleStopPlannerDebugNode provider spec is %s.", spec);
        debug_ptr_flag = debug_ptr_flag && (debug_ptr_->initObstacleStopDebugValuesPub(spec));
    }
    if (!debug_ptr_flag)
    {
        ErrorLog("ObstacleStopPlannerDebugNode init failure.");
        return false;
    }

    last_detect_time_slowdown_point_ = getTimeStampNow();
    last_detect_time_collision_point_ = getTimeStampNow();

    tf_listener_ = startModule<transform_frame_ac::tf2_acos::TransformListener>(domain_id);
    if (!tf_listener_)
    {
        ErrorLog("TransformListener init failure.");
        return false;
    }

    // Setup diagnostic updater
    if (!updater_.init())
    {
        ErrorLog("obstacle_stop_planner diagnostic updater init failure !");
        return false;
    }
    updater_.setHardwareID("obstacle_stop_planner");
    updater_.add("Handle_Soil_Disposal_Stop", this, &Obstacle_stop_planner::HandleSoilDisposalStop);

    return true;
}

void Obstacle_stop_planner::change_state()
{
    ACRT::std_msgs::msg::Bool bool_msg;
    bool_msg.data = is_stopped_;  // 设置布尔值
    // 发布布尔消息
    m_is_arrived_fixedpointarrived_pubProvider->sendEvent(&bool_msg);
}

Trajectory extendTrajectoryT(
  const Trajectory & input, const double extend_distance, const double step_length)
{
    Trajectory output = input;

    if (extend_distance < std::numeric_limits<double>::epsilon()) {
        return output;
    }

    const auto goal_point = input.points.back();

    double extend_sum = 0.0;
    while (extend_sum <= (extend_distance - step_length)) {
        const auto extend_trajectory_point = getExtendTrajectoryPoint(extend_sum, goal_point);
        output.points.push_back(extend_trajectory_point);
        extend_sum += step_length;
    }
    const auto extend_trajectory_point = getExtendTrajectoryPoint(extend_distance, goal_point);
    output.points.push_back(extend_trajectory_point);

    return output;
}

void Obstacle_stop_planner::searchObstacle(
  const TrajectoryPoints & decimate_trajectory, TrajectoryPoints & output,
  PlannerData & planner_data, const Header & trajectory_header, const VehicleInfo & vehicle_info,
  const StopParam & stop_param, const PointCloud2::SharedPtr obstacle_ros_pointcloud_ptr)
{
    // search candidate obstacle pointcloud
    PointCloud::Ptr slow_down_pointcloud_ptr(new PointCloud);
    PointCloud::Ptr obstacle_candidate_pointcloud_ptr(new PointCloud);
    if (!searchPointcloudNearTrajectory(
            decimate_trajectory, obstacle_ros_pointcloud_ptr, obstacle_candidate_pointcloud_ptr,
            trajectory_header, vehicle_info, stop_param)) {
        return;
    }

    for (size_t i = 0; i < decimate_trajectory.size() - 1; ++i) {
        // create one step circle center for vehicle
        const auto & p_front = decimate_trajectory.at(i).pose;
        const auto & p_back = decimate_trajectory.at(i + 1).pose;
        const auto prev_center_pose = getVehicleCenterFromBase(p_front, vehicle_info);
        const Point2d prev_center_point(prev_center_pose.position.x, prev_center_pose.position.y);
        const auto next_center_pose = getVehicleCenterFromBase(p_back, vehicle_info);
        const Point2d next_center_point(next_center_pose.position.x, next_center_pose.position.y);

        if (node_param_.enable_slow_down) {
            std::vector<cv::Point2d> one_step_move_slow_down_range_polygon;
            // create one step polygon for slow_down range
            createOneStepPolygon(
                p_front, p_back, one_step_move_slow_down_range_polygon, vehicle_info,
                slow_down_param_.lateral_margin);
            debug_ptr_->pushPolygon(
                one_step_move_slow_down_range_polygon, p_front.position.z, PolygonType::SlowDownRange);

            planner_data.found_slow_down_points = withinPolygon(
                one_step_move_slow_down_range_polygon, slow_down_param_.slow_down_search_radius,
                prev_center_point, next_center_point, obstacle_candidate_pointcloud_ptr,
                slow_down_pointcloud_ptr);

            const auto found_first_slow_down_points =
                planner_data.found_slow_down_points && !planner_data.slow_down_require;

            if (found_first_slow_down_points) {
                // found nearest slow down obstacle
                planner_data.decimate_trajectory_slow_down_index = i;
                planner_data.slow_down_require = true;
                getNearestPoint(
                    *slow_down_pointcloud_ptr, p_front, &planner_data.nearest_slow_down_point,
                    &planner_data.nearest_collision_point_time);
                getLateralNearestPoint(
                    *slow_down_pointcloud_ptr, p_front, &planner_data.lateral_nearest_slow_down_point,
                    &planner_data.lateral_deviation);

                debug_ptr_->pushObstaclePoint(planner_data.nearest_slow_down_point, PointType::SlowDown);
                debug_ptr_->pushPolygon(one_step_move_slow_down_range_polygon, 
                                        p_front.position.z, PolygonType::SlowDown);

                last_detect_time_slowdown_point_ = trajectory_header.stamp;
            }

        } else {
            slow_down_pointcloud_ptr = obstacle_candidate_pointcloud_ptr;
        }

        {
            std::vector<cv::Point2d> one_step_move_vehicle_polygon;
            // create one step polygon for vehicle
            createOneStepPolygon(
                p_front, p_back, one_step_move_vehicle_polygon, vehicle_info, stop_param.lateral_margin);
            debug_ptr_->pushPolygon(
                one_step_move_vehicle_polygon, decimate_trajectory.at(i).pose.position.z,
                PolygonType::Vehicle);

            PointCloud::Ptr collision_pointcloud_ptr(new PointCloud);
            collision_pointcloud_ptr->header = obstacle_candidate_pointcloud_ptr->header;

            planner_data.found_collision_points = withinPolygon(
                one_step_move_vehicle_polygon, stop_param.stop_search_radius, prev_center_point,
                next_center_point, slow_down_pointcloud_ptr, collision_pointcloud_ptr);

            if(planner_data.found_collision_points) {
                planner_data.decimate_trajectory_collision_index = i;
                getNearestPoint(*collision_pointcloud_ptr, p_front, &planner_data.nearest_collision_point,
                                &planner_data.nearest_collision_point_time);

                debug_ptr_->pushObstaclePoint(planner_data.nearest_collision_point, PointType::Stop);
                debug_ptr_->pushPolygon(one_step_move_vehicle_polygon,
                                        p_front.position.z, PolygonType::Collision);

                planner_data.stop_require = planner_data.found_collision_points;

                mutex_.lock();
                const auto object_ptr = object_ptr_;
                const auto current_velocity_ptr = current_velocity_ptr_;
                mutex_.unlock();

                acc_controller_->insertAdaptiveCruiseVelocity(
                    decimate_trajectory, planner_data.decimate_trajectory_collision_index,
                    planner_data.current_pose, planner_data.nearest_collision_point,
                    planner_data.nearest_collision_point_time, object_ptr, current_velocity_ptr,
                    &planner_data.stop_require, &output, trajectory_header);

                if (planner_data.stop_require) {
                    last_detect_time_collision_point_ = trajectory_header.stamp;
                }

                break;
            }
        }
    }
}

double calcObjectMaxLength(const AC_ROS::autoware_auto_perception_msgs::msg::Shape & shape)
{
    using namespace AC_ROS::autoware_auto_perception_msgs::msg;
    if (shape.type == Shape_Constants::BOUNDING_BOX) {
        return std::hypot(shape.dimensions.x / 2.0, shape.dimensions.y / 2.0);
    } else if (shape.type == Shape_Constants::CYLINDER) {
        return shape.dimensions.x / 2.0;
    } else if (shape.type == Shape_Constants::POLYGON) {
        double max_length_to_point = 0.0;
        for (const auto rel_point : shape.footprint.points) {
        const double length_to_point = std::hypot(rel_point.x, rel_point.y);
        if (max_length_to_point < length_to_point) {
            max_length_to_point = length_to_point;
        }
        }
        return max_length_to_point;
    }

    throw std::logic_error("The shape type is not supported in obstacle_cruise_planner.");
}

PredictedPath getHighestConfidencePredictedPath(const PredictedObject & predicted_object)
{
  const auto reliable_path = std::max_element(
    predicted_object.kinematics.predicted_paths.begin(),
    predicted_object.kinematics.predicted_paths.end(),
    [](const PredictedPath & a, const PredictedPath & b) { return a.confidence < b.confidence; });
  return *reliable_path;
}

// ===============================================================
//         @why add 使用object处理障碍物停车的逻辑
// ===============================================================
std::string toHexString(const AC_ROS::unique_identifier_msgs::msg::UUID & id)
{
  std::stringstream ss;
  for (auto i = 0; i < 16; ++i) {
    ss << std::hex << std::setfill('0') << std::setw(2) << +id.uuid[i];
  }
  return ss.str();
}

void Obstacle_stop_planner::HandleSoilDisposalStop(DiagnosticStatusWrapper & stat)
{
    if(dumping_stopped_due_to_encountering_debris_){
        const std::string error_msg = 
        "[Obstacle Stop Planner Node]: dumping process stopped due to encountering debris.";
        const auto diag_level = AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::ERROR;
        stat.summary(diag_level, error_msg);
        return;
    }else{
        const std::string error_msg = "[Obstacle Stop Planner Node]: Normal.";
        const auto diag_level = AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK;
        stat.summary(diag_level, error_msg);
    }
}

void Obstacle_stop_planner::searchObstacleWithObject(
  const TrajectoryPoints & decimate_trajectory, TrajectoryPoints & output,
  PlannerData & planner_data,const Header & trajectory_header, const StopParam & stop_param)
{
    // std::cout<<" searchObstacleWithObject "<<std::endl;

    // * 得到最近点 planner_data.decimate_trajectory_collision_index
    double nearest_obj_vel = 0.0;
    double nearest_obj_yaw = 0.0;

    // search
    double check_width = 25.0;
    // bool is_driving_forward = false;

    double obj_vel;
    // double obj_yaw;
    int object_id=0;
    // double traj_yaw;
    std::string now_object_id;

    // qingzhi AEB
    int label = 0;
    double perception_info_obj_x = 0.0;
    double perception_info_obj_y = 0.0;
    double perception_info_obj_vx = 0.0;
    double perception_info_obj_vy = 0.0;
    int perception_info_obj_means_flag = 0;
    int perception_info_obj_move_flag = 0;
    double dist_from_obstacle_to_traj_with_ego_width = 0;
    auto aeb_information = std::make_shared<AebInformation>();
    PredictedObjects stop_object;
    PredictedObject stop_pre_object;

    std::vector<double> out_collision_distances;
    std::vector<double> pre_out_collision_distances;

    // TODO 增加判断是否使用障碍物预测路径接口 if_use_prediction
    const auto trajectory = motion_utils::convertToAcrtTrajectory(decimate_trajectory);
    const auto is_driving_forward_boost = motion_utils::isDrivingForwardWithTwist(trajectory.points);
    bool is_driving_forward = is_driving_forward_boost.get();
    double if_use_prediction = true;
    // * use objects
    if(!if_use_prediction ){
        for (size_t i = 0; i < decimate_trajectory.size() - 1; ++i) {

            // * 增加标志位 bool find_within_points = false;
            planner_data.found_collision_points = false;
            AC_ROS::geometry_msgs::msg::Point nearest_collision_p_ros;
            nearest_collision_p_ros.x = decimate_trajectory.at(i).pose.position.x;
            nearest_collision_p_ros.y = decimate_trajectory.at(i).pose.position.y;
            nearest_collision_p_ros.z = decimate_trajectory.at(i).pose.position.z;

            /* get object velocity, and current yaw */
            // double traj_yaw = tf2::getYaw(decimate_trajectory.at(i).pose.orientation);

            // double now_object_shape_x = 0.0;

            const Pointbg collision_point_2d = convertPointRosToBoost(nearest_collision_p_ros);

            for (const auto & obj : object_ptr_->objects) {
                const Polygon obj_poly = getPolygon(
                    obj.kinematics.initial_pose_with_covariance.pose, 
                    obj.shape.dimensions, 0.0, 0.0, 0.0);// TODO origin is 2.0 0.5
                // std::vector<cv::Point2d> one_step_move_vehicle_polygon;
                // one_step_move_vehicle_polygon = obj_poly;
                if (boost::geometry::distance(obj_poly, collision_point_2d) <= 1.5) {
                    // * 增加对于刚看到障碍物的额外处理逻辑，对于在1.3 < 1.5 位置的障碍物增加感知延迟
                    bool add_object = false;
                    if(boost::geometry::distance(obj_poly, collision_point_2d) <= 1.3){
                        add_object = true;
                    }else{
                        // 对于障碍物增加延迟， 并计算横向速度， 若满足， 则add_object = true;
                        // 同一障碍物，则current_object_iter ++
                        if(pre_object_id == toHexString(obj.object_id)){
                        current_object_iter ++;
                        if(current_object_iter > 2)
                            add_object = true;
                        }
                    }
                    if(add_object){
                        current_object_iter = 0;
                        double obj_yaw = tf2::getYaw(obj.kinematics.initial_pose_with_covariance.pose.orientation);
                        // * 对于障碍物速度，使用轨迹速度
                        double object_velocity = std::sqrt(
                            obj.kinematics.initial_twist_with_covariance.twist.linear.x * obj.kinematics.initial_twist_with_covariance.twist.linear.x +
                            obj.kinematics.initial_twist_with_covariance.twist.linear.y * obj.kinematics.initial_twist_with_covariance.twist.linear.y);
                        // obj_vel = object_velocity * std::cos(obj_yaw - traj_yaw);
                        obj_vel = object_velocity;// 变现在 cruise已经处理了，...

                        // get_obj = true;
                        planner_data.decimate_trajectory_collision_index = i;
                        ///* 增加障碍物中心点
                        planner_data.nearest_collision_point.x = decimate_trajectory.at(i).pose.position.x;
                        planner_data.nearest_collision_point.y = decimate_trajectory.at(i).pose.position.y;
                        nearest_obj_vel = obj_vel;
                        nearest_obj_yaw = obj_yaw;
                        planner_data.found_collision_points = true;
                        now_object_id = toHexString(obj.object_id);
                        // now_object_shape_x = obj.shape.dimensions.x;
                        // std::cout<<" *********** now object id is *********** "<<std::endl;
                        // for (auto i = 0; i < 16; ++i) {
                        //   std::cout << " uuid "<< i << " is " <<+obj.object_id.uuid[i]<<std::endl;
                        // }
                        // std::cout<<" ************ "<<std::endl;
                        // * 增加当前障碍物时间戳
                        now_objects_detected_time = getSecFromTimeStamp(object_ptr_->header.stamp);
                        // * 可视化障碍物
                        // debug_ptr_->pushPose(obj.kinematics.initial_pose_with_covariance.pose, PoseType::SlowDownStart);
                        break;
                    }
                }
            }//end for object
            if (planner_data.found_collision_points) break; // 找到障碍物， break traj的循环
        } //end for traj
    }else{
        // do it by prediction @ dsm
        // you need give :
        // planner_data.found_collision_points = true;
        // now_object_id = toHexString(obj.object_id);
        // now_objects_detected_time = getSecFromTimeStamp(object_ptr_->header.stamp);
        // planner_data.decimate_trajectory_collision_index = i;
        // //~ 增加障碍物中心点
        // planner_data.nearest_collision_point.x = obj.kinematics.initial_pose_with_covariance.pose.position.x;
        // planner_data.nearest_collision_point.y = obj.kinematics.initial_pose_with_covariance.pose.position.y;
        // nearest_obj_vel = obj_vel;
        // nearest_obj_yaw = obj_yaw;

        ////////////////////////////////////////////////////////
        const auto current_time = getTimeStampNow();
        const PredictedObjects & predicted_objects = *object_ptr_;
        const auto time_stamp = predicted_objects.header.stamp;

        // const size_t ego_idx = findExtendedNearestIndex(
        //   traj, current_pose, nearest_dist_deviation_threshold_, nearest_yaw_deviation_threshold_);

        // calculate decimated trajectory
        // const auto trimmed_traj = trimTrajectoryFrom(traj, ego_idx);
        // const auto decimated_traj =
        //   decimateTrajectory(trimmed_traj, obstacle_filtering_param_.decimate_trajectory_step_length);

        if (decimate_trajectory.size() < 2) {
            InfoLog("@@@@ decimate_trajectory.size() %zu", decimate_trajectory.size());
            // std::cout<<" @@@@ decimate_trajectory.size() "<<decimate_trajectory.size()<<std::endl;

            return ;
        }
        const auto decimate_traj = motion_utils::convertToAcrtTrajectory(decimate_trajectory);
        const auto extended_traj = extendTrajectoryT(decimate_traj, 5.0,1.0);

        // calculate extended trajectory polygons
        const auto extended_traj_polygons = polygon_utils::createOneStepPolygons(extended_traj, vehicle_info_, 0.0);

        std::vector<TargetObstacle> target_obstacles;
        size_t min_col_idx = 1000;
        const auto is_driving_forward_boost = motion_utils::isDrivingForwardWithTwist(extended_traj.points);
        bool is_driving_forward = is_driving_forward_boost.get();
        is_driving_backward = !is_driving_forward;
        //stop_object

        stop_object.header = predicted_objects.header;
        // const auto time_stamp = predicted_objects.header.stamp;

        for (const auto & predicted_object : predicted_objects.objects) {
            const auto object_id = toHexString(predicted_object.object_id).substr(0, 4);

            const auto current_object_pose = obstacle_stop_utils::getCurrentObjectPose(
                predicted_object, predicted_objects.header, current_time, true);

            // const auto & object_velocity =
            //   predicted_object.kinematics.initial_twist_with_covariance.twist.linear.x;

            // rough detection area filtering without polygons
            const double dist_from_obstacle_to_traj = [&]() {
                return motion_utils::calcLateralOffset(
                extended_traj.points, current_object_pose.pose.position);
            }();
            const double obstacle_max_length = calcObjectMaxLength(predicted_object.shape);
            dist_from_obstacle_to_traj_with_ego_width = dist_from_obstacle_to_traj; // 修正距离，减去车宽和障碍物最大长度
            if(stop_param_.is_showing_debug_info_)
            {
                InfoLog(" dist_from_obstacle_to_traj %.2f at %d %d %f %f | 到本车直线距离: %.2f",
                    dist_from_obstacle_to_traj, current_time.sec, current_time.nanosec,
                    current_object_pose.pose.position.x, current_object_pose.pose.position.y,
                    std::sqrt(
                        std::pow(current_object_pose.pose.position.x - current_velocity_ptr_->pose.pose.position.x, 2) +
                        std::pow(current_object_pose.pose.position.y - current_velocity_ptr_->pose.pose.position.y, 2) +
                        std::pow(current_object_pose.pose.position.z - current_velocity_ptr_->pose.pose.position.z, 2)));
            }
            
            // todo 修正为实际距离: bg distance

            if (std::fabs(dist_from_obstacle_to_traj) >
                vehicle_info_.vehicle_width_m + obstacle_max_length +
                check_width) {
                if(stop_param_.is_showing_debug_info_)
                    {
                        InfoLog("Ignore obstacle (%s) since it is far from the trajectory.", object_id.c_str());
                    }
                continue;
            }

            // Get highest confidence predicted path
            const auto predicted_path = getHighestConfidencePredictedPath(predicted_object);
            const auto resampled_predicted_path = perception_utils::resamplePredictedPath(
                predicted_path, 0.1,10.0);

            const int64_t lanelet_id = getCurrentLaneletId();
            // std::cout << "标签条件满足情况： " << std::endl;
            // std::cout << "if_use_backward_stop_distance: "
            //           << (stop_param.if_use_backward_stop_distance ? "满足" : "不满足") << std::endl;
            // std::cout << "obstacle_label_ == 1: " << (predicted_object.classification.front().label == 1 ? "满足" : "不满足")
            //           << std::endl;
            // std::cout << "lanelet_id == -1" << (lanelet_id == -1 ? "满足" : "不满足") << std::endl;
            // std::cout << "!is_driving_backward: " << (!is_driving_backward ? "满足" : "不满足") << std::endl;

            if(stop_param.if_use_backward_stop_distance && 
                predicted_object.classification.front().label == stop_param.backward_obstacle_label
                 && lanelet_id == -1 && 
                !is_driving_backward){
                std::vector<AC_ROS::geometry_msgs::msg::PointStamped> pre_collision_points;
                std::vector<size_t> pre_collision_index;
                pre_collision_points = polygon_utils::getCollisionPoints(
                    extended_traj, extended_traj_polygons, predicted_objects.header, resampled_predicted_path,
                    predicted_object.shape, current_time, vehicle_info_.max_longitudinal_offset_m,
                    is_driving_forward, pre_collision_index, pre_out_collision_distances);
                
                if(!pre_out_collision_distances.empty()){
                    // std::cout << "min_collision_distance_ < 0: "
                    //  << (pre_out_collision_distances.front() < 0 ? "满足" : "不满足") << std::endl;
                    if(pre_out_collision_distances.front() < 0){
                        // planner_data.pre_min_collision_distance = pre_out_collision_distances.front();
                        InfoLogThrottle(60000, "挡墙停障起步中");
                        continue;
                    }
                }
            }

            // calculate current collision points
            std::vector<AC_ROS::geometry_msgs::msg::PointStamped> closest_collision_points;
            const auto first_within_idx = polygon_utils::getCollisionIndex(
                extended_traj, extended_traj_polygons, current_object_pose, predicted_object.shape,
                closest_collision_points);

            // precise detection area filtering with polygons
            std::vector<AC_ROS::geometry_msgs::msg::PointStamped> collision_points;
            std::vector<size_t> collision_index;
            double object_vel = 
            predicted_object.kinematics.initial_twist_with_covariance.twist.linear.x;
            // 修正对于 UNKNOWN 的速度处理，需要将分速度计算为和速度:
            if(predicted_object.classification.front().label == 0){
                object_vel = std::sqrt(
                    predicted_object.kinematics.initial_twist_with_covariance.twist.linear.x * predicted_object.kinematics.initial_twist_with_covariance.twist.linear.x +
                    predicted_object.kinematics.initial_twist_with_covariance.twist.linear.y * predicted_object.kinematics.initial_twist_with_covariance.twist.linear.y);
            }
            // todo why 0902 在这里进行新增，对于不使用轨迹预测的目标车， 直接走下面的if
            // mine_drive_limit_priority_
            // predicted_object.priority

            if (first_within_idx) {
                // calculate nearest collision point
                collision_points = polygon_utils::getCollisionPoints(
                    extended_traj, extended_traj_polygons, predicted_objects.header, resampled_predicted_path,
                    predicted_object.shape, current_time, vehicle_info_.max_longitudinal_offset_m,
                    is_driving_forward, collision_index, out_collision_distances);
            }else{
                // 若本车优先级高于目标车辆，则不进行障碍物预测，否则进行障碍物预测
                // InfoLog("mine_drive_limit_priority_: (%d) predicted_object.priority:(%d)",
                // mine_drive_limit_priority_, predicted_object.priority);

                if(mine_drive_limit_priority_ > predicted_object.priority){
                    continue;
                }

                if (std::fabs(dist_from_obstacle_to_traj) >
                    vehicle_info_.vehicle_width_m + obstacle_max_length +
                    check_width) {
                    if(stop_param_.is_showing_debug_info_)
                    {
                        InfoLog("Ignore outside obstacle (%s) since it is far from the trajectory.", object_id.c_str());
                    }
                    continue;
                }

                // 为了安全考虑 去除了这部分
                // if (std::fabs(object_vel) < 1.0) {
                //   InfoLog("Ignore outside obstacle (%s) since the obstacle velocity is low.", object_id.c_str());
                //   continue;
                // }

                // const auto is_driving_forward = motion_utils::isDrivingForwardWithTwist(msg->points);
                collision_points = polygon_utils::willCollideWithSurroundObstacle(
                    extended_traj, extended_traj_polygons, predicted_objects.header, resampled_predicted_path,
                    predicted_object.shape, current_time, vehicle_info_.vehicle_width_m + check_width,
                    1.0, 20.0, collision_index, vehicle_info_.max_longitudinal_offset_m, is_driving_forward, out_collision_distances);

                if (collision_points.empty()) {
                    // Ignore vehicle obstacles outside the trajectory, whose predicted path
                    // overlaps the ego trajectory in a certain time.
                    if(stop_param_.is_showing_debug_info_)
                    {
                        InfoLog("Ignore outside obstacle (%s) since it will not collide with the ego.",
                            object_id.c_str());
                    }
                    continue;
                }
                // break;
                // Ignore obstacles behind the ego vehicle.
                // Note: Only using isFrontObstacle(), behind obstacles cannot be filtered
                // properly when the trajectory is crossing or overlapping.
                // const size_t first_collision_index = collision_index.front();
                // if (!isFrontCollideObstacle(extended_traj, predicted_object, first_collision_index)) {
                //   continue;
                // }
            }
            if (!collision_points.empty()) {
                auto min_idx_tmp = *std::min_element(collision_index.begin(), collision_index.end());
                if((min_col_idx > min_idx_tmp)&&(min_idx_tmp < decimate_trajectory.size())){
                    min_col_idx = min_idx_tmp;

                    // min_col_idx = collision_index.at(0);
                    // stop_object
                    stop_pre_object = predicted_object;

                    planner_data.obstacle_label = predicted_object.classification.front().label;

                    if (!out_collision_distances.empty()) {
                        planner_data.min_collision_distance = out_collision_distances.front();
                    } else {
                        WarnLog("out_collision_distances is empty for current obstacle");
                    }

                    // const auto time_stamp = predicted_objects.header.stamp;
                    
                    // get_obj = true;
                    planner_data.decimate_trajectory_collision_index = min_col_idx;
                    //~ 增加障碍物中心点
                    planner_data.nearest_collision_point.x = collision_points.at(0).point.x;
                    planner_data.nearest_collision_point.y = collision_points.at(0).point.y;
                    nearest_obj_vel = object_vel;
                    nearest_obj_yaw = tf2::getYaw(predicted_object.kinematics.initial_pose_with_covariance.pose.orientation);
                    planner_data.found_collision_points = true;
                    // if(decimate_trajectory.at(min_col_idx).longitudinal_velocity_mps == 0.0) {planner_data.found_collision_points = false;}
                    now_object_id = toHexString(predicted_object.object_id);
                    now_objects_detected_time = getSecFromTimeStamp(object_ptr_->header.stamp);
                    if(stop_param_.is_showing_debug_info_)
                    {
                        InfoLog("xxxxxxxxxxxxxxxx size: %zu first: %zu last: %zu x:%.2f y %.2f min_col_idx: %zu nearest_obj_vel: %.2f", decimate_trajectory.size(), collision_index.at(0), collision_index.back(),
                        collision_points.at(0).point.x, collision_points.at(0).point.y, min_col_idx, nearest_obj_vel);
                    }
                    // ========================================================================================

                    // & why 增加 aeb 信息
                    // *struct AebInformation{
                    // * uint8 label;
                    // * double perception_info_obj_x; // 目标纵向距离
                    // * double perception_info_obj_y; // 目标横向距离
                    // * double perception_info_obj_vx; // 目标纵向速度
                    // * double perception_info_obj_vy; // 目标横向速度
                    // * int perception_info_obj_means_flag; // 目标状态描述 0 无目标 1 预测 2 稳定跟踪
                    // * int perception_info_obj_move_flag; // 目标移动状态 0 静止 1 移动
                    // *};
                    // *AebInformation aeb_information;
                    // uint8 UNKNOWN = 0
                    // uint8 CAR = 1
                    // uint8 TRUCK = 2
                    // uint8 BUS = 3
                    // uint8 TRAILER = 4
                    // uint8 MOTORCYCLE = 5
                    // uint8 BICYCLE = 6
                    // uint8 PEDESTRIAN = 7
                    // const auto & label = transformed_object.classification.front().label;
                    // * 计算 qingzhi AEB 信息：
                    label = predicted_object.classification.front().label;
                    perception_info_obj_means_flag = 2;
                    if(nearest_obj_vel > 0.0)
                    {
                        perception_info_obj_move_flag = 1;
                    }else{
                        perception_info_obj_move_flag = 2;
                    }

                    // * 计算qingzhi参数
                    const double traj_yaw = tf2::getYaw(decimate_trajectory.at(min_col_idx).pose.orientation);
                    perception_info_obj_vx = nearest_obj_vel * std::cos(nearest_obj_yaw - traj_yaw) - current_velocity_ptr_->twist.twist.linear.x;
                    perception_info_obj_vy = nearest_obj_vel * std::sin(nearest_obj_yaw - traj_yaw);
                    // const auto is_driving_forward = motion_utils::isDrivingForwardWithTwist(extended_traj.points);
                    const double abs_ego_offset = is_driving_forward
                                                    ? std::abs(vehicle_info_.max_longitudinal_offset_m)
                                                    : std::abs(vehicle_info_.min_longitudinal_offset_m);
                    const double dist_from_ego_to_obstacle = motion_utils::calcSignedArcLength(
                        extended_traj.points, planner_data.current_pose.position, collision_points.at(0).point) - abs_ego_offset;

                    perception_info_obj_x = dist_from_ego_to_obstacle; //纵向距离

                    // dist_from_obstacle_to_traj_with_ego_width 左正右负
                    // dist_from_obstacle_to_traj_with_ego_width = dist_from_obstacle_to_traj - vehicle_info_.vehicle_width_m - obstacle_max_length; // 修正距离，减去车宽和障碍物最大长度

                    perception_info_obj_y = dist_from_obstacle_to_traj_with_ego_width;
                    if(dist_from_obstacle_to_traj_with_ego_width >= 0.0){
                        perception_info_obj_y = std::max(0.0 , dist_from_obstacle_to_traj_with_ego_width - vehicle_info_.vehicle_width_m - obstacle_max_length);
                    }else{
                        perception_info_obj_y = std::min(0.0 , dist_from_obstacle_to_traj_with_ego_width + vehicle_info_.vehicle_width_m + obstacle_max_length);
                    }

                    // if(dist_from_obstacle_to_traj_with_ego_width < 0){
                    //   perception_info_obj_y = 0;
                    // }
                    // else{
                    //   // cross product
                    //   auto dx = current_object_pose.pose.position.x - decimate_trajectory.at(min_col_idx).pose.position.x;
                    //   auto dy = current_object_pose.pose.position.y - decimate_trajectory.at(min_col_idx).pose.position.y;
                    //   double cross = std::cos(traj_yaw) * dy - std::sin(traj_yaw) * dx;
                    //   if (cross > 0) {
                    //     // object is on the left side of min_col_idx
                    //     perception_info_obj_y = dist_from_obstacle_to_traj_with_ego_width;
                    //   } else {
                    //     // object is on the right side of min_col_idx
                    //     perception_info_obj_y = - dist_from_obstacle_to_traj_with_ego_width;
                    //   }
                    // }

                    if(is_driving_forward){
                        aeb_information->label = label;
                        aeb_information->perception_info_obj_x = perception_info_obj_x;
                        aeb_information->perception_info_obj_y = perception_info_obj_y;
                        aeb_information->perception_info_obj_vx = perception_info_obj_vx;
                        aeb_information->perception_info_obj_vy = perception_info_obj_vy;
                        aeb_information->perception_info_obj_means_flag = perception_info_obj_means_flag;
                        aeb_information->perception_info_obj_move_flag = perception_info_obj_move_flag;
                    }else{
                        aeb_information->label = 0;
                        aeb_information->perception_info_obj_x = 0.0;
                        aeb_information->perception_info_obj_y = 0.0;
                        aeb_information->perception_info_obj_vx = 0.0;
                        aeb_information->perception_info_obj_vy = 0.0;
                        aeb_information->perception_info_obj_means_flag = 0;
                        aeb_information->perception_info_obj_move_flag = 0;
                    }

                    // m_aeb_Information_pubProvider->sendEvent(aeb_information.get());

                    // ========================================================================================
                }
            }
            // convert to obstacle type
            // const double trajectory_aligned_adaptive_cruise =
            //   calcAlignedAdaptiveCruise(predicted_object, traj);
            // const auto target_obstacle = TargetObstacle(
            //   time_stamp, predicted_object, trajectory_aligned_adaptive_cruise, collision_points);
            // target_obstacles.push_back(target_obstacle);
        }//for objs end
        ////////////////////////////////////////////////////////

    }// end if prediction
        // double col_point_distance;
        // * 输出相对距离
        // double dist_x = planner_data.nearest_collision_point.x - planner_data.current_pose.position.x;
        // double dist_y = planner_data.nearest_collision_point.y - planner_data.current_pose.position.y;
        // col_point_distance = std::sqrt(dist_x*dist_x + dist_y*dist_y) ;
    // std::cout<<"xxxxxxxxxxxxxxxx"<<planner_data.decimate_trajectory_collision_index<<" col_point_distance "<<col_point_distance<<std::endl;
    if (planner_data.found_collision_points) {
        // stop_object
        stop_object.objects.push_back(stop_pre_object);

        // @why 0617 判断出是倒车，且障碍物类型是渣土，目标速度小于0.5，自车速度小于0.5，和障碍物距离小于5m，发布诊断， key为“倒车时遇到渣土停车，是否原地排土·”
        // todo 确认渣土的label 这里还需要根据车辆到达渣土的距离进行进一步判定，并且还要增加自车速度的判定，等成建那边修改完之后再改
        // current_velocity_ptr_->twist.twist.linear.x < 0.5   col_point_distance_for_stop < 5

        // std::cout << "xxxxxxxxxxxxx" << planner_data.decimate_trajectory_collision_index << "col_point_distance_for_stop " << col_point_distance_for_stop << std::endl;
        if(!is_driving_forward && stop_pre_object.classification.front().label == 7 && stop_pre_object.kinematics.initial_twist_with_covariance.twist.linear.x < 0.5
        && current_velocity_ptr_->twist.twist.linear.x < 0.5 && perception_info_obj_x < 5){
            std::cout << "倒车时遇到渣土停车，是否原地排土 !is_driving_forward && stop_pre_object.classification.front().label == 7" 
                        << " && stop_pre_object.kinematics.initial_twist_with_covariance.twist.linear.x < 0.5"
                        << " && current_velocity_ptr_->twist.twist.linear.x < 0.5 && perception_info_obj_x < 5" << std::endl;
            // 发布异常诊断
            dumping_stopped_due_to_encountering_debris_ = true;
        }else{
            // 正常诊断
            dumping_stopped_due_to_encountering_debris_ = false;
        }

        m_stop_object_pubProvider->sendEvent(&stop_object);
        m_aeb_Information_pubProvider->sendEvent(aeb_information.get());
        planner_data.stop_require = planner_data.found_collision_points;

        // @ why 0227 增加相关的可视化

        std::vector<cv::Point2d> one_step_move_vehicle_polygon;
        // create one step polygon for vehicle

        // todo fixme 加判定
        // 计算 polygon index 时避免下溢
        // 确保轨迹至少有 2 个点
        bool pub_debug = true;
        if (decimate_trajectory.size() < 2 ) {
            InfoLog("xx decimate_trajectory.size() < 2 pub_debug = false");
            pub_debug = false;
        }
        if(planner_data.decimate_trajectory_collision_index >= decimate_trajectory.size()){
            InfoLog("xx planner_data.decimate_trajectory_collision_index >= decimate_trajectory.size() pub_debug = false");
            pub_debug = false;
        }
        for (size_t i = 0; i < decimate_trajectory.size() - 1; ++i) {
            // create one step circle center for vehicle
            const auto & p_front = decimate_trajectory.at(i).pose;
            const auto & p_back = decimate_trajectory.at(i + 1).pose;
            std::vector<cv::Point2d> one_step_move_vehicle_polygon;
            createOneStepPolygon(
                p_front, p_back, one_step_move_vehicle_polygon, vehicle_info_, 0.0);
            debug_ptr_->pushPolygon(
                one_step_move_vehicle_polygon, decimate_trajectory.at(i).pose.position.z,
                PolygonType::Vehicle);
        }
        if( pub_debug ){
            // traj
            // for (size_t i = 0; i < decimate_trajectory.size() - 1; ++i) {
            //   // create one step circle center for vehicle
            //   const auto & p_front = decimate_trajectory.at(i).pose;
            //   const auto & p_back = decimate_trajectory.at(i + 1).pose;
            //   std::vector<cv::Point2d> one_step_move_vehicle_polygon;
            //   createOneStepPolygon(
            //     p_front, p_back, one_step_move_vehicle_polygon, vehicle_info_, 0.0);
            //   debug_ptr_->pushPolygon(
            //     one_step_move_vehicle_polygon, decimate_trajectory.at(i).pose.position.z,
            //     PolygonType::Vehicle);
            // }

            size_t polygon_index = (planner_data.decimate_trajectory_collision_index > 0)
                ? planner_data.decimate_trajectory_collision_index - 1
                : 0;

            // 确保 polygon_index + 1 不越界
            if (polygon_index + 1 >= decimate_trajectory.size()) {
                polygon_index = decimate_trajectory.size() - 2; // 强制修正到合法范围
            }
            if(stop_param_.is_showing_debug_info_)
            {
                InfoLog("debug polygon_index: %zu collision_index: %zu trajectory.size: %zu",
                    polygon_index, planner_data.decimate_trajectory_collision_index, decimate_trajectory.size());
            }
            auto & p_front = decimate_trajectory.at(polygon_index).pose;
            auto & p_back = decimate_trajectory.at(polygon_index + 1).pose;

            debug_ptr_->pushObstaclePoint(planner_data.nearest_collision_point, PointType::SlowDown);
            createOneStepPolygon(
                p_front, p_back, one_step_move_vehicle_polygon, vehicle_info_, 0.0);
            debug_ptr_->pushPolygon(
                one_step_move_vehicle_polygon, decimate_trajectory.at(planner_data.decimate_trajectory_collision_index).pose.position.z,
                PolygonType::Collision);

        }


        // auto acc_target_information = std::make_shared<AccTargetInformation>();
        // * float32 SF_dstCipvObjLgt        # -200  209.55 CIPV目标纵向距离
        // * uint8 SF_stCipvObjDynPpty       # 0 7          CIPV目标动态属性（0：moving；1：static；2：stop）这里只给 0 1
        // * uint8 SF_stFusnEnvtlObj         # 0 7          传感器融合状态（0：无融合；1：单雷达；2：单摄像头；3：融合；4：预测）定值给3
        // * uint8 SF_stSenRun               # 0 3          传感器工作状态（0：都工作；1：单摄像头工作；2：单雷达工作；3：都不工作）定值给0
        // * float32 SF_vRelCipvObjLgt       # -60 67.5     CIPV目标纵向相对速度
        // * int16 SF_noCipvObjIdn           # -1 254       CIPV目标ID    通过实际ID给出对应数字
        // * float32 SF_aRelCipvObjLgt       # -10 10.47    CIPV目标纵向相对加速度
        // * uint8 SF_bCipvObj               # 0 3          CIPV目标当前时刻存在状态 bool 给1 就行

        // * 判断当前拍障礙物 ID是否相同， 修改 acc_target_information.SF_noCipvObjIdn ，
        static int count = 0;
        //double object_a;
        if(!pre_object_id.empty()){
            if(pre_object_id == now_object_id){
                object_id = count;
            }else{
                count++;
                object_id = count;
            }
            if(count > 253)
                count = 0;
        }

        acc_target_information.sf_nocipvobjidn = object_id ;
        // * 区分CIPV目标动态属性
        if(nearest_obj_vel > 0.5){
            acc_target_information.sf_stcipvobjdynppty = 0;
        }else{
            acc_target_information.sf_stcipvobjdynppty = 1;
        }
        // * 将障碍物绝对速度转换为相对速度
        acc_target_information.sf_vrelcipvobjlgt = nearest_obj_vel -  current_velocity_ptr_->twist.twist.linear.x ;
        // * 判定之后计算相对加速度，认为当前相差 10Hz，对于检定的障碍物求加速度，对于改变的障碍物加速度输出为0
        if(object_id >= 0 && !pre_object_id.empty() && pre_object_id == now_object_id){
            // std::cout<<" ================================================================"<<std::endl;
            // std::cout<<" pre_object_velocity "<<pre_object_velocity<<std::endl;
            // std::cout<<" now_object_velocity "<<  acc_target_information.sf_vrelcipvobjlgt<<std::endl;
            // std::cout<<" deta_object_velocity "<< pre_object_velocity - acc_target_information.sf_vrelcipvobjlgt<<std::endl;
            // std::cout<<" deta time "<<now_objects_detected_time - pre_objects_detected_time <<std::endl;
            // std::cout<<" now_object_acc "<< -(pre_object_velocity - acc_target_information.sf_vrelcipvobjlgt)/(now_objects_detected_time - pre_objects_detected_time + 1e-4)<<std::endl;
            // std::cout<<" ================================================================"<<std::endl;
            if(now_objects_detected_time - pre_objects_detected_time > 0.05)
            {
                // * 计算障碍物加速度 object_a 相对加速度 sf_arelcipvobjlgt
                object_a = (nearest_obj_vel - pre_object_map_velocity) / (now_objects_detected_time - pre_objects_detected_time + 1e-4) ;
                acc_target_information.sf_arelcipvobjlgt = -(pre_object_velocity - acc_target_information.sf_vrelcipvobjlgt)/(now_objects_detected_time - pre_objects_detected_time + 1e-4) ;
                // 对于acc 进行限制
                if(acc_target_information.sf_arelcipvobjlgt > 20){
                    acc_target_information.sf_arelcipvobjlgt = 20.0;
                }
                if(acc_target_information.sf_arelcipvobjlgt < -20){
                    acc_target_information.sf_arelcipvobjlgt = -20.0;
                }
                // 加权计算，直接给到 0.6  0.4
                acc_target_information.sf_arelcipvobjlgt = 0.6 * acc_target_information.sf_arelcipvobjlgt + 0.4 * pre_object_acc;
                object_a = 0.6 * boost::algorithm::clamp(object_a, -8.0, 5.0) + 0.4 * pre_object_a;

            }else{
                // 使用上一拍的加速度
                acc_target_information.sf_arelcipvobjlgt = pre_object_acc;
                object_a = pre_object_a;
            }
        
        }else{
            acc_target_information.sf_arelcipvobjlgt = 0.0;
        }

        // * 在这里计算cutin 的加速度
        // double cutin_a = -10;
        double map_a = 0;
        double delta_vel = nearest_obj_vel - current_velocity_ptr_->twist.twist.linear.x;
        // * map 表
        if(delta_vel <-1){
            map_a = delta_vel * 0.29 - 1.12;
        }else if(delta_vel < 0){
            map_a = delta_vel * 0.6 - 0.8;
        }else if(delta_vel < 1){
            map_a = delta_vel * 0.8 - 0.8;
        }else{
            map_a = 0;
        }
        // std::cout<<" ******** map_a ******** "<< map_a << std::endl;
        // std::cout<<" ******** delta_vel ******** "<< delta_vel << std::endl;
        static double cutin_start_time = 17.0;// * 修改初始化，不能小于15
        // std::cout<<" ******** object_id ******** "<< object_id << std::endl;
        // std::cout<<" ******** pre_object_id ******** "<< pre_object_id << std::endl;
        // std::cout<<" ******** now_object_id ******** "<< now_object_id << std::endl;
        // TODO 修改这里的条件，之前认为 pre_object_id.empty() 就不行，但实际上应该是存在对于没有跟车情况下的cutin，这里直接去除empty试一下
        // if(object_id >= 0 && !pre_object_id.empty() && pre_object_id != now_object_id){
        // * 1107 需要增加障碍物相对距离的滤波，在这里增加障碍物跳变的标志位，如果为 true ， 则重置
        bool reset_velocity = false;
        if(object_id >= 0 && pre_object_id != now_object_id){ //* 包含跟车插入 和 初始插入
            cutin_start_time = now_objects_detected_time;
            reset_velocity = true;
        }
        auto cutin_keep_time = now_objects_detected_time - cutin_start_time;
        // std::cout<<" ******** cutin_keep_time ******** "<< cutin_keep_time << std::endl;
        // std::cout<<" ******** now_objects_detected_time ******** "<< now_objects_detected_time << std::endl;
        // std::cout<<" ******** cutin_start_time ******** "<< cutin_start_time << std::endl;
        bool doCutin = false;
        // * 增加对于障碍物位置变化的判定
        if(cutin_keep_time < 15.0){
            // std::cout<<" *********** Now into cutin , please check it ~~  cutin_keep_time is => "<<cutin_keep_time<<" cutin_a is => "<<map_a <<std::endl;
            doCutin = true;
        }

        // TODO 在这里增加motion velocity smoother的最大速度的限制参数， 做为 fev的速度限制
        // * add 障碍物加速度 object_a
        double col_point_distance;
        // * 输出相对距离
        double dist_x = planner_data.nearest_collision_point.x - planner_data.current_pose.position.x;
        double dist_y = planner_data.nearest_collision_point.y - planner_data.current_pose.position.y;
        // col_point_distance = std::sqrt(dist_x*dist_x + dist_y*dist_y) - now_object_shape_x - 0.535 - 1.475;
        // col_point_distance = std::sqrt(dist_x*dist_x + dist_y*dist_y) - 7.0 - 0.535 - 1.475; // 1214 now assert now_object_shape_x is 14 @why
        col_point_distance = std::sqrt(dist_x*dist_x + dist_y*dist_y) ; // 1214 now assert now_object_shape_x is 14 @why  TODO 这里需要变更，根据实际矿车和感知的结果，之前改成这样是因为感知的shape一直在跳

        acc_controller_->insertAdaptiveCruiseVelocityUseObstacleOnly(
            decimate_trajectory, planner_data.decimate_trajectory_collision_index,
            planner_data.current_pose, current_velocity_ptr_,
            planner_data.stop_require, &output, nearest_obj_vel, nearest_obj_yaw, col_point_distance,
            object_a, map_a, doCutin, reset_velocity, external_velocity_limit_);

        if (planner_data.stop_require) {
            last_detect_time_collision_point_ = trajectory_header.stamp;
        }

        acc_target_information.sf_dstcipvobjlgt = col_point_distance;
        // * 输出定值
        acc_target_information.sf_stfusnenvtlobj = 3;
        acc_target_information.sf_stsenrun = 0 ;
        acc_target_information.sf_bcipvobj = 1 ;

        // pub
        // pub_AccTargetInformation_->publish(*acc_target_information);
        // * 更新历史信息
        pre_object_acc = acc_target_information.sf_arelcipvobjlgt;
        pre_object_velocity = acc_target_information.sf_vrelcipvobjlgt;
        pre_object_map_velocity = nearest_obj_vel;// * 上拍障碍物绝对速度
        pre_objects_detected_time = now_objects_detected_time;// 更新上一拍的时间戳
        pre_object_id = now_object_id;
        // break;
    }

    if(planner_data.found_collision_points == false) {
        dumping_stopped_due_to_encountering_debris_ = false;
        // TODO 0714 在这里增加相关参数 此处对于空的障碍物进行发布
        // auto acc_target_information = std::make_shared<AccTargetInformation>();
        // * float32 SF_dstCipvObjLgt        # -200  209.55  CIPV目标纵向距离
        // * uint8 SF_stCipvObjDynPpty       # 0 7          CIPV目标动态属性（0：moving；1：static；2：stop）这里只给 0 1
        // * uint8 SF_stFusnEnvtlObj         # 0 7          传感器融合状态（0：无融合；1：单雷达；2：单摄像头；3：融合；4：预测）定值给3
        // * uint8 SF_stSenRun               # 0 3          传感器工作状态（0：都工作；1：单摄像头工作；2：单雷达工作；3：都不工作）定值给0
        // * float32 SF_vRelCipvObjLgt       # -60 67.5     CIPV目标纵向相对速度
        // * int16 SF_noCipvObjIdn           # -1 254       CIPV目标ID      通过实际ID给出对应数字
        // * float32 SF_aRelCipvObjLgt       # -10 10.47    CIPV目标纵向相对加速度
        // * uint8 SF_bCipvObj               # 0 3          CIPV目标当前时刻存在状态 bool 给1 就行
        // acc_target_information.sf_dstcipvobjlgt = ;
        // acc_target_information.sf_stcipvobjdynppty = ;
        // acc_target_information.sf_stfusnenvtlobj = ;
        // acc_target_information.sf_stsenrun = ;
        // acc_target_information.sf_vrelcipvobjlgt = ;
        acc_target_information.sf_nocipvobjidn = -1;
        // acc_target_information.sf_arelcipvobjlgt = ;
        acc_target_information.sf_bcipvobj = 0;
        // pub_AccTargetInformation_->publish(*acc_target_information);
        // * 车目标清零信息
        pre_object_velocity = 0;
        pre_object_acc = 0; // 相对加速度
        pre_object_a = 0;   // 障碍物加速度 
        pre_objects_detected_time = 0.0;

        // * why pub qingzhi msgs
        // * uint8 label;
        // *      uint8 UNKOWN = 0;
        // *      uint8 CAR = 1;
        // *      uint8 TRUCK = 2;
        // *      uint8 BUS = 3;
        // *      uint8 TRAILER = 4;
        // *      uint8 MOTORCYCLE = 5;
        // *      uint8 BICYCLE = 6;
        // *      uint8 PEDESTRIAN = 7;    
        // * double perception_info_obj_x; // 目标纵向距离
        // * double perception_info_obj_y; // 目标横向距离
        // * double perception_info_obj_vx; // 目标纵向速度
        // * double perception_info_obj_vy; // 目标横向速度
        // * int perception_info_obj_means_flag; // 目标状态描述 0 无目标 1 预测 2 稳定跟踪
        // * int perception_info_obj_move_flag; // 目标移动状态 0 静止 1 移动

        auto aeb_information = std::make_shared<AebInformation>();
        aeb_information->label = 0;
        aeb_information->perception_info_obj_x = 0.0;
        aeb_information->perception_info_obj_y = 0.0;
        aeb_information->perception_info_obj_vx = 0.0;
        aeb_information->perception_info_obj_vy = 0.0;
        aeb_information->perception_info_obj_means_flag = 0;
        aeb_information->perception_info_obj_move_flag = 0;

        m_aeb_Information_pubProvider->sendEvent(aeb_information.get());
    }
}

void Obstacle_stop_planner::raiseLowerOfDumpbed(
  const double lift_position_distance, TrajectoryPoints &output)
{
    if (output.size() < 2){
        ErrorLog("lift error: output.size is %zu", output.size());
        return;
    }

    ACRT::geometry_msgs::msg::PoseStamped pose_stamped;
    auto [stop_idx, residual] = findInsertionIndex(output, lift_position_distance);
    pose_stamped.pose = insertPointAndSetVelocity(stop_idx, residual, output);
    pose_stamped.header.stamp = getTimeStampNow(); 
    pose_stamped.header.frame_id = "map";
    m_stop_point_pubProvider->sendEvent(&pose_stamped);
}

void Obstacle_stop_planner::insertVelocity(
  TrajectoryPoints & output, PlannerData & planner_data, const Header & trajectory_header,
  const VehicleInfo & vehicle_info, const double current_acc, const double current_vel,
  const StopParam & stop_param)
{
    const auto & base_link2front = vehicle_info.max_longitudinal_offset_m;
    const auto no_hunting_collision_point = getSecFromDuration(getDuration(trajectory_header.stamp, last_detect_time_collision_point_))
                                            > node_param_.hunting_threshold;
    
    // std::cout<< " planner_data.stop_require "<<planner_data.stop_require <<std::endl;
    if (planner_data.stop_require) {
        // insert stop point
        const auto traj_end_idx = output.size() - 1;
        const auto idx = planner_data.decimate_trajectory_index_map.at(
                        planner_data.decimate_trajectory_collision_index) +
                        planner_data.trajectory_trim_index;
        if(stop_param_.is_showing_debug_info_)
        {
            InfoLog("traj_end_idx: %zu, idx: %zu", traj_end_idx, idx);
        }
        const auto index_with_dist_remain_old = findNearestFrontIndex(std::min(idx, traj_end_idx), output,
                                                createPoint(planner_data.nearest_collision_point.x,
                                                            planner_data.nearest_collision_point.y, 0));
        // std::cout << "collision_point.x " << planner_data.nearest_collision_point.x
        //           << ", collision_point.y " << planner_data.nearest_collision_point.y << std::endl;
        const boost::optional<std::pair<size_t, double>> index_with_dist_remain = std::make_pair(std::min(idx, traj_end_idx), 0.0);
        if (stop_param_.is_showing_debug_info_)
        {
            InfoLog("obstacle stop planner :: dist_baselink_to_obstacle calcSignedArcLength index_with_dist_remain_old: first=%zu, second=%.2f",
                index_with_dist_remain_old.get().first, index_with_dist_remain_old.get().second);
            InfoLog("obstacle stop planner :: dist_baselink_to_obstacle calcSignedArcLength index_with_dist_remain: first=%zu, second=%.2f",
                index_with_dist_remain.get().first, index_with_dist_remain.get().second);
            InfoLog("@@ planner_data.decimate index=%zu, trim_index=%zu, idx=%zu",
                planner_data.decimate_trajectory_collision_index, planner_data.trajectory_trim_index, idx);
        }

        if (index_with_dist_remain) {
            const auto vehicle_idx = std::min(planner_data.trajectory_trim_index, traj_end_idx);
            const auto dist_baselink_to_obstacle =
                calcSignedArcLength(output, vehicle_idx, index_with_dist_remain.get().first);
            
            if (stop_param_.is_showing_debug_info_) {
                InfoLog("insertVelocity | dist_to_obstacle: %.2f | vehicle_idx: %zu | index_remain_first: %zu",
                    dist_baselink_to_obstacle, vehicle_idx, index_with_dist_remain.get().first);
            }

            debug_ptr_->setDebugValues(DebugValues::TYPE::COLLISION_OBSTACLE_DISTANCE,
                dist_baselink_to_obstacle + index_with_dist_remain.get().second - base_link2front);

            const int64_t lanelet_id = getCurrentLaneletId();
            // std::cout << "lanelet_id: " << lanelet_id << std::endl;
            const uint8_t obstacle_label = planner_data.obstacle_label;
            // std::cout << "obstacle_label: " << static_cast<int>(obstacle_label) << std::endl;

            StopPoint stop_point;
            if ( //特定障碍物停车逻辑
                stop_param.if_use_backward_stop_distance && 
                obstacle_label == stop_param.backward_obstacle_label && lanelet_id == -1){
                    stop_point = searchBackwardInsertPoint(
                        index_with_dist_remain.get().first, output, index_with_dist_remain.get().second,
                        stop_param, planner_data, vehicle_info,true);
            } else { //前后向正常停障碍物停车逻辑
                stop_point = searchInsertPoint(index_with_dist_remain.get().first, output, 
                                    index_with_dist_remain.get().second, stop_param);
            }
            // const auto stop_point = searchInsertPoint(index_with_dist_remain.get().first, 
            //                         output, index_with_dist_remain.get().second, stop_param);

            const auto & ego_pose = planner_data.current_pose;
            const size_t ego_seg_idx = findFirstNearestIndexWithSoftConstraints(output, ego_pose,
                                    node_param_.ego_nearest_dist_threshold, node_param_.ego_nearest_yaw_threshold);

            const double stop_point_distance = [&]() {
                if (output.size() < 2) {
                    return 0.0;
                }

                size_t stop_seg_idx = 0;
                if(stop_param_.is_showing_debug_info_){
                    InfoLog("insertVelocity | output.size(): %zu | stop_point.index: %zu",
                        output.size(), stop_point.index);
                }
                const double lon_offset = calcLongitudinalOffsetToSegment(output, stop_point.index, getPoint(stop_point.point));
                if (lon_offset < 0) {
                    stop_seg_idx = std::max(static_cast<size_t>(0), stop_point.index - 1);
                } else {
                    stop_seg_idx = std::min(output.size() - 2, stop_point.index);
                }

                return calcSignedArcLength(output, ego_pose.position, ego_seg_idx, getPoint(stop_point.point), stop_seg_idx);
            }();
            const auto is_stopped = current_vel < 0.01;
            if(stop_param_.is_showing_debug_info_)
            {
                InfoLog("insertVelocity | stop_distance: %.2f", stop_point_distance);
            }
            const auto & ego_pos = planner_data.current_pose.position;
            if (stop_point_distance < stop_param_.hold_stop_margin_distance && is_stopped) {
                const auto ego_pos_on_path = calcLongitudinalOffsetPose(output, ego_pos, 0.0);

                if (ego_pos_on_path) {
                    StopPoint current_stop_pos{};
                    current_stop_pos.index = findFirstNearestSegmentIndexWithSoftConstraints(
                        output, ego_pose, node_param_.ego_nearest_dist_threshold,
                        node_param_.ego_nearest_yaw_threshold);
                    current_stop_pos.point.pose = ego_pos_on_path.get();

                    insertStopPoint(current_stop_pos, output, planner_data.stop_reason_diag);
                    latest_stop_point_ = current_stop_pos;

                    debug_ptr_->pushPose(getPose(stop_point.point), PoseType::TargetStop);
                    debug_ptr_->pushPose(getPose(current_stop_pos.point), PoseType::Stop);
                }

            } else {
                // std::cout << "stop_point.index: " << stop_point.index << std::endl;
                insertStopPoint(stop_point, output, planner_data.stop_reason_diag);
                latest_stop_point_ = stop_point;

                debug_ptr_->pushPose(getPose(stop_point.point), PoseType::TargetStop);
                debug_ptr_->pushPose(getPose(stop_point.point), PoseType::Stop);
            }
        }
    } else if (false){
    // else if (!no_hunting_collision_point) {
        InfoLog(" no hunting_collision_point: %d", no_hunting_collision_point);
        if (latest_stop_point_) {
            // update stop point index with the current trajectory
            latest_stop_point_.get().index = findFirstNearestSegmentIndexWithSoftConstraints(
                output, getPose(latest_stop_point_.get().point), node_param_.ego_nearest_dist_threshold,
                node_param_.ego_nearest_yaw_threshold);
            insertStopPoint(latest_stop_point_.get(), output, planner_data.stop_reason_diag);
            debug_ptr_->pushPose(getPose(latest_stop_point_.get().point), PoseType::TargetStop);
            debug_ptr_->pushPose(getPose(latest_stop_point_.get().point), PoseType::Stop);
        }
    }

    const auto no_hunting_slowdown_point = getSecFromDuration(getDuration(trajectory_header.stamp, last_detect_time_slowdown_point_))
                                            > node_param_.hunting_threshold;

    if (planner_data.slow_down_require) {
        // insert slow down point
        const auto traj_end_idx = output.size() - 1;
        const auto idx = planner_data.decimate_trajectory_index_map.at(planner_data.decimate_trajectory_slow_down_index);
        const auto index_with_dist_remain = findNearestFrontIndex(std::min(idx, traj_end_idx), output,
                                            createPoint(planner_data.nearest_slow_down_point.x,
                                                        planner_data.nearest_slow_down_point.y, 0));

        if (index_with_dist_remain) {
            const auto vehicle_idx = std::min(planner_data.trajectory_trim_index, traj_end_idx);
            const auto dist_baselink_to_obstacle =
                calcSignedArcLength(output, vehicle_idx, index_with_dist_remain.get().first);

            debug_ptr_->setDebugValues(DebugValues::TYPE::SLOWDOWN_OBSTACLE_DISTANCE,
                dist_baselink_to_obstacle + index_with_dist_remain.get().second - base_link2front);
            const auto slow_down_section = createSlowDownSection(
                index_with_dist_remain.get().first, output, planner_data.lateral_deviation,
                index_with_dist_remain.get().second, dist_baselink_to_obstacle, vehicle_info, current_acc,
                current_vel);

            if ((!latest_slow_down_section_ &&
                dist_baselink_to_obstacle + index_with_dist_remain.get().second <
                vehicle_info.max_longitudinal_offset_m) ||
                !no_hunting_slowdown_point) {
                latest_slow_down_section_ = slow_down_section;
            }

            insertSlowDownSection(slow_down_section, output);
        }
    } else if (!no_hunting_slowdown_point) {
        if (latest_slow_down_section_) {
            insertSlowDownSection(latest_slow_down_section_.get(), output);
        }
    }

    if (node_param_.enable_slow_down && latest_slow_down_section_) {
        // check whether ego is in slow down section or not
        const auto & p_start = latest_slow_down_section_.get().start_point.pose.position;
        const auto & p_end = latest_slow_down_section_.get().end_point.pose.position;
        const auto reach_slow_down_start_point = isInFrontOfTargetPoint(planner_data.current_pose, p_start);
        const auto reach_slow_down_end_point = isInFrontOfTargetPoint(planner_data.current_pose, p_end);
        const auto is_in_slow_down_section = reach_slow_down_start_point && !reach_slow_down_end_point;
        const auto index_with_dist_remain = findNearestFrontIndex(0, output, p_end);

        if (is_in_slow_down_section && index_with_dist_remain) {
            const auto end_insert_point_with_idx = getBackwardInsertPointFromBasePoint(
                index_with_dist_remain.get().first, output, -index_with_dist_remain.get().second);

            const auto slow_down_velocity = slow_down_param_.min_slow_down_velocity +
                (slow_down_param_.max_slow_down_velocity - slow_down_param_.min_slow_down_velocity) *
                std::max(planner_data.lateral_deviation - vehicle_info.vehicle_width_m / 2, 0.0) /
                slow_down_param_.lateral_margin;

            const auto target_velocity = slow_down_param_.consider_constraints
                                            ? slow_down_param_.slow_down_velocity
                                            : slow_down_velocity;

            SlowDownSection slow_down_section{};
            slow_down_section.slow_down_start_idx = 0;
            slow_down_section.start_point = output.front();
            slow_down_section.slow_down_end_idx = end_insert_point_with_idx.get().first;
            slow_down_section.end_point = end_insert_point_with_idx.get().second;
            slow_down_section.velocity =
                set_velocity_limit_ ? std::numeric_limits<double>::max() : target_velocity;

            insertSlowDownSection(slow_down_section, output);
        } else if (no_hunting_slowdown_point) {
            latest_slow_down_section_ = {};
        }
    }

    if (output.size() >= 2) {
        for (size_t i = 0; i < output.size() - 2; ++i) {
            const auto & p_base = output.at(i).pose;
            const auto & p_target = output.at(i + 1).pose;
            const auto & p_next = output.at(i + 2).pose;
            if (!checkValidIndex(p_base, p_next, p_target)) {
                ErrorLog("detect bad index");
            }
        }
    }
    m_stop_reason_pubProvider->sendEvent(&planner_data.stop_reason_diag);
}

StopPoint Obstacle_stop_planner::searchInsertPoint(
  const int idx, const TrajectoryPoints & base_trajectory, const double dist_remain,
  const StopParam & stop_param)
{
    // std::cout << "max_margin " << (is_driving_backward ? stop_param.backward_max_longitudinal_margin
    //     : stop_param.max_longitudinal_margin) << "min_margin " << (is_driving_backward ? 
    //     stop_param.backward_min_longitudinal_margin : stop_param.min_longitudinal_margin) << std::endl;
    InfoLogThrottle(60000, "前后向正常停障碍物停车逻辑");
    const auto max_dist_stop_point =
        createTargetPoint(idx, is_driving_backward ? stop_param.backward_max_longitudinal_margin
                        : stop_param.max_longitudinal_margin, base_trajectory, dist_remain);
    const auto min_dist_stop_point =
        createTargetPoint(idx, is_driving_backward ? stop_param.backward_min_longitudinal_margin
                        : stop_param.min_longitudinal_margin, base_trajectory, dist_remain);
   
    // std::cout << "max_dist_stop_point.index " << max_dist_stop_point.index
    //  << " min_dist_stop_point.index " << min_dist_stop_point.index << std::endl;

    // check if stop point is already inserted by behavior planner
    bool is_inserted_already_stop_point = false;
    const double epsilon = 1e-3;
    for (int j = max_dist_stop_point.index - 1; j < static_cast<int>(idx); ++j) {
        if (std::abs(base_trajectory.at(std::max(j, 0)).longitudinal_velocity_mps) < epsilon) {
            is_inserted_already_stop_point = true;
            // std::cout << "stop point is already inserted by behavior planner " << std::endl;
            break;
        }
    }

    // insert stop point
    StopPoint stop_point{};
    stop_point.index = !is_inserted_already_stop_point ? 
                        max_dist_stop_point.index : min_dist_stop_point.index;
    // std::cout << "stop_point.index " << stop_point.index << std::endl;
    stop_point.point = !is_inserted_already_stop_point ? 
                        max_dist_stop_point.point : min_dist_stop_point.point;
    return stop_point;
}

StopPoint Obstacle_stop_planner::searchBackwardInsertPoint( // 排土墙停车逻辑
    const int idx, const TrajectoryPoints & base_trajectory, const double dist_remain,
    const StopParam & stop_param, const PlannerData & planner_data,
    const vehicle_info_util::VehicleInfo & vehicle_info, const bool is_rear_search)
{
    double min_dist = planner_data.min_collision_distance;
    double dist = 
        motion_planning::is_first_idx ? vehicle_info.max_longitudinal_offset_m
                                     : stop_param.step_length;
    double bia_dist = abs(vehicle_info.rear_overhang_m) - min_dist + dist;
    double truck_dist = abs(vehicle_info.rear_overhang_m) - stop_param.wheel_radius;
    // std::cout << "bia_dist: " << bia_dist << std::endl;
    // std::cout << "min_dist: " << min_dist << std::endl;
    // std::cout << "dist: " << dist << std::endl;
    // std::cout << "rear_overhang_m: " << vehicle_info.rear_overhang_m << std::endl;
    // std::cout << "step_length: " << stop_param.step_length << std::endl;
    // std::cout << "is_first_idx: " << motion_planning::is_first_idx << std::endl;
    // std::cout << "max_longitudinal_offset_m: " << vehicle_info.max_longitudinal_offset_m << std::endl;
    // std::cout << "stop_param.safety_margin: " << stop_param.safety_margin << std::endl;
    // std::cout << "stop_param.wheel_radius: " << stop_param.wheel_radius << std::endl;

    StopPoint dist_stop_point;
    if (is_rear_search && is_driving_backward) {  // 根据不同障碍物标签采用不同停障距离
        InfoLogThrottle(60000, "挡墙停障中");
        dist_stop_point = 
            createTargetPoint(idx, stop_param.dist_poil_bank_wall - bia_dist - stop_param.safety_margin + truck_dist, base_trajectory, dist_remain, true);
    }
    // else if(!is_driving_backward && planner_data.pre_min_collision_distance < 0) {
    //     InfoLog("挡墙停障起步中.");
    //     StopPoint stop_point{};
    //     stop_point.index = insert_point_with_idx.get().first;
    //     stop_point.point = insert_point_with_idx.get().second;
    //     dist_stop_point.index = base_trajectory.size() - 2;
    //     dist_stop_point.point = base_trajectory.at(base_trajectory.size() - 2);
    //     dist_stop_point = base_trajectory.back();
    //     dist_stop_point.point = base_trajectory.back();
    // }
    else {
        InfoLogThrottle(60000, "其他情况挡墙停障");

        dist_stop_point = 
            createTargetPoint(idx, is_driving_backward ? stop_param.backward_max_longitudinal_margin : stop_param.max_longitudinal_margin, base_trajectory, dist_remain);
    }
    
    // std::cout << "dist_stop_point.index: " << dist_stop_point.index << std::endl;
    
    // insert stop point
    StopPoint stop_point{};
    stop_point.index = dist_stop_point.index;
    stop_point.point = dist_stop_point.point;
    return stop_point;
}

StopPoint Obstacle_stop_planner::createTargetPoint(
  const int idx, const double margin, const TrajectoryPoints & base_trajectory,
  const double dist_remain, const bool is_rear_search)
{
    // const auto update_margin_from_vehicle = margin - dist_remain;
    const auto update_margin_from_vehicle = abs(margin - dist_remain);
    // std::cout << "margin: " << margin << std::endl;
    // std::cout << "dist_remain: " << dist_remain << std::endl;
    // std::cout << "update_margin_from_vehicle: " << update_margin_from_vehicle << std::endl;
    // std::cout << "is_rear_search: " << is_rear_search << std::endl;

    // const auto insert_point_with_idx =
    //     getBackwardInsertPointFromBasePoint(idx, base_trajectory, update_margin_from_vehicle);

    const auto insert_point_with_idx = is_rear_search 
        ? getForwardInsertPointFromBasePoint(idx, base_trajectory, update_margin_from_vehicle)
        : getBackwardInsertPointFromBasePoint(idx, base_trajectory, update_margin_from_vehicle);

    if (!insert_point_with_idx) {
        // TODO(Satoshi Ota)
        return StopPoint{};
    }

    StopPoint stop_point{};
    stop_point.index = insert_point_with_idx.get().first;
    stop_point.point = insert_point_with_idx.get().second;

    return stop_point;
}

SlowDownSection Obstacle_stop_planner::createSlowDownSection(
  const int idx, const TrajectoryPoints & base_trajectory, const double lateral_deviation,
  const double dist_remain, const double dist_baselink_to_obstacle,
  const VehicleInfo & vehicle_info, const double current_acc, const double current_vel)
{
    if (slow_down_param_.consider_constraints) {
        const auto margin_with_vel = calcFeasibleMarginAndVelocity(
            slow_down_param_, dist_baselink_to_obstacle + dist_remain, current_vel, current_acc);

        const auto relax_target_vel = margin_with_vel == boost::none;
        if (relax_target_vel && !set_velocity_limit_) {
            setExternalVelocityLimit();
        }

        const auto no_need_velocity_limit = dist_baselink_to_obstacle + dist_remain > 
                                            slow_down_param_.longitudinal_forward_margin;
        if (set_velocity_limit_ && no_need_velocity_limit) {
            resetExternalVelocityLimit(current_acc, current_vel);
        }

        const auto use_velocity_limit = relax_target_vel || set_velocity_limit_;

        const auto update_forward_margin_from_vehicle = use_velocity_limit ? 
                                                        slow_down_param_.min_longitudinal_forward_margin - dist_remain
                                                        : margin_with_vel.get().first - dist_remain;
        const auto update_backward_margin_from_vehicle = slow_down_param_.longitudinal_backward_margin + dist_remain;

        const auto velocity = use_velocity_limit ? 
                              std::numeric_limits<double>::max() : margin_with_vel.get().second;

        return createSlowDownSectionFromMargin(idx, base_trajectory, update_forward_margin_from_vehicle, 
                                                update_backward_margin_from_vehicle, velocity);
    } else {
        const auto update_forward_margin_from_vehicle = slow_down_param_.longitudinal_forward_margin - dist_remain;
        
        const auto update_backward_margin_from_vehicle = slow_down_param_.longitudinal_backward_margin + dist_remain;
    
        const auto velocity = slow_down_param_.min_slow_down_velocity +
        (slow_down_param_.max_slow_down_velocity - slow_down_param_.min_slow_down_velocity) *
            std::max(lateral_deviation - vehicle_info.vehicle_width_m / 2, 0.0) /
            slow_down_param_.lateral_margin;

        return createSlowDownSectionFromMargin(idx, base_trajectory, update_forward_margin_from_vehicle, 
                                                update_backward_margin_from_vehicle, velocity);
    }

    return SlowDownSection{};
}

SlowDownSection Obstacle_stop_planner::createSlowDownSectionFromMargin(
  const int idx, const TrajectoryPoints & base_trajectory, const double forward_margin,
  const double backward_margin, const double velocity)
{
    // calc slow down start point
    const auto start_insert_point_with_idx =
        getBackwardInsertPointFromBasePoint(idx, base_trajectory, forward_margin);
    // calc slow down end point
    const auto end_insert_point_with_idx =
        getForwardInsertPointFromBasePoint(idx, base_trajectory, backward_margin);

    if (!start_insert_point_with_idx || !end_insert_point_with_idx) {
        // TODO(Satoshi Ota)
        return SlowDownSection{};
    }

    SlowDownSection slow_down_section{};
    slow_down_section.slow_down_start_idx = start_insert_point_with_idx.get().first;
    slow_down_section.start_point = start_insert_point_with_idx.get().second;
    slow_down_section.slow_down_end_idx = end_insert_point_with_idx.get().first;
    slow_down_section.end_point = end_insert_point_with_idx.get().second;
    slow_down_section.velocity = velocity;

    return slow_down_section;
}

void Obstacle_stop_planner::insertSlowDownSection(
  const SlowDownSection & slow_down_section, TrajectoryPoints & output)
{
    const auto traj_end_idx = output.size() - 1;
    const auto & start_idx = slow_down_section.slow_down_start_idx;
    const auto & end_idx = slow_down_section.slow_down_end_idx;

    const auto p_base_start = output.at(start_idx);
    const auto p_next_start = output.at(std::min(start_idx + 1, traj_end_idx));
    const auto & p_insert_start = slow_down_section.start_point;

    const auto p_base_end = output.at(end_idx);
    const auto p_next_end = output.at(std::min(end_idx + 1, traj_end_idx));
    const auto & p_insert_end = slow_down_section.end_point;

    constexpr double min_dist = 1e-3;

    const auto is_valid_index_start =
        checkValidIndex(p_base_start.pose, p_next_start.pose, p_insert_start.pose);
    const auto is_start_p_base_and_p_insert_overlap =
        calcDistance2d(p_base_start, p_insert_start) < min_dist;
    const auto is_start_p_next_and_p_insert_overlap =
        calcDistance2d(p_next_start, p_insert_start) < min_dist;

    auto update_start_idx = start_idx;
    auto update_end_idx = end_idx;

    if (!is_start_p_base_and_p_insert_overlap && !is_start_p_next_and_p_insert_overlap &&
        is_valid_index_start) {
        // insert: start_idx and end_idx are shifted by one
        output.insert(output.begin() + start_idx + 1, p_insert_start);
        update_start_idx = std::min(update_start_idx + 1, traj_end_idx);
        update_end_idx = std::min(update_end_idx + 1, traj_end_idx);
    } else if (is_start_p_next_and_p_insert_overlap) {
        // not insert: p_insert is merged into p_next
        update_start_idx = std::min(update_start_idx + 1, traj_end_idx);
    }

    const auto is_end_p_base_and_p_insert_overlap =
        calcDistance2d(p_base_end, p_insert_end) < min_dist;
    const auto is_end_p_next_and_p_insert_overlap =
        calcDistance2d(p_next_end, p_insert_end) < min_dist;
    const auto is_valid_index_end =
        checkValidIndex(p_base_end.pose, p_next_end.pose, p_insert_end.pose);

    if (!is_end_p_base_and_p_insert_overlap && !is_end_p_next_and_p_insert_overlap &&
        is_valid_index_end) {
        // insert: end_idx is shifted by one
        output.insert(output.begin() + update_end_idx + 1, p_insert_end);
        update_end_idx = std::min(update_end_idx + 1, traj_end_idx);
    } else if (is_end_p_next_and_p_insert_overlap) {
        // not insert: p_insert is merged into p_next
        update_end_idx = std::min(update_end_idx + 1, traj_end_idx);
    }

    for (size_t i = update_start_idx; i <= update_end_idx; ++i) {
        output.at(i).longitudinal_velocity_mps = std::min(
        slow_down_section.velocity, static_cast<double>(output.at(i).longitudinal_velocity_mps));
    }

    debug_ptr_->pushPose(p_base_start.pose, PoseType::SlowDownStart);
    debug_ptr_->pushPose(p_base_end.pose, PoseType::SlowDownEnd);
}

TrajectoryPoints Obstacle_stop_planner::trimTrajectoryWithIndexFromSelfPose(
  const TrajectoryPoints & input, const Pose & self_pose, size_t & index)
{
    TrajectoryPoints output{};

    const size_t min_distance_index = findFirstNearestIndexWithSoftConstraints(
        input, self_pose, node_param_.ego_nearest_dist_threshold,
        node_param_.ego_nearest_yaw_threshold);
    if (stop_param_.is_showing_debug_info_) {
        InfoLog(" node_param_.ego_nearest_dist_threshold=%.2f, node_param_.ego_nearest_yaw_threshold=%.2f",
                node_param_.ego_nearest_dist_threshold, node_param_.ego_nearest_yaw_threshold);
    }

    for (size_t i = min_distance_index; i < input.size(); ++i) {
        output.push_back(input.at(i));
    }
    index = min_distance_index;

    return output;
}

bool Obstacle_stop_planner::searchPointcloudNearTrajectory(
  const TrajectoryPoints & trajectory, const PointCloud2::ConstSharedPtr & input_points_ptr,
  PointCloud::Ptr output_points_ptr, const Header & trajectory_header,
  const VehicleInfo & vehicle_info, const StopParam & stop_param)
{
    // transform pointcloud
    // trajectory_header来自/planning/scenario_planning/scenario_selector/trajectory，frame id 为 map
    // input_points_ptr来自/perception/obstacle_segmentation/pointcloud，frame id 为 base_link
    // 下方代码即获取baselink转换到map坐标系下的坐标变换，基於input_points_ptr->header.stamp，超时时间为0.5s
    TransformStamped transform_stamped = *(tf_listener_->getTransformFromBaselinkToGlobal(input_points_ptr->header.stamp, 0.5));

    PointCloud2 transformed_points{};
    const Eigen::Matrix4f affine_matrix =
        tf2::transformToEigen(transform_stamped.transform).matrix().cast<float>();
    acrt::pcl_ros::transformPointCloud(affine_matrix, *input_points_ptr, transformed_points);
    PointCloud::Ptr transformed_points_ptr(new PointCloud);
    pcl::fromROSMsg(transformed_points, *transformed_points_ptr);

    output_points_ptr->header = transformed_points_ptr->header;

    // search obstacle candidate pointcloud to reduce calculation cost
    const double search_radius = node_param_.enable_slow_down ? 
                                    slow_down_param_.slow_down_search_radius
                                    : stop_param.stop_search_radius;
    const double squared_radius = search_radius * search_radius;
    std::vector<AC_ROS::geometry_msgs::msg::Point> center_points;
    center_points.reserve(trajectory.size());
    for (const auto & trajectory_point : trajectory)
        center_points.push_back(getVehicleCenterFromBase(trajectory_point.pose, vehicle_info).position);
    for (const auto & point : transformed_points_ptr->points) {
        for (const auto & center_point : center_points) {
            const double x = center_point.x - point.x;
            const double y = center_point.y - point.y;
            const double squared_distance = x * x + y * y;
            if (squared_distance < squared_radius) {
                output_points_ptr->points.push_back(point);
                break;
            }
        }
    }
    return true;
}

void Obstacle_stop_planner::setExternalVelocityLimit()
{
    const auto & p = slow_down_param_;
    auto slow_down_limit_vel = std::make_shared<VelocityLimit>();
    slow_down_limit_vel->stamp = getTimeStampNow();
    slow_down_limit_vel->max_velocity = p.slow_down_velocity;
    slow_down_limit_vel->constraints.min_acceleration =
        p.slow_down_min_jerk < p.normal_min_jerk ? p.limit_min_acc : p.normal_min_acc;
    slow_down_limit_vel->constraints.max_jerk = std::abs(p.slow_down_min_jerk);
    slow_down_limit_vel->constraints.min_jerk = p.slow_down_min_jerk;
    slow_down_limit_vel->use_constraints = true;
    slow_down_limit_vel->sender = "obstacle_stop_planner";

    m_max_velocity_candidates_pubProvider->sendEvent(slow_down_limit_vel.get());
    set_velocity_limit_ = true;

    DebugLogThrottle(1000,"set velocity limit. jerk:%-6.2f dec:%-6.2f",
            slow_down_limit_vel->constraints.min_jerk, slow_down_limit_vel->constraints.min_acceleration);
}

int64_t Obstacle_stop_planner::getCurrentLaneletId()
{
    std::lock_guard<std::mutex> lock(lanelet_id_mutex_);
    return current_lanelet_ids_.empty() ? -1 : current_lanelet_ids_.front();
}

void Obstacle_stop_planner::resetExternalVelocityLimit(const double current_acc, const double current_vel)
{
    const auto reach_target_vel = current_vel < 
                (slow_down_param_.slow_down_velocity + slow_down_param_.velocity_threshold_decel_complete);
    const auto constant_vel =
        std::abs(current_acc) < slow_down_param_.acceleration_threshold_decel_complete;
    const auto no_undershoot = reach_target_vel && constant_vel;

    if (!no_undershoot) {
        return;
    }

    auto velocity_limit_clear_command = std::make_shared<VelocityLimitClearCommand>();
    velocity_limit_clear_command->stamp = getTimeStampNow();
    velocity_limit_clear_command->command = true;
    velocity_limit_clear_command->sender = "obstacle_stop_planner";

    m_clear_velocity_limit_pubProvider->sendEvent(velocity_limit_clear_command.get());
    set_velocity_limit_ = false;

    DebugLog("reset velocity limit");
}

void Obstacle_stop_planner::publishDebugData(
  const PlannerData & planner_data, const double current_acc, const double current_vel)
{
    debug_ptr_->setDebugValues(DebugValues::TYPE::CURRENT_VEL, current_vel);
    debug_ptr_->setDebugValues(DebugValues::TYPE::CURRENT_ACC, current_acc);
    debug_ptr_->setDebugValues(
        DebugValues::TYPE::FLAG_FIND_SLOW_DOWN_OBSTACLE, planner_data.slow_down_require);
    debug_ptr_->setDebugValues(
        DebugValues::TYPE::FLAG_FIND_COLLISION_OBSTACLE, planner_data.stop_require);
    debug_ptr_->setDebugValues(DebugValues::TYPE::FLAG_EXTERNAL, set_velocity_limit_);

    const auto now_adaptive_cruise =
        !planner_data.stop_require && planner_data.found_collision_points;
    debug_ptr_->setDebugValues(DebugValues::TYPE::FLAG_ADAPTIVE_CRUISE, now_adaptive_cruise);

    debug_ptr_->publish();
}

void Obstacle_stop_planner::declareParameters()
{
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");
    
    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("Obstacle_stop_planner declareParameters, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("Obstacle_stop_planner declareParameters, cs is already");
    }
    else
    {
        WarnLog("Obstacle_stop_planner declareParameters, cs init fail : %d", (int)result);
    }
    
    const auto & i = vehicle_info_;
    #define PARAM_NS "planning__obstacle_stop_planner"
    // Parameters
    {
        auto & p = node_param_;
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "enable_slow_down"});
        p.enable_slow_down = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "max_velocity"});
        p.max_velocity = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "hunting_threshold"});
        p.hunting_threshold = csValue;
        // 未在wch仓库发现该参数，使用其他节点中的参数，等客户确认
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "ego_nearest_dist_threshold"});
        p.ego_nearest_dist_threshold = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "ego_nearest_yaw_threshold"});
        p.ego_nearest_yaw_threshold = csValue;
    }

    {
        auto & p = stop_param_;

        // params for stop position
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_stop_position_backward_max_longitudinal_margin"});
        p.backward_max_longitudinal_margin = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_stop_position_backward_min_longitudinal_margin"});
        p.backward_min_longitudinal_margin = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_stop_position_dist_poil_bank_wall"});
        p.dist_poil_bank_wall = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_stop_position_max_longitudinal_margin"});
        p.max_longitudinal_margin = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_stop_position_min_longitudinal_margin"});
        p.min_longitudinal_margin = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_stop_position_hold_stop_margin_distance"});
        p.hold_stop_margin_distance = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_stop_position_lift_position_distance"});
        p.lift_position_distance = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_stop_position_arrival_check_lift_distance"});
        p.arrival_check_lift_distance = csValue;   
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_stop_position_if_use_backward_stop_distance"});
        p.if_use_backward_stop_distance = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_stop_position_safety_margin"});
        p.safety_margin = csValue;
        
        // params for detection area
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_detection_area_lateral_margin"});
        p.lateral_margin = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_detection_area_extend_distance"});
        p.extend_distance = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_detection_area_step_length"});
        p.step_length = csValue;
        // log
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_debug_is_showing_debug_info_"});
        p.is_showing_debug_info_ = csValue;
        // backward obstacle label
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_debug_backward_obstacle_label"});
        p.backward_obstacle_label = static_cast<int>(csValue);
        // std::cout << "stop_planner_debug_backward_obstacle_label: " << p.backward_obstacle_label << std::endl;
        // apply offset
        p.backward_max_longitudinal_margin += -i.min_longitudinal_offset_m;
        p.backward_min_longitudinal_margin += -i.min_longitudinal_offset_m;
        p.max_longitudinal_margin += i.max_longitudinal_offset_m;
        p.min_longitudinal_margin += i.max_longitudinal_offset_m;
        p.wheel_radius = i.wheel_radius_m;

        p.stop_search_radius =
          p.step_length +
          std::hypot(i.vehicle_width_m / 2.0 + p.lateral_margin, i.vehicle_length_m / 2.0);
    }

    {
        auto & p = slow_down_param_;

        // common param
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "normal_min_jerk"});
        p.normal_min_jerk = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "normal_min_acc"});
        p.normal_min_acc = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "limit_min_jerk"});
        p.limit_min_jerk = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "limit_min_acc"});
        p.limit_min_acc = csValue;

        // params for slow down section
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_slow_down_section_longitudinal_forward_margin"});
        p.longitudinal_forward_margin = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_slow_down_section_longitudinal_backward_margin"});
        p.longitudinal_backward_margin = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_slow_down_section_min_longitudinal_forward_margin"});
        p.min_longitudinal_forward_margin = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_slow_down_section_longitudinal_margin_span"});
        p.longitudinal_margin_span = csValue;

        // params for detection area
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_detection_area_lateral_margin"});
        p.lateral_margin = csValue;

        // params for target velocity
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_target_velocity_max_slow_down_velocity"});
        p.max_slow_down_velocity = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_target_velocity_min_slow_down_velocity"});
        p.min_slow_down_velocity = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_target_velocity_slow_down_velocity"});
        p.slow_down_velocity = csValue;

        // consider jerk/dec constraints in slow down
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_consider_constraints"});
        p.consider_constraints = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_constraints_jerk_min_slow_down"});
        p.slow_down_min_jerk = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_constraints_jerk_start"});
        p.jerk_start = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_constraints_jerk_span"});
        p.jerk_span = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_velocity_threshold_decel_complete"});
        p.velocity_threshold_decel_complete = csValue;
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "slow_down_planner_acceleration_threshold_decel_complete"});
        p.acceleration_threshold_decel_complete = csValue;

        // apply offset
        p.longitudinal_forward_margin += i.max_longitudinal_offset_m;
        p.min_longitudinal_forward_margin += i.wheel_base_m + i.front_overhang_m;
        p.longitudinal_backward_margin += i.rear_overhang_m;
        p.slow_down_search_radius =
          stop_param_.step_length +
          std::hypot(i.vehicle_width_m / 2.0 + p.lateral_margin, i.vehicle_length_m / 2.0);
    }
    external_velocity_limit_ = node_param_.max_velocity;

    // ArrivalChecker
    {
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_NS, "stop_planner_arrival_check_distance"});
        arrival_checker_->distance_ = csValue;
    }
}

//Export the runnable(Obstacle_stop_planner) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Obstacle_stop_planner)


}
