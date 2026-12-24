#include "obstacle_avoidance_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onPathSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onPathSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_avoidance_planner::onPathSubEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Path* event)
{
    //TODO: you need to process this message
    stop_watch_.tic(__func__);
    const ACRT::autoware_auto_planning_msgs::msg::Path* path_ptr = event;

    bool is_param_changed = IsParamChanged();
    if (is_param_changed) {
        std::cout << "[onPathSubEvent]: is_param_changed = " << is_param_changed << std::endl;
        onParam();
    }

    if (
        path_ptr->points.empty() || path_ptr->drivable_area.data.empty() || !current_twist_ptr_ ||
        !objects_ptr_) {
        return;
    }

    // create planner data
    PlannerData planner_data;
    planner_data.path.header = path_ptr->header;
    planner_data.path.points = path_ptr->points;
    planner_data.path.drivable_area = path_ptr->drivable_area;
    // planner_data.ego_pose = self_pose_listener_.getCurrentPose()->pose;
    planner_data.ego_pose = current_pose_ptr_->pose;
    planner_data.ego_vel = current_twist_ptr_->twist.linear.x;
    planner_data.objects = objects_ptr_->objects;

    debug_data_ = DebugData();
    debug_data_.init(
        is_showing_calculation_time_, mpt_visualize_sampling_num_, planner_data.ego_pose,
        mpt_param_.vehicle_circle_radiuses, mpt_param_.vehicle_circle_longitudinal_offsets);

    const auto output_traj_msg = generateTrajectory(planner_data);

    // publish debug data
    // publishDebugDataInMain(*path_ptr);
    publishDebugDataInMain(planner_data.path);

    {  // print and publish debug msg
        debug_data_.msg_stream << __func__ << ":= " << stop_watch_.toc(__func__) << " [ms]\n"
                            << "========================================";
        // AC_ROS::tier4_debug_msgs::msg::StringStamped debug_msg_msg;
        // debug_msg_msg.stamp = getTimeStampNow();
        // debug_msg_msg.data = debug_data_.msg_stream.getString();
        // debug_msg_pub_->publish(debug_msg_msg);

        ACRT::tier4_debug_msgs::msg::StringStamped debug_msg_msg;
        debug_msg_msg.stamp = getTimeStampNow();
        debug_msg_msg.data = debug_data_.msg_stream.getString();
        m_debug_msg_pubProvider.sendEvent(&debug_msg_msg);
    }

    // make previous variables
    prev_path_points_ptr_ = std::make_unique<std::vector<PathPoint>>(path_ptr->points);
    prev_ego_pose_ptr_ = std::make_unique<AC_ROS::geometry_msgs::msg::Pose>(planner_data.ego_pose);

    // traj_pub_->publish(output_traj_msg);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory traj_pub_msg;
    traj_pub_msg.header = output_traj_msg.header;
    traj_pub_msg.points = output_traj_msg.points;
    m_traj_pubProvider.sendEvent(&traj_pub_msg);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initPathSub()
{
    return Obstacle_avoidance_plannerBase::initPathSub();
}




}
}