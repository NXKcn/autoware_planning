#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>
#include "scene_module/run_out/dynamic_obstacle.h"
#include <pcl/filters/voxel_grid.h>
#include <transform_frame_ac/tf2_eigen/tf2_eigen.h>
#include <pcl_conversions/pcl_conversions.h>

namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Behavior_velocity_planner::onSubNoGroundPointcloudState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onSubNoGroundPointcloudState(ctx, state);
}


//It will be called when the message of the service is received
void Behavior_velocity_planner::onSubNoGroundPointcloudEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2* event)
{
    //TODO: you need to process this message

  AC_ROS::geometry_msgs::msg::TransformStamped transform;

  tf2_listener_->setBufferLength(100);
  auto transform_optional = tf2_listener_->getTransformFromBaselinkToGlobal(event->header.stamp, 0.1);
  if (!transform_optional) {
    // if no transform found, return
    WarnLog("[behavior_velocity_planner_PointCloud2]: no transform found for no_ground_pointcloud");
    return;
  }
  transform = *transform_optional;
  // already set base_link to map transform in transform_listener.cc
  // transform.header.frame_id = "map";
  // transform.child_frame_id = "base_link";
  
  pcl::PointCloud<pcl::PointXYZ> pc;
  pcl::fromROSMsg(*event, pc);

  Eigen::Affine3f affine = tf2::transformToEigen(transform.transform).cast<float>();
  pcl::PointCloud<pcl::PointXYZ>::Ptr pc_transformed(new pcl::PointCloud<pcl::PointXYZ>);
  if (!pc.empty()) {
    pcl::transformPointCloud(pc, *pc_transformed, affine);
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    planner_data_.no_ground_pointcloud = pc_transformed;
  }
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initSubNoGroundPointcloud()
{
    return Behavior_velocity_plannerBase::initSubNoGroundPointcloud();
}

}
}