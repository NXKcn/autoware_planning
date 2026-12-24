#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onPointcloudSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onPointcloudSubState(ctx, state);
}


//It will be called when the message of the service is received
void Obstacle_stop_planner::onPointcloudSubEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2* event)
{
    // mutex for obstacle_ros_pointcloud_ptr_
    // NOTE: *obstacle_ros_pointcloud_ptr_ is used
    std::lock_guard<std::mutex> lock(mutex_);

    obstacle_ros_pointcloud_ptr_ = std::make_shared<PointCloud2>();
    pcl::VoxelGrid<pcl::PointXYZ> filter;
    PointCloud::Ptr pointcloud_ptr(new PointCloud);
    PointCloud::Ptr no_height_pointcloud_ptr(new PointCloud);
    PointCloud::Ptr no_height_filtered_pointcloud_ptr(new PointCloud);

    pcl::fromROSMsg(*event, *pointcloud_ptr);

    for (const auto & point : pointcloud_ptr->points) {
        no_height_pointcloud_ptr->push_back(pcl::PointXYZ(point.x, point.y, 0.0));
    }
    filter.setInputCloud(no_height_pointcloud_ptr);
    filter.setLeafSize(0.05f, 0.05f, 100000.0f);
    filter.filter(*no_height_filtered_pointcloud_ptr);
    pcl::toROSMsg(*no_height_filtered_pointcloud_ptr, *obstacle_ros_pointcloud_ptr_);
    obstacle_ros_pointcloud_ptr_->header = event->header;
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initPointcloudSub()
{
    return Obstacle_stop_plannerBase::initPointcloudSub();
}




}
