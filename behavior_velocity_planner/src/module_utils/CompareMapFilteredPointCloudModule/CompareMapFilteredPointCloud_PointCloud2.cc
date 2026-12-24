#include "CompareMapFilteredPointCloud.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>
#include <pcl/filters/voxel_grid.h>
#include <transform_frame_ac/tf2_eigen/tf2_eigen.h>
#include <pcl_conversions/pcl_conversions.h>


namespace wch_design
{
namespace planning
{

namespace
{
using namespace behavior_velocity_planner;
// create quaternion facing to the nearest trajectory point
AC_ROS::geometry_msgs::msg::Quaternion createQuaternionFacingToTrajectory(
  const PathPointsWithLaneId & path_points, const AC_ROS::geometry_msgs::msg::Point & point)
{
  const auto nearest_idx = motion_utils::findNearestIndex(path_points, point);
  const auto & nearest_pose = path_points.at(nearest_idx).point.pose;

  const auto longitudinal_offset =
    tier4_autoware_utils::calcLongitudinalDeviation(nearest_pose, point);
  const auto vertical_point =
    tier4_autoware_utils::calcOffsetPose(nearest_pose, longitudinal_offset, 0, 0).position;
  const auto azimuth_angle = tier4_autoware_utils::calcAzimuthAngle(point, vertical_point);

  return tier4_autoware_utils::createQuaternionFromYaw(azimuth_angle);
}

// create predicted path assuming that obstacles move with constant velocity
std::vector<AC_ROS::geometry_msgs::msg::Pose> createPredictedPath(
  const AC_ROS::geometry_msgs::msg::Pose & initial_pose, const float time_step,
  const float max_velocity_mps, const float max_prediction_time)
{
  const size_t path_size = max_prediction_time / time_step;
  std::vector<AC_ROS::geometry_msgs::msg::Pose> path_points;
  for (size_t i = 0; i < path_size; i++) {
    const float travel_dist = max_velocity_mps * time_step * i;
    const auto predicted_pose =
      tier4_autoware_utils::calcOffsetPose(initial_pose, travel_dist, 0, 0);
    path_points.emplace_back(predicted_pose);
  }

  return path_points;
}

pcl::PointCloud<pcl::PointXYZ> applyVoxelGridFilter(
  const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & input_points)
{
  auto no_height_points = *input_points;
  for (auto & p : no_height_points) {
    p.z = 0.0;
  }

  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setInputCloud(pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>(no_height_points));
  filter.setLeafSize(0.05f, 0.05f, 100000.0f);

  pcl::PointCloud<pcl::PointXYZ> output_points;
  filter.filter(output_points);

  return output_points;
}

bool isAheadOf(
  const AC_ROS::geometry_msgs::msg::Point & target_point, const AC_ROS::geometry_msgs::msg::Pose & base_pose)
{
  const auto longitudinal_deviation =
    tier4_autoware_utils::calcLongitudinalDeviation(base_pose, target_point);
  const bool is_ahead = longitudinal_deviation > 0;
  return is_ahead;
}

pcl::PointCloud<pcl::PointXYZ> extractObstaclePointsWithinPolygon(
  const pcl::PointCloud<pcl::PointXYZ> & input_points, const Polygons2d & polys)
{
  namespace bg = boost::geometry;

  if (polys.empty()) {
    WarnLogStream("[run_out]: detection area polygon is empty. return empty points.");

    const pcl::PointCloud<pcl::PointXYZ> empty_points;
    return empty_points;
  }

  pcl::PointCloud<pcl::PointXYZ> output_points;
  for (const auto & poly : polys) {
    const auto bounding_box = bg::return_envelope<tier4_autoware_utils::Box2d>(poly);
    for (const auto & p : input_points) {
      Point2d point(p.x, p.y);

      // filter with bounding box to reduce calculation time
      if (!bg::covered_by(point, bounding_box)) {
        continue;
      }

      if (!bg::covered_by(point, poly)) {
        continue;
      }

      output_points.push_back(p);
    }
  }

  return output_points;
}

// group points with its nearest segment of path points
std::vector<pcl::PointCloud<pcl::PointXYZ>> groupPointsWithNearestSegmentIndex(
  const pcl::PointCloud<pcl::PointXYZ> & input_points, const PathPointsWithLaneId & path_points)
{
  // assign nearest segment index to each point
  std::vector<pcl::PointCloud<pcl::PointXYZ>> points_with_index;
  points_with_index.resize(path_points.size());

  for (const auto & p : input_points.points) {
    const auto ros_point = tier4_autoware_utils::createPoint(p.x, p.y, p.z);
    const size_t nearest_seg_idx = motion_utils::findNearestSegmentIndex(path_points, ros_point);

    // if the point is ahead of end of the path, index should be path.size() - 1
    if (
      nearest_seg_idx == path_points.size() - 2 &&
      isAheadOf(ros_point, path_points.back().point.pose)) {
      points_with_index.back().push_back(p);
      continue;
    }

    points_with_index.at(nearest_seg_idx).push_back(p);
  }

  return points_with_index;
}

// calculate lateral nearest point from base_pose
pcl::PointXYZ calculateLateralNearestPoint(
  const pcl::PointCloud<pcl::PointXYZ> & input_points, const AC_ROS::geometry_msgs::msg::Pose & base_pose)
{
  const auto lateral_nearest_point = std::min_element(
    input_points.points.begin(), input_points.points.end(), [&](const auto & p1, const auto & p2) {
      const auto lateral_deviation_p1 = std::abs(tier4_autoware_utils::calcLateralDeviation(
        base_pose, tier4_autoware_utils::createPoint(p1.x, p1.y, 0)));
      const auto lateral_deviation_p2 = std::abs(tier4_autoware_utils::calcLateralDeviation(
        base_pose, tier4_autoware_utils::createPoint(p2.x, p2.y, 0)));

      return lateral_deviation_p1 < lateral_deviation_p2;
    });

  return *lateral_nearest_point;
}

pcl::PointCloud<pcl::PointXYZ> selectLateralNearestPoints(
  const std::vector<pcl::PointCloud<pcl::PointXYZ>> & points_with_index,
  const PathPointsWithLaneId & path_points)
{
  pcl::PointCloud<pcl::PointXYZ> lateral_nearest_points;
  for (size_t idx = 0; idx < points_with_index.size(); idx++) {
    if (points_with_index.at(idx).points.empty()) {
      continue;
    }

    lateral_nearest_points.push_back(
      calculateLateralNearestPoint(points_with_index.at(idx), path_points.at(idx).point.pose));
  }

  return lateral_nearest_points;
}

// extract lateral nearest points for nearest segment of the path
// path is interpolated with given interval
pcl::PointCloud<pcl::PointXYZ> extractLateralNearestPoints(
  const pcl::PointCloud<pcl::PointXYZ> & input_points, const PathWithLaneId & path,
  const float interval)
{
  // interpolate path points with given interval
  PathWithLaneId interpolated_path;
  if (!splineInterpolate(
        path, interval, interpolated_path)) {
    return input_points;
  }

  // divide points into groups according to nearest segment index
  const auto points_with_index =
    groupPointsWithNearestSegmentIndex(input_points, interpolated_path.points);

  // select the lateral nearest point for each group
  const auto lateral_nearest_points =
    selectLateralNearestPoints(points_with_index, interpolated_path.points);

  return lateral_nearest_points;
}
}  // namespace

//It will be called when the state of the service is changed
void CompareMapFilteredPointCloud::onSubCompareMapFilteredPointcloudState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    CompareMapFilteredPointCloudBase::onSubCompareMapFilteredPointcloudState(ctx, state);
}


//It will be called when the message of the service is received
void CompareMapFilteredPointCloud::onSubCompareMapFilteredPointcloudEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2* event)
{
    //TODO: you need to process this message

    if (event->data.empty()) {
        std::lock_guard<std::mutex> lock(mutex_);
        dynamic_obstacle_data_.obstacle_points.clear();
        return;
    }

    AC_ROS::geometry_msgs::msg::TransformStamped transform;

    tf2_listener_->setBufferLength(100);
    auto transform_optional = tf2_listener_->getTransformFromBaselinkToGlobal(event->header.stamp, 0.1);
    if (!transform_optional) {
        // if no transform found, return
        WarnLog("[CompareMapFilteredPointCloud]: no transform found for no_ground_pointcloud");
        return;
    }
    transform = *transform_optional;

    pcl::PointCloud<pcl::PointXYZ> pc;
    pcl::fromROSMsg(*event, pc);

    Eigen::Affine3f affine = tf2::transformToEigen(transform.transform).cast<float>();
    pcl::PointCloud<pcl::PointXYZ>::Ptr pc_transformed(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::transformPointCloud(pc, *pc_transformed, affine);

    // apply voxel grid filter to reduce calculation cost
    const auto voxel_grid_filtered_points = applyVoxelGridFilter(pc_transformed);

    // these variables are written in another callback
    mutex_.lock();
    const auto detection_area_polygon = dynamic_obstacle_data_.detection_area_polygon;
    const auto path = dynamic_obstacle_data_.path;
    mutex_.unlock();

    // filter obstacle points within detection area polygon
    const auto detection_area_filtered_points =
        extractObstaclePointsWithinPolygon(voxel_grid_filtered_points, detection_area_polygon);

    // filter points that have lateral nearest distance
    const auto lateral_nearest_points =
        extractLateralNearestPoints(detection_area_filtered_points, path, param_.points_interval);

    std::lock_guard<std::mutex> lock(mutex_);
    dynamic_obstacle_data_.obstacle_points = lateral_nearest_points;
}


//It will be called when the body context is initialized
bool CompareMapFilteredPointCloud::initSubCompareMapFilteredPointcloud()
{
    return CompareMapFilteredPointCloudBase::initSubCompareMapFilteredPointcloud();
}




}
}