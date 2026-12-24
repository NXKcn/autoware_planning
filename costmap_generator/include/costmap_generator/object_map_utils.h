#ifndef COSTMAP_GENERATOR__OBJECT_MAP_UTILS_HPP_
#define COSTMAP_GENERATOR__OBJECT_MAP_UTILS_HPP_

#include <grid_map_cv/grid_map_cv.h>
#include <grid_map_acos/grid_map_acos.h>

#include "grid_map_msgs.h"

#include "time_utils/time_utils.h"
#include "transform_frame_ac/tf2/utils.h"
#include "transform_frame_ac/tf2/convert.h"
#include "transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h"

#include <string>
#include <vector>

using namespace migration_utils;
using namespace transform_frame_ac;

namespace object_map
{
/*!
 * Publishes in_gridmap using the specified in_publisher
 * @param[in] in_gridmap GridMap object to pub
 * @param[in] in_publisher Valid Publisher object to use
 */
void PublishGridMap(const grid_map::GridMap & in_gridmap);

/*!
 * Convert and publishes a GridMap layer to a standard Ros OccupancyGrid
 * @param[in] in_gridmap GridMap object to extract the layer
 * @param[in] in_layer Name of the layer to convert
 * @param[in] in_min_value Minimum value in the layer
 * @param[in] in_max_value Maximum value in the layer
 */

void PublishOccupancyGrid(const grid_map::GridMap & in_gridmap,
  const std::string & in_layer, double in_min_value, double in_max_value, double in_height);

/*!
 * Projects the in_area_points forming the road, stores the result in out_grid_map.
 * @param[out] out_grid_map GridMap object to add the road grid
 * @param[in] in_points Array of points containing the selected primitives
 * @param[in] in_grid_layer_name Name to assign to the layer
 * @param[in] in_layer_background_value Empty state value
 * @param[in] in_fill_color Value to fill on selected primitives
 * @param[in] in_layer_min_value Minimum value in the layer
 * @param[in] in_layer_max_value Maximum value in the layer
 * @param[in] in_tf_target_frame Target frame to transform the points
 * @param[in] in_tf_source_frame Source frame, where the points are located
 * @param[in] in_tf_listener Valid listener to obtain the transformation
 */
void FillPolygonAreas(
  grid_map::GridMap & out_grid_map,
  const std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> & in_points,
  const std::string & in_grid_layer_name, const int in_layer_background_value,
  const int in_fill_color, const int in_layer_min_value, const int in_layer_max_value,
  const std::string & in_tf_target_frame, const std::string & in_tf_source_frame,
  const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> pose_ptr_);

void FillPolygonAreas(
  grid_map::GridMap & out_grid_map,
  const std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> & in_points,
  const std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> & in_parkingspace_points,
  const std::string & in_grid_layer_name, const int in_layer_background_value,
  const int in_fill_color, const int in_layer_min_value, const int in_layer_max_value,
  const std::string & in_tf_target_frame, const std::string & in_tf_source_frame,
  const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> pose_ptr_);

}  // namespace object_map

#endif  // COSTMAP_GENERATOR__OBJECT_MAP_UTILS_HPP_
