#ifndef COSTMAP_GENERATOR__OBJECTS_TO_COSTMAP_HPP_
#define COSTMAP_GENERATOR__OBJECTS_TO_COSTMAP_HPP_

#include <grid_map_acos/grid_map_acos.h>

#include "time_utils/time_utils.h"
#include "transform_frame_ac/tf2/utils.h"
#include "transform_frame_ac/tf2/convert.h"
#include "transform_frame_ac/tf2_geometry_msgs/tf2_geometry_msgs.h"

#include "autoware_auto_perception_msgs.h"

#include <string>

using namespace migration_utils;
using namespace transform_frame_ac;

class ObjectsToCostmap
{
public:
  ObjectsToCostmap();

  /// \brief calculate cost from PredictedObjects
  /// \param[in] costmap: initialized gridmap
  /// \param[in] expand_polygon_size: expand object's costmap polygon
  /// \param[in] size_of_expansion_kernel: kernel size for blurring cost
  /// \param[in] in_objects: subscribed PredictedObjects
  /// \param[out] calculated cost in grid_map::Matrix format
  grid_map::Matrix makeCostmapFromObjects(
    const grid_map::GridMap & costmap, const double expand_polygon_size,
    const double size_of_expansion_kernel,
    const std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> in_objects);

private:
  const int NUMBER_OF_POINTS;
  const int NUMBER_OF_DIMENSIONS;
  const std::string OBJECTS_COSTMAP_LAYER_;
  const std::string BLURRED_OBJECTS_COSTMAP_LAYER_;

  /// \brief make 4 rectangle points from centroid position and orientation
  /// \param[in] in_object: subscribed one of PredictedObjects
  /// \param[in] expand_rectangle_size: expanding 4 points
  /// \param[out] 4 rectangle points
  Eigen::MatrixXd makeRectanglePoints(
    const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject & in_object,
    const double expand_rectangle_size);

  /// \brief make polygon(grid_map::Polygon) from 4 rectangle's points
  /// \param[in] in_object: subscribed one of PredictedObjects
  /// \param[in] expand_rectangle_size: expanding 4 points
  /// \param[out] polygon with 4 rectangle points
  grid_map::Polygon makePolygonFromObjectBox(
    const AC_ROS::std_msgs::msg::Header & header,
    const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject & in_object,
    const double expand_rectangle_size);

  /// \brief make expanded point from convex hull's point
  /// \param[in] in_centroid: object's centroid
  /// \param[in] in_corner_point one of convex hull points
  /// \param[in] expand_polygon_size  the param for expanding convex_hull points
  /// \param[out] expanded point
  AC_ROS::geometry_msgs::msg::Point makeExpandedPoint(
    const AC_ROS::geometry_msgs::msg::Point & in_centroid,
    const AC_ROS::geometry_msgs::msg::Point32 & in_corner_point, const double expand_polygon_size);

  /// \brief make polygon(grid_map::Polygon) from convex hull points
  /// \param[in] in_centroid: object's centroid
  /// \param[in] expand_polygon_size: expanding convex_hull points
  /// \param[out] polygon object with convex hull points
  grid_map::Polygon makePolygonFromObjectConvexHull(
    const AC_ROS::std_msgs::msg::Header & header,
    const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject & in_object,
    const double expand_polygon_size);

  /// \brief set cost in polygon by using DynamicObject's score
  /// \param[in] polygon: 4 rectangle points in polygon format
  /// \param[in] gridmap_layer_name: target gridmap layer name for calculated cost
  /// \param[in] score: set score as a cost for costmap
  /// \param[in] objects_costmap: update cost in this objects_costmap[gridmap_layer_name]
  void setCostInPolygon(
    const grid_map::Polygon & polygon, const std::string & gridmap_layer_name, const float score,
    grid_map::GridMap & objects_costmap);
};

#endif  // COSTMAP_GENERATOR__OBJECTS_TO_COSTMAP_HPP_
