#include "costmap_generator/objects_to_costmap.h"

#include <cmath>
#include <string>

// Constructor
ObjectsToCostmap::ObjectsToCostmap()
: NUMBER_OF_POINTS(4),
  NUMBER_OF_DIMENSIONS(2),
  OBJECTS_COSTMAP_LAYER_("objects_costmap"),
  BLURRED_OBJECTS_COSTMAP_LAYER_("blurred_objects_costmap")
{
}

Eigen::MatrixXd ObjectsToCostmap::makeRectanglePoints(
  const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject & in_object,
  const double expand_rectangle_size)
{
  double length = in_object.shape.dimensions.x + expand_rectangle_size;
  double width = in_object.shape.dimensions.y + expand_rectangle_size;
  Eigen::MatrixXd origin_points(NUMBER_OF_DIMENSIONS, NUMBER_OF_POINTS);
  origin_points << length / 2, length / 2, -length / 2, -length / 2, width / 2, -width / 2,
    -width / 2, width / 2;

  double yaw = tf2::getYaw(in_object.kinematics.initial_pose_with_covariance.pose.orientation);
  Eigen::MatrixXd rotation_matrix(NUMBER_OF_DIMENSIONS, NUMBER_OF_DIMENSIONS);
  rotation_matrix << std::cos(yaw), -std::sin(yaw), std::sin(yaw), std::cos(yaw);
  Eigen::MatrixXd rotated_points = rotation_matrix * origin_points;

  double dx = in_object.kinematics.initial_pose_with_covariance.pose.position.x;
  double dy = in_object.kinematics.initial_pose_with_covariance.pose.position.y;
  Eigen::MatrixXd transformed_points(NUMBER_OF_DIMENSIONS, NUMBER_OF_POINTS);
  Eigen::MatrixXd ones = Eigen::MatrixXd::Ones(1, NUMBER_OF_POINTS);
  transformed_points.row(0) = rotated_points.row(0) + dx * ones;
  transformed_points.row(1) = rotated_points.row(1) + dy * ones;

  return transformed_points;
}

grid_map::Polygon ObjectsToCostmap::makePolygonFromObjectBox(
  const AC_ROS::std_msgs::msg::Header & header,
  const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject & in_object,
  const double expand_rectangle_size)
{
  grid_map::Polygon polygon;
  polygon.setFrameId(header.frame_id);

  Eigen::MatrixXd rectangle_points = makeRectanglePoints(in_object, expand_rectangle_size);
  for (int col = 0; col < rectangle_points.cols(); col++) {
    polygon.addVertex(grid_map::Position(rectangle_points(0, col), rectangle_points(1, col)));
  }

  return polygon;
}

AC_ROS::geometry_msgs::msg::Point ObjectsToCostmap::makeExpandedPoint(
  const AC_ROS::geometry_msgs::msg::Point & in_centroid,
  const AC_ROS::geometry_msgs::msg::Point32 & in_corner_point, const double expand_polygon_size)
{
  AC_ROS::geometry_msgs::msg::Point expanded_point;

  if (expand_polygon_size == 0) {
    expanded_point.x = in_corner_point.x;
    expanded_point.y = in_corner_point.y;
    return expanded_point;
  }

  double theta = std::atan2(in_corner_point.y - in_centroid.y, in_corner_point.x - in_centroid.x);
  double delta_x = expand_polygon_size * std::cos(theta);
  double delta_y = expand_polygon_size * std::sin(theta);
  expanded_point.x = in_centroid.x + in_corner_point.x + delta_x;
  expanded_point.y = in_centroid.y + in_corner_point.y + delta_y;

  return expanded_point;
}

grid_map::Polygon ObjectsToCostmap::makePolygonFromObjectConvexHull(
  const AC_ROS::std_msgs::msg::Header & header,
  const AC_ROS::autoware_auto_perception_msgs::msg::PredictedObject & in_object,
  const double expand_polygon_size)
{
  grid_map::Polygon polygon;
  polygon.setFrameId(header.frame_id);

  double initial_z = in_object.shape.footprint.points[0].z;
  for (size_t index = 0; index < in_object.shape.footprint.points.size(); index++) {
    if (in_object.shape.footprint.points[index].z == initial_z) {
      AC_ROS::geometry_msgs::msg::Point centroid =
        in_object.kinematics.initial_pose_with_covariance.pose.position;
      AC_ROS::geometry_msgs::msg::Point expanded_point =
        makeExpandedPoint(centroid, in_object.shape.footprint.points[index], expand_polygon_size);
      polygon.addVertex(grid_map::Position(expanded_point.x, expanded_point.y));
    }
  }

  return polygon;
}

void ObjectsToCostmap::setCostInPolygon(
  const grid_map::Polygon & polygon, const std::string & gridmap_layer_name, const float score,
  grid_map::GridMap & objects_costmap)
{
  for (grid_map::PolygonIterator itr(objects_costmap, polygon); !itr.isPastEnd(); ++itr) {
    const float current_score = objects_costmap.at(gridmap_layer_name, *itr);
    if (score > current_score) {
      objects_costmap.at(gridmap_layer_name, *itr) = score;
    }
  }
}

grid_map::Matrix ObjectsToCostmap::makeCostmapFromObjects(
  const grid_map::GridMap & costmap, const double expand_polygon_size,
  const double size_of_expansion_kernel,
  const std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> in_objects)
{
  grid_map::GridMap objects_costmap = costmap;
  objects_costmap.add(OBJECTS_COSTMAP_LAYER_, 0);
  objects_costmap.add(BLURRED_OBJECTS_COSTMAP_LAYER_, 0);

  for (const auto & object : in_objects->objects) {
    grid_map::Polygon polygon;
    if(object.classification.empty()){continue;}
    if (object.shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::POLYGON) {
      polygon = makePolygonFromObjectConvexHull(in_objects->header, object, expand_polygon_size);
    } else if (object.shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::BOUNDING_BOX) {
      polygon = makePolygonFromObjectBox(in_objects->header, object, expand_polygon_size);
    } else if (object.shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::CYLINDER) {
      // TODO(Kenji Miyake): Add makePolygonFromObjectCylinder
      polygon = makePolygonFromObjectBox(in_objects->header, object, expand_polygon_size);
    }
    const auto highest_probability_label = *std::max_element(
      object.classification.begin(), object.classification.end(),
      [](const auto & c1, const auto & c2) { return c1.probability < c2.probability; });
    const double highest_probability = static_cast<double>(highest_probability_label.probability);
    setCostInPolygon(polygon, OBJECTS_COSTMAP_LAYER_, highest_probability, objects_costmap);
    setCostInPolygon(polygon, BLURRED_OBJECTS_COSTMAP_LAYER_, highest_probability, objects_costmap);
  }

  // Applying mean filter to expanded gridmap
  const grid_map::SlidingWindowIterator::EdgeHandling edge_handling =
    grid_map::SlidingWindowIterator::EdgeHandling::CROP;
  for (grid_map::SlidingWindowIterator iterator(
         objects_costmap, BLURRED_OBJECTS_COSTMAP_LAYER_, edge_handling, size_of_expansion_kernel);
       !iterator.isPastEnd(); ++iterator) {
    objects_costmap.at(BLURRED_OBJECTS_COSTMAP_LAYER_, *iterator) =
      iterator.getData().meanOfFinites();  // Blurring.
  }

  objects_costmap[OBJECTS_COSTMAP_LAYER_] = objects_costmap[OBJECTS_COSTMAP_LAYER_].cwiseMax(
    objects_costmap[BLURRED_OBJECTS_COSTMAP_LAYER_]);

  return objects_costmap[OBJECTS_COSTMAP_LAYER_];
}
