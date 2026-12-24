#include "costmap_generator/object_map_utils.h"

#include <string>
#include <vector>

namespace object_map
{
void PublishGridMap(const grid_map::GridMap & in_gridmap)
{
  auto message = grid_map::GridMapAcosConverter::toMessage(in_gridmap);
  // in_publisher->publish(*message);
}

void PublishOccupancyGrid(const grid_map::GridMap & in_gridmap,
  const std::string & in_layer, double in_min_value, double in_max_value, double in_height)
{
  AC_ROS::nav_msgs::msg::OccupancyGrid message;
  grid_map::GridMapAcosConverter::toOccupancyGrid(
    in_gridmap, in_layer, in_min_value, in_max_value, message);
  message.info.origin.position.z = in_height;
  // in_publisher->publish(message);
}

void FillPolygonAreas(
  grid_map::GridMap & out_grid_map,
  const std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> & in_points,
  const std::string & in_grid_layer_name, const int in_layer_background_value,
  const int in_layer_min_value, const int in_fill_color, const int in_layer_max_value,
  const std::string & in_tf_target_frame, const std::string & in_tf_source_frame,
  const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> pose_ptr_)
{
  if (!out_grid_map.exists(in_grid_layer_name)) {
    out_grid_map.add(in_grid_layer_name);
  }
  out_grid_map[in_grid_layer_name].setConstant(in_layer_background_value);

  cv::Mat original_image;
  grid_map::GridMapCvConverter::toImage<unsigned char, 1>(
    out_grid_map, in_grid_layer_name, CV_8UC1, in_layer_min_value, in_layer_max_value,
    original_image);

  cv::Mat merged_filled_image = original_image.clone();

  AC_ROS::geometry_msgs::msg::TransformStamped transform;

  // calculate out_grid_map position
  grid_map::Position map_pos = out_grid_map.getPosition();
  const double origin_x_offset = out_grid_map.getLength().x() / 2.0 - map_pos.x();
  const double origin_y_offset = out_grid_map.getLength().y() / 2.0 - map_pos.y();

  for (const auto & points : in_points) {
    std::vector<cv::Point> cv_polygon;

    for (const auto & p : points) {
      // transform to GridMap coordinate
      AC_ROS::geometry_msgs::msg::Point transformed_point;
      transformed_point = p;
      // coordinate conversion for cv image
      const double cv_x = (out_grid_map.getLength().y() - origin_y_offset - transformed_point.y) /
                          out_grid_map.getResolution();
      const double cv_y = (out_grid_map.getLength().x() - origin_x_offset - transformed_point.x) /
                          out_grid_map.getResolution();
      cv_polygon.emplace_back(cv_x, cv_y);
    }

    cv::Mat filled_image = original_image.clone();

    std::vector<std::vector<cv::Point>> cv_polygons;
    cv_polygons.push_back(cv_polygon);
    cv::fillPoly(filled_image, cv_polygons, cv::Scalar(in_fill_color));

    merged_filled_image &= filled_image;
  }

  // convert to ROS msg
  grid_map::GridMapCvConverter::addLayerFromImage<unsigned char, 1>(
    merged_filled_image, in_grid_layer_name, out_grid_map, in_layer_min_value, in_layer_max_value);
}

void FillPolygonAreas(
    grid_map::GridMap &out_grid_map,
    const std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> &in_points,
    [[maybe_unused]] const std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> &in_parkingspace_points,
    const std::string &in_grid_layer_name, const int in_layer_background_value,
    const int in_fill_color, const int in_layer_min_value, const int in_layer_max_value,
    const std::string &in_tf_source_frame,const std::string &in_tf_target_frame,
    const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> pose_ptr_)
{
    if (!out_grid_map.exists(in_grid_layer_name))
    {
        out_grid_map.add(in_grid_layer_name);
    }
    out_grid_map[in_grid_layer_name].setConstant(in_layer_background_value);

    cv::Mat original_image;
    // min max 0 1
    grid_map::GridMapCvConverter::toImage<unsigned char, 1>(
        out_grid_map, in_grid_layer_name, CV_8UC1, in_layer_min_value, in_layer_max_value,
        original_image);

    cv::Mat merged_filled_image = original_image.clone();

    AC_ROS::geometry_msgs::msg::TransformStamped transform;

    // calculate out_grid_map position
    grid_map::Position map_pos = out_grid_map.getPosition();
    const double origin_x_offset = out_grid_map.getLength().x() / 2.0 - map_pos.x();
    const double origin_y_offset = out_grid_map.getLength().y() / 2.0 - map_pos.y();

    for (const auto &points : in_points)
    {
        std::vector<cv::Point> cv_polygon;

        for (const auto &p : points)
        {
            // transform to GridMap coordinate
            AC_ROS::geometry_msgs::msg::Point transformed_point;  
            // AC_ROS::geometry_msgs::msg::PointStamped input_stamped;
            // AC_ROS::geometry_msgs::msg::PointStamped output_stamped;
            // input_stamped.point = p;
            // input_stamped.header.frame_id = in_tf_source_frame;
            // tf2::doTransform(input_stamped, output_stamped, transform);
            // transformed_point = output_stamped.point;
            transformed_point = p;

            // coordinate conversion for cv image
            const double cv_x = (out_grid_map.getLength().y() - origin_y_offset - transformed_point.y) / out_grid_map.getResolution();
            const double cv_y = (out_grid_map.getLength().x() - origin_x_offset - transformed_point.x) / out_grid_map.getResolution();

            cv_polygon.emplace_back(cv_x, cv_y);
        }

        cv::Mat filled_image = original_image.clone();

        std::vector<std::vector<cv::Point>> cv_polygons;
        cv_polygons.push_back(cv_polygon);

        // std::cout<<"####### "<<in_fill_color<<std::endl;
        // cv::fillPoly(filled_image, cv_polygons, cv::Scalar(in_layer_max_value)); // 我即使改成这样，出现的效果图也是poly中是白色？
        // 验证fillPoly：充满的image，这里是将image中，cv::Scalar相应的值（通常表示为1），那么结果图像中的对应像素将保留为非零，否则将被置为零。
        // cv::Scalar(0) 充满则为0，这里的polygon区域中的0值像素都是非零（通常表示为1），那么结果图像中的对应像素将保留为非零，否则将被置为零。
        cv::fillPoly(filled_image, cv_polygons, cv::Scalar(in_fill_color));
        merged_filled_image &= filled_image;
    }
        // out_grid_map[in_grid_layer_name].setConstant(1.0);
    // grid_map::GridMapCvConverter::toImage<unsigned char, 1>(
    //     out_grid_map, in_grid_layer_name, CV_8UC1, in_layer_min_value, in_layer_max_value,
    //     original_image);

    // 想在对应poly中填充1
    for (const auto &points : in_parkingspace_points) {
        std::vector<cv::Point> cv_polygon;

        for (const auto &p : points) {
            // transform to GridMap coordinate
            AC_ROS::geometry_msgs::msg::Point transformed_point;
            AC_ROS::geometry_msgs::msg::PointStamped output_stamped;
            AC_ROS::geometry_msgs::msg::PointStamped input_stamped;
            input_stamped.point = p;
            tf2::doTransform(input_stamped, output_stamped, transform);
            transformed_point = output_stamped.point;

            // coordinate conversion for cv image
            const double cv_x = (out_grid_map.getLength().y() - origin_y_offset - transformed_point.y) / out_grid_map.getResolution();
            const double cv_y = (out_grid_map.getLength().x() - origin_x_offset - transformed_point.x) / out_grid_map.getResolution();

            cv_polygon.emplace_back(cv_x, cv_y);
        }

        // cv::Mat filled_image = original_image.clone(); // 获取 0 图
        // cv::Mat filled_image = merged_filled_image.clone();//这里出来之后直接让lot黑了，停车线白了

        std::vector<std::vector<cv::Point>> cv_polygons;
        cv_polygons.push_back(cv_polygon);
        cv::fillPoly(merged_filled_image, cv_polygons, cv::Scalar(255));
        // for (int i = 0; i < filled_image.rows; ++i) {
        //     for (int j = 0; j < filled_image.cols; ++j) {
        //         if (filled_image.at<uchar>(i, j) == 1) { filled_image.at<uchar>(i, j) = 1; } // 将像素值加倍
        //         if (filled_image.at<uchar>(i, j) == 0) {
        //             merged_filled_image.at<uchar>(i, j) = 0.0;
        //         }
        //         if((int)filled_image.at<uchar>(i, j)==0.0) x++
        //     }
        // }
        // cv::fillPoly(filled_image, cv_polygons, cv::Scalar(in_layer_max_value));
        // cv::fillPoly(filled_image, cv_polygons, cv::Scalar(in_fill_color));

        // merged_filled_image |= filled_image;
    }

    // convert to ROS msg
    grid_map::GridMapCvConverter::addLayerFromImage<unsigned char, 1>(
        merged_filled_image, in_grid_layer_name, out_grid_map, in_layer_min_value, in_layer_max_value);
}

}  // namespace object_map
