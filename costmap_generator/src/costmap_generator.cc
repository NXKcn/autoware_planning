#include "costmap_generator.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"

#include "costmap_generator/object_map_utils.h"
#include <lanelet2_extension/utility/message_conversion.h>
#include <lanelet2_extension/utility/query.h>
#include <lanelet2_extension/utility/utilities.h>
#include <lanelet2_extension/visualization/visualization.h>
#include <pcl_ros/transforms.h>

#include <lanelet2_core/geometry/Polygon.h>
#include "transform_frame_ac/tf2/utils.h"
#include "transform_frame_ac/tf2_eigen/tf2_eigen.h"

#include <memory>
#include <string>
#include <utility>
#include <vector>

using namespace migration_utils;
using namespace transform_frame_ac;
using namespace acrt;

namespace
{
// // Copied from scenario selector
// std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> getCurrentPose(
//   std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> msg)
// {
//   AC_ROS::geometry_msgs::msg::TransformStamped tf_current_pose;
//   tf_current_pose.header = msg->header;
//   tf_current_pose.transform.translation.x = msg->pose.pose.position.x;
//   tf_current_pose.transform.translation.y = msg->pose.pose.position.y;
//   tf_current_pose.transform.translation.z = msg->pose.pose.position.z;

//   // try {
//   //   tf_current_pose = tf_buffer.lookupTransform("map", "base_link", tf2::TimePointZero);
//   // } catch (tf2::TransformException & ex) {
//   //   return nullptr;
//   // }

//   std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> p(new AC_ROS::geometry_msgs::msg::PoseStamped());
//   p->header = tf_current_pose.header;
//   p->pose.orientation = tf_current_pose.transform.rotation;
//   p->pose.position.x = tf_current_pose.transform.translation.x;
//   p->pose.position.y = tf_current_pose.transform.translation.y;
//   p->pose.position.z = tf_current_pose.transform.translation.z;

//   return std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped>(p);
// }

// // copied from scenario selector
// std::shared_ptr<lanelet::ConstPolygon3d> findNearestParkinglot(
//   const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
//   const lanelet::BasicPoint2d & current_position)
// {
//   const auto all_parking_lots = lanelet::utils::query::getAllParkingLots(lanelet_map_ptr);

//   const auto linked_parking_lot = std::make_shared<lanelet::ConstPolygon3d>();
//   const auto result = lanelet::utils::query::getLinkedParkingLot(
//     current_position, all_parking_lots, linked_parking_lot.get());

//   if (result) {
//     return linked_parking_lot;
//   } else {
//     return {};
//   }
// }

// // copied from scenario selector
// bool isInParkingLot(
//   const std::shared_ptr<lanelet::LaneletMap> & lanelet_map_ptr,
//   const AC_ROS::geometry_msgs::msg::Pose & current_pose)
// {
//   const auto & p = current_pose.position;
//   const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);

//   const auto nearest_parking_lot =
//     findNearestParkinglot(lanelet_map_ptr, search_point.basicPoint2d());

//   if (!nearest_parking_lot) {
//     return false;
//   }

//   return lanelet::geometry::within(search_point, nearest_parking_lot->basicPolygon());
// }

// Convert from Point32 to Point
std::vector<AC_ROS::geometry_msgs::msg::Point> poly2vector(const AC_ROS::geometry_msgs::msg::Polygon & poly)
{
  std::vector<AC_ROS::geometry_msgs::msg::Point> ps;
  for (const auto & p32 : poly.points) {
    AC_ROS::geometry_msgs::msg::Point p;
    p.x = p32.x;
    p.y = p32.y;
    p.z = p32.z;
    ps.push_back(p);
  }
  return ps;
}

void transformPointCloud(const Eigen::Matrix4f &transform,const AC_ROS::sensor_msgs::msg::PointCloud2 &in,
                         AC_ROS::sensor_msgs::msg::PointCloud2 &out) {
  // Get X-Y-Z indices
  int x_idx = pcl::getFieldIndex(in, "x");
  int y_idx = pcl::getFieldIndex(in, "y");
  int z_idx = pcl::getFieldIndex(in, "z");

  if (x_idx == -1 || y_idx == -1 || z_idx == -1) {
    ErrorLog(
        "Input dataset has no X-Y-Z coordinates! Cannot convert to Eigen "
        "format.");
    return;
  }

  if (in.fields[x_idx].datatype !=
          AC_ROS::sensor_msgs::msg::PointField_Constants::FLOAT32 ||
      in.fields[y_idx].datatype !=
          AC_ROS::sensor_msgs::msg::PointField_Constants::FLOAT32 ||
      in.fields[z_idx].datatype !=
          AC_ROS::sensor_msgs::msg::PointField_Constants::FLOAT32) {
    ErrorLog(
        "X-Y-Z coordinates not floats. Currently only floats are supported.");
    return;
  }

  // Check if distance is available
  int dist_idx = pcl::getFieldIndex(in, "distance");

  // Copy the other data
  if (&in != &out) {
    out.header = in.header;
    out.height = in.height;
    out.width = in.width;
    out.fields = in.fields;
    out.is_bigendian = in.is_bigendian;
    out.point_step = in.point_step;
    out.row_step = in.row_step;
    out.is_dense = in.is_dense;
    out.data.resize(in.data.size());
    // Copy everything as it's faster than copying individual elements
    memcpy(&out.data[0], &in.data[0], in.data.size());
  }

  Eigen::Array4i xyz_offset(in.fields[x_idx].offset, in.fields[y_idx].offset,
                            in.fields[z_idx].offset, 0);

  for (size_t i = 0; i < in.width * in.height; ++i) {
    Eigen::Vector4f pt(
        *reinterpret_cast<const float *>(&in.data[xyz_offset[0]]),
        *reinterpret_cast<const float *>(&in.data[xyz_offset[1]]),
        *reinterpret_cast<const float *>(&in.data[xyz_offset[2]]), 1);
    Eigen::Vector4f pt_out;

    bool max_range_point = false;
    int distance_ptr_offset = i * in.point_step + in.fields[dist_idx].offset;
    const float *distance_ptr =
        (dist_idx < 0
             ? NULL
             : reinterpret_cast<const float *>(&in.data[distance_ptr_offset]));
    if (!std::isfinite(pt[0]) || !std::isfinite(pt[1]) ||
        !std::isfinite(pt[2])) {
      if (distance_ptr == NULL ||
          !std::isfinite(*distance_ptr)) {  // Invalid point
        pt_out = pt;
      } else {                  // max range point
        pt[0] = *distance_ptr;  // Replace x with the x value saved in distance
        pt_out = transform * pt;
        max_range_point = true;
      }
    } else {
      pt_out = transform * pt;
    }

    if (max_range_point) {
      // Save x value in distance again
      *reinterpret_cast<float *>(&out.data[distance_ptr_offset]) = pt_out[0];
      pt_out[0] = std::numeric_limits<float>::quiet_NaN();
    }

    memcpy(&out.data[xyz_offset[0]], &pt_out[0], sizeof(float));
    memcpy(&out.data[xyz_offset[1]], &pt_out[1], sizeof(float));
    memcpy(&out.data[xyz_offset[2]], &pt_out[2], sizeof(float));

    xyz_offset += in.point_step;
  }

  // Check if the viewpoint information is present
  int vp_idx = pcl::getFieldIndex(in, "vp_x");
  if (vp_idx != -1) {
    // Transform the viewpoint info too
    for (size_t i = 0; i < out.width * out.height; ++i) {
      float *pstep = reinterpret_cast<float *>(
          &out.data[i * out.point_step + out.fields[vp_idx].offset]);
      // Assume vp_x, vp_y, vp_z are consecutive
      Eigen::Vector4f vp_in(pstep[0], pstep[1], pstep[2], 1);
      Eigen::Vector4f vp_out = transform * vp_in;

      pstep[0] = vp_out[0];
      pstep[1] = vp_out[1];
      pstep[2] = vp_out[2];
    }
  }
}

pcl::PointCloud<pcl::PointXYZ> getTransformedPointCloud(
  const AC_ROS::sensor_msgs::msg::PointCloud2 & pointcloud_msg,
  const AC_ROS::geometry_msgs::msg::Transform & transform)
{
  const Eigen::Matrix4f transform_matrix = tf2::transformToEigen(transform).matrix().cast<float>();

  AC_ROS::sensor_msgs::msg::PointCloud2 transformed_msg;
  
  transformPointCloud(transform_matrix, pointcloud_msg, transformed_msg);
  
  pcl::PointCloud<pcl::PointXYZ> transformed_pointcloud;
  pcl::fromROSMsg(transformed_msg, transformed_pointcloud);

  return transformed_pointcloud;
}

}  // namespace

namespace planning
{
namespace costmap_generator
{

//Initialize the runnable instance when it starts
bool Costmap_generator::init() noexcept
{
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");
    
    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("Costmap_generator init, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("Costmap_generator init, cs is already");
    }
    else
    {
        WarnLog("Costmap_generator init, cs init fail : %d", (int)result);
    }
    
    auto ret = Costmap_generatorBase::init();
    if (!ret)
    {
        ErrorLog("Costmap_generator runnable init failure !");
        return false;
    }

    std::cout << " Costmap_generator::init() !!! " << std::endl;

    // Parameters
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM, "costmap_frame"});
    costmap_frame_ = static_cast<acfw::cs::client::String>(csValue);
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "vehicle_frame"});
    vehicle_frame_ = static_cast<acfw::cs::client::String>(csValue);
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "map_frame"});
    map_frame_ = static_cast<acfw::cs::client::String>(csValue);
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "update_rate"});
    update_rate_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "activate_by_scenario"});
    activate_by_scenario_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "grid_min_value"});
    grid_min_value_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "grid_max_value"});
    grid_max_value_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "grid_resolution"});
    grid_resolution_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "grid_length_x"});
    grid_length_x_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "grid_length_y"});
    grid_length_y_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "grid_position_x"});
    grid_position_x_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "grid_position_y"});
    grid_position_y_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "maximum_lidar_height_thres"});
    maximum_lidar_height_thres_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "minimum_lidar_height_thres"});
    minimum_lidar_height_thres_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "use_objects"});
    use_objects_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "use_points"});
    use_points_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "use_wayarea"});
    use_wayarea_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "use_parkinglot"});
    use_parkinglot_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "expand_polygon_size"});
    expand_polygon_size_ = csValue;
    csValue = acfw::cs::client::CSClient::instance().get({PARAM, "size_of_expansion_kernel"});
    size_of_expansion_kernel_ = csValue;
    
    // Timer
    auto period_ms = (update_rate_ > 0)?((int)(1000/update_rate_)):(100);
    if (!initTimer(period_ms, 0))
    {
        ErrorLog("failed to init timer");
        return false;
    }
        
    // Initialize
    initGridmap();

    return true;
}

bool Costmap_generator::initTimer(const int &period_ms, const int &delay)
{
    timer_.create(*this,
        std::chrono::milliseconds(period_ms),
        utils::FunctionBuilder(&Costmap_generator::onTimer, *this));
    timer_.startAfter(std::chrono::seconds(delay));

    return true;
}

void Costmap_generator::loadRoadAreasFromLaneletMap(
  const lanelet::LaneletMapPtr lanelet_map,
  std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> * area_points)
{
  // use all lanelets in map of subtype road to give way area
  lanelet::ConstLanelets all_lanelets = lanelet::utils::query::laneletLayer(lanelet_map);
  lanelet::ConstLanelets road_lanelets = lanelet::utils::query::roadLanelets(all_lanelets);

  // convert lanelets to polygons and put into area_points array
  for (const auto & ll : road_lanelets) {
    AC_ROS::geometry_msgs::msg::Polygon poly;
    lanelet::visualization::lanelet2Polygon(ll, &poly);
    area_points->push_back(poly2vector(poly));
  }
}

void Costmap_generator::loadParkingAreasFromLaneletMap(
  const lanelet::LaneletMapPtr lanelet_map,
  std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> * area_points)
{
  // Parking lots
  lanelet::ConstPolygons3d all_parking_lots = lanelet::utils::query::getAllParkingLots(lanelet_map);
  for (const auto & ll_poly : all_parking_lots) {
    AC_ROS::geometry_msgs::msg::Polygon poly;
    lanelet::utils::conversion::toGeomMsgPoly(ll_poly, &poly);
    area_points->push_back(poly2vector(poly));
  }

  // // Parking spaces
  // lanelet::ConstLineStrings3d all_parking_spaces =
  //   lanelet::utils::query::getAllParkingSpaces(lanelet_map);
  // for (const auto & parking_space : all_parking_spaces) {
  //   lanelet::ConstPolygon3d ll_poly;
  //   lanelet::utils::lineStringWithWidthToPolygon(parking_space, &ll_poly);

  //   AC_ROS::geometry_msgs::msg::Polygon poly;
  //   lanelet::utils::conversion::toGeomMsgPoly(ll_poly, &poly);
  //   area_points->push_back(poly2vector(poly));
  // }
}

void Costmap_generator::loadParkingSpaceFromLaneletMap(
    const lanelet::LaneletMapPtr lanelet_map,
    std::vector<std::vector<AC_ROS::geometry_msgs::msg::Point>> *area_points)
{
  // Parking spaces
  lanelet::ConstLineStrings3d all_parking_spaces =
    lanelet::utils::query::getAllParkingSpaces(lanelet_map);
  for (const auto & parking_space : all_parking_spaces) {
    lanelet::ConstPolygon3d ll_poly;
    lanelet::utils::lineStringWithWidthToPolygon(parking_space, &ll_poly);

    AC_ROS::geometry_msgs::msg::Polygon poly;
    lanelet::utils::conversion::toGeomMsgPoly(ll_poly, &poly);
    area_points->push_back(poly2vector(poly));
  }
}

void Costmap_generator::onLaneletMapBin(
  const std::shared_ptr<AC_ROS::autoware_auto_mapping_msgs::msg::HADMapBin> msg)
{
  lanelet_map_ = std::make_shared<lanelet::LaneletMap>();
  lanelet::utils::conversion::fromBinMsg(*msg, lanelet_map_);
  primitives_parkingspace_points_.clear();

  if (use_wayarea_) {
    loadRoadAreasFromLaneletMap(lanelet_map_, &primitives_points_);//24 roadlanelets
  }

  if (use_parkinglot_) {
    loadParkingAreasFromLaneletMap(lanelet_map_, &primitives_points_);//+1 parkinglot
    // 1017 增加对于parkingspace点的地图禁行
    // 生成primitives_parkingspace_points_
    loadParkingSpaceFromLaneletMap(lanelet_map_, &primitives_parkingspace_points_);
  }
}

void Costmap_generator::onObjects(
  const std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> msg)
{
  objects_ = msg;
}

void Costmap_generator::onPoints(const std::shared_ptr<AC_ROS::sensor_msgs::msg::PointCloud2> msg)
{
  points_ = msg;
}

void Costmap_generator::onScenario(const std::shared_ptr<AC_ROS::tier4_planning_msgs::msg::Scenario> msg)
{
  scenario_ = msg;
}

void Costmap_generator::onOdometry(const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> msg)
{
  self_pose_ = msg;
}

void Costmap_generator::onGoal(const std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> msg)
{
  goal_ = msg;
  recv_goal_ = true;
}

void Costmap_generator::onGoal2(const std::shared_ptr<AC_ROS::geometry_msgs::msg::PoseStamped> msg)
{
  goal2_ = msg;
  recv_goal2_ = true;
}

bool Costmap_generator::isInLane(const std::shared_ptr<lanelet::LaneletMap> &lanelet_map_, 
                  const AC_ROS::geometry_msgs::msg::Point & current_pose)
{
  const auto & p = current_pose;
  const lanelet::Point3d search_point(lanelet::InvalId, p.x, p.y, p.z);

  std::vector<std::pair< double,lanelet::Lanelet>> nearest_lanelets = 
    lanelet::geometry::findNearest(lanelet_map_->laneletLayer, search_point.basicPoint2d(), 1);

  if (nearest_lanelets.empty()) {
    return false;
  }

  const auto nearest_lanelet = nearest_lanelets.front().second;

  return lanelet::geometry::within(search_point, nearest_lanelet.polygon3d());
}

void Costmap_generator::onTimer(const core::ContextInfo& context, services::Timer::CycleId cycle)
{
  if (!recv_goal2_) {
    return;
  }

  // if (!isActive() && !recv_goal2_ && is_in_lane_) {
  //   return;
  // }

  // Get current pose
  // pis:using self_pose_ replace tf_buffer_；
  // if (recv_goal2_) {
  //   if (!goal2_) {
  //     // std::cout << "Costmap_generator: goal2_ is null, skipping position update" << std::endl;
  //     return;
  //   }
  //   // Set grid center
  //   grid_map::Position p;
  //   p.x() = goal2_->pose.position.x;
  //   p.y() = goal2_->pose.position.y;
  //   costmap_.setPosition(p);
  //   recv_goal2_ = false;
  // }
  // else {
  //   if (!self_pose_) {
  //     // std::cout << "Costmap_generator: self_pose_ is null, skipping position update" << std::endl;
  //     return;
  //   }
  //   // Set grid center
  //   grid_map::Position p;
  //   p.x() = self_pose_->pose.pose.position.x;
  //   p.y() = self_pose_->pose.pose.position.y;
  //   costmap_.setPosition(p);
  // }

  if (recv_goal2_) {
    if (!goal2_) {
      // std::cout << "goal2_ is null" << std::endl;
      InfoLog("goal2_ is null");
      return;
    }
    if (!self_pose_) {
      // std::cout << "self_pose_ is null" << std::endl;
      InfoLog("self_pose_ is null");
      return;
    }
    if (!lanelet_map_) {
      // std::cout << "lanelet_map_ is null" << std::endl;
      InfoLog("lanelet_map_ is null");
      return;
    }
    if (isInLane(lanelet_map_, goal2_->pose.position)) {
        InfoLog("驶离场景");
        // std::cout << "驶离场景" << std::endl;
        grid_map::Position p;
        double mid_x = (goal2_->pose.position.x + self_pose_->pose.pose.position.x) / 2.0;
        double mid_y = (goal2_->pose.position.y + self_pose_->pose.pose.position.y) / 2.0;
        p.x() = mid_x;
        p.y() = mid_y;
        costmap_.setPosition(p);

    } else {
        if (recv_goal_) {
            InfoLog("驶入场景");
            // std::cout << "驶入场景" << std::endl;
            grid_map::Position p;
            // 计算中间点的位置
            double mid_x = (goal2_->pose.position.x + goal_->pose.position.x) / 2.0;
            double mid_y = (goal2_->pose.position.y + goal_->pose.position.y) / 2.0;
            p.x() = mid_x;
            p.y() = mid_y;
            costmap_.setPosition(p);
            recv_goal_ = false;
        } else {
            InfoLog("非结构化区域场景");
            // std::cout << "非结构化区域场景" << std::endl;
            grid_map::Position p;
            double mid_x = (goal2_->pose.position.x + self_pose_->pose.pose.position.x) / 2.0;
            double mid_y = (goal2_->pose.position.y + self_pose_->pose.pose.position.y) / 2.0;
            p.x() = mid_x;
            p.y() = mid_y;
            costmap_.setPosition(p);
        }
    }
    recv_goal2_ = false;
  }
  // costmap_[LayerName::objects].setConstant(grid_min_value_);
  
  if ((use_wayarea_ || use_parkinglot_) && lanelet_map_) {
    costmap_[LayerName::primitives] = generatePrimitivesCostmap();
  }

  if (use_objects_ && objects_) {   
    costmap_[LayerName::objects] = generateObjectsCostmap(objects_);
  }

  if (use_points_ && points_) {
    costmap_[LayerName::points] = generatePointsCostmap(points_);
  }

  costmap_[LayerName::combined] = generateCombinedCostmap();
  publishCostmap(costmap_);
}

// bool Costmap_generator::isActive()
// {
//   if (activate_by_scenario_) {
//     if (scenario_) {
//       const auto & s = scenario_->activating_scenarios;
//       if (
//         std::find(std::begin(s), std::end(s), AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING) !=
//         std::end(s)) {
//         return true;
//       }
//     }
//     return false;
//   } else {
//     const auto & current_pose_wrt_map = getCurrentPose(self_pose_);
//     return isInParkingLot(lanelet_map_, current_pose_wrt_map->pose);
//   }
// }

bool Costmap_generator::isActive()
{
  if (scenario_) {
    const auto & s = scenario_->activating_scenarios;
    if (
      std::find(std::begin(s), std::end(s), AC_ROS::tier4_planning_msgs::msg::Scenario_Constants::PARKING) !=
      std::end(s)) {
      return true;
    }
  }
  return false;
}

void Costmap_generator::initGridmap()
{
  costmap_.setFrameId(costmap_frame_);
  costmap_.setGeometry(
    grid_map::Length(grid_length_x_, grid_length_y_), grid_resolution_,
    grid_map::Position(grid_position_x_, grid_position_y_));

  costmap_.add(LayerName::points, grid_min_value_);
  costmap_.add(LayerName::objects, grid_min_value_);
  costmap_.add(LayerName::primitives, grid_min_value_);
  costmap_.add(LayerName::combined, grid_min_value_);
}

grid_map::Matrix Costmap_generator::generatePointsCostmap(
  const std::shared_ptr<AC_ROS::sensor_msgs::msg::PointCloud2> & in_points)
{
  // base_link --> map
  AC_ROS::geometry_msgs::msg::TransformStamped points2costmap;
  points2costmap.header = self_pose_->header;
  points2costmap.child_frame_id = self_pose_->child_frame_id;
  points2costmap.transform.translation.x = self_pose_->pose.pose.position.x;
  points2costmap.transform.translation.y = self_pose_->pose.pose.position.y;
  points2costmap.transform.translation.z = self_pose_->pose.pose.position.z;
  points2costmap.transform.rotation = self_pose_->pose.pose.orientation;

  const auto transformed_points = getTransformedPointCloud(*in_points, points2costmap.transform);

  grid_map::Matrix points_costmap = points2costmap_.makeCostmapFromPoints(
    maximum_lidar_height_thres_, minimum_lidar_height_thres_, grid_min_value_, grid_max_value_,
    costmap_, LayerName::points, transformed_points);

  return points_costmap;
}

std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> transformObjects(
  const std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> in_objects,
  const std::string & target_frame_id, const std::string & src_frame_id,
  const std::shared_ptr<AC_ROS::nav_msgs::msg::Odometry> odom_)
{
  // map --> map
  auto objects = std::make_shared<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects>(*in_objects);
  objects->header.frame_id = target_frame_id;

  return objects;
}

grid_map::Matrix Costmap_generator::generateObjectsCostmap(
  const std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> in_objects)
{
  const auto object_frame = in_objects->header.frame_id;
  const auto transformed_objects =
    transformObjects(in_objects, costmap_frame_, object_frame, self_pose_);

  grid_map::Matrix objects_costmap = objects2costmap_.makeCostmapFromObjects(
    costmap_, expand_polygon_size_, size_of_expansion_kernel_, transformed_objects);

  return objects_costmap;
}

grid_map::Matrix Costmap_generator::generatePrimitivesCostmap()
{
  grid_map::GridMap lanelet2_costmap = costmap_;
  // if (!primitives_points_.empty()) {
  //   object_map::FillPolygonAreas(
  //     lanelet2_costmap, primitives_points_, LayerName::primitives, grid_max_value_, grid_min_value_,
  //     grid_min_value_, grid_max_value_, costmap_frame_, map_frame_,self_pose_);
  // }
  if (!primitives_points_.empty() && !primitives_parkingspace_points_.empty()) {
    object_map::FillPolygonAreas(
      lanelet2_costmap, primitives_points_, primitives_parkingspace_points_, LayerName::primitives, 
      grid_max_value_, grid_min_value_,grid_min_value_, grid_max_value_, costmap_frame_, map_frame_,self_pose_);
  }
  return lanelet2_costmap[LayerName::primitives];
}

grid_map::Matrix Costmap_generator::generateCombinedCostmap()
{
  // assuming combined_costmap is calculated by element wise max operation
  grid_map::GridMap combined_costmap = costmap_;

  combined_costmap[LayerName::combined].setConstant(grid_min_value_);

  combined_costmap[LayerName::combined] =
    combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::points]);

  combined_costmap[LayerName::combined] =
    combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::primitives]);

  combined_costmap[LayerName::combined] =
    combined_costmap[LayerName::combined].cwiseMax(combined_costmap[LayerName::objects]);

  return combined_costmap[LayerName::combined];
}

void Costmap_generator::publishCostmap(const grid_map::GridMap & costmap)
{
  // Set header
  AC_ROS::std_msgs::msg::Header header;
  header.frame_id = costmap_frame_;
  header.stamp = migration_utils::getTimeStampNow();

  // Publish OccupancyGrid
  AC_ROS::nav_msgs::msg::OccupancyGrid out_occupancy_grid;
  grid_map::GridMapAcosConverter::toOccupancyGrid(
    costmap, LayerName::combined, grid_min_value_, grid_max_value_, out_occupancy_grid);
  out_occupancy_grid.header = header;
  // pub_occupancy_grid_->publish(out_occupancy_grid);
  ACRT::nav_msgs::msg::OccupancyGrid out_occupancy_grid_pub_;
  out_occupancy_grid_pub_.header = header;
  out_occupancy_grid_pub_.info = out_occupancy_grid.info;
  out_occupancy_grid_pub_.data = out_occupancy_grid.data;
  m_occupancyGridPubProvider.sendEvent(&out_occupancy_grid_pub_);

  // Publish GridMap
  auto out_gridmap_msg = grid_map::GridMapAcosConverter::toMessage(costmap);
  out_gridmap_msg->header = header;
  // pub_costmap_->publish(*out_gridmap_msg);
  ACRT::grid_map_msgs::msg::GridMap out_gridmap_msg_pub_;
  out_gridmap_msg_pub_.header = header;
  out_gridmap_msg_pub_.info = out_gridmap_msg->info;
  out_gridmap_msg_pub_.layers = out_gridmap_msg->layers;
  out_gridmap_msg_pub_.basic_layers = out_gridmap_msg->basic_layers;
  out_gridmap_msg_pub_.data = out_gridmap_msg->data;
  out_gridmap_msg_pub_.inner_start_index = out_gridmap_msg->inner_start_index;
  out_gridmap_msg_pub_.outer_start_index = out_gridmap_msg->outer_start_index;
  m_costmapPubProvider.sendEvent(&out_gridmap_msg_pub_);
}

//Export the runnable(Costmap_generator) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Costmap_generator)


}
}