#include "surround_obstacle_checker.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/utils/Json.h"

#include <autoware_auto_tf2/tf2_autoware_auto_msgs.h>

#include <boost/assert.hpp>
#include <boost/assign/list_of.hpp>
#include <boost/format.hpp>
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/linestring.hpp>
#include <boost/geometry/geometries/point_xy.hpp>

#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>

#include "cs/CSClient.h"
#include "cs/CSTypes.h"

#include <transform_frame_ac/tf2_eigen/tf2_eigen.h>
// #include <cs_wrapper/cs_wrapper.h>
#include "time_utils/time_utils.h"

#include <algorithm>
#include <functional>
#include <limits>
#include <memory>
#include <string>

#define EIGEN_MPL2_ONLY
#include <Eigen/Core>
#include <Eigen/Geometry>

using namespace migration_utils;
using namespace transform_frame_ac;

namespace surround_obstacle_checker
{

namespace bg = boost::geometry;
using Point2d = bg::model::d2::point_xy<double>;
using Polygon2d = bg::model::polygon<Point2d>;
using tier4_autoware_utils::createPoint;
using tier4_autoware_utils::pose2transform;

namespace
{
std::string jsonDumpsPose(const AC_ROS::geometry_msgs::msg::Pose & pose)
{
  const std::string json_dumps_pose =
    (boost::format(
       R"({"position":{"x":%lf,"y":%lf,"z":%lf},"orientation":{"w":%lf,"x":%lf,"y":%lf,"z":%lf}})") %
     pose.position.x % pose.position.y % pose.position.z % pose.orientation.w % pose.orientation.x %
     pose.orientation.y % pose.orientation.z)
      .str();
  return json_dumps_pose;
}

ACRT::diagnostic_msgs::msg::DiagnosticStatus makeStopReasonDiag(
  const std::string no_start_reason, const AC_ROS::geometry_msgs::msg::Pose & stop_pose)
{
  ACRT::diagnostic_msgs::msg::DiagnosticStatus no_start_reason_diag;
  AC_ROS::diagnostic_msgs::msg::KeyValue no_start_reason_diag_kv;
  no_start_reason_diag.level = AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK;
  no_start_reason_diag.name = "no_start_reason";
  no_start_reason_diag.message = no_start_reason;
  no_start_reason_diag_kv.key = "no_start_pose";
  no_start_reason_diag_kv.value = jsonDumpsPose(stop_pose);
  no_start_reason_diag.values.push_back(no_start_reason_diag_kv);
  return no_start_reason_diag;
}

AC_ROS::geometry_msgs::msg::Point32 createPoint32(const double x, const double y, const double z)
{
  AC_ROS::geometry_msgs::msg::Point32 p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p;
}

Polygon2d createObjPolygon(
  const AC_ROS::geometry_msgs::msg::Pose & pose, const AC_ROS::geometry_msgs::msg::Polygon & footprint)
{
  AC_ROS::geometry_msgs::msg::Polygon transformed_polygon{};
  AC_ROS::geometry_msgs::msg::TransformStamped geometry_tf{};
  geometry_tf.transform = pose2transform(pose);
  tf2::doTransform(footprint, transformed_polygon, geometry_tf);

  Polygon2d object_polygon;
  for (const auto & p : transformed_polygon.points) {
    object_polygon.outer().push_back(Point2d(p.x, p.y));
  }

  bg::correct(object_polygon);

  return object_polygon;
}

Polygon2d createObjPolygon(
  const AC_ROS::geometry_msgs::msg::Pose & pose, const AC_ROS::geometry_msgs::msg::Vector3 & size)
{
  const double & length_m = size.x / 2.0;
  const double & width_m = size.y / 2.0;

  AC_ROS::geometry_msgs::msg::Polygon polygon{};

  polygon.points.push_back(createPoint32(length_m, -width_m, 0.0));
  polygon.points.push_back(createPoint32(length_m, width_m, 0.0));
  polygon.points.push_back(createPoint32(-length_m, width_m, 0.0));
  polygon.points.push_back(createPoint32(-length_m, -width_m, 0.0));

  return createObjPolygon(pose, polygon);
}

Polygon2d createSelfPolygon(const VehicleInfo & vehicle_info)
{
  const double & front_m = vehicle_info.max_longitudinal_offset_m;
  const double & width_left_m = vehicle_info.max_lateral_offset_m;
  const double & width_right_m = vehicle_info.min_lateral_offset_m;
  const double & rear_m = vehicle_info.min_longitudinal_offset_m;

  Polygon2d ego_polygon;

  ego_polygon.outer().push_back(Point2d(front_m, width_left_m));
  ego_polygon.outer().push_back(Point2d(front_m, width_right_m));
  ego_polygon.outer().push_back(Point2d(rear_m, width_right_m));
  ego_polygon.outer().push_back(Point2d(rear_m, width_left_m));

  bg::correct(ego_polygon);

  return ego_polygon;
}
}  // namespace

//Initialize the runnable instance when it starts
bool Surround_obstacle_checker::init() noexcept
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

    // Stop Checker
    vehicle_stop_checker_ = std::make_unique<VehicleStopChecker>();
    auto ret = Surround_obstacle_checkerBase::init();
    if (!ret)
    {
        ErrorLog("Surround_obstacle_checker runnable init failure !");
        return false;
    }

    // TODO: add other init code here by need
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");
    
    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("Surround_obstacle_checker init, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("Surround_obstacle_checker init, cs is already");
    }
    else
    {
        WarnLog("Surround_obstacle_checker init, cs init fail : %d", (int)result);
    }
    
    // Parameters
    {
        #define PARAM_SPACE "planning__surround_obstacle_checker"
        auto & p = node_param_;
        acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "use_pointcloud"});
        p.use_pointcloud = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "use_dynamic_object"});
        p.use_dynamic_object = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "surround_check_distance"});
        p.surround_check_distance = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "surround_check_recover_distance"});
        p.surround_check_recover_distance = csValue;

        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "state_clear_time"});
        p.state_clear_time = csValue;
        
        csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "publish_debug_footprints"});
        p.publish_debug_footprints = csValue;
    }

    vehicle_info_ = vehicle_info_util::VehicleInfoUtil().getVehicleInfo();
    initTimer(100, 0);

    // Debug
    auto const self_polygon = createSelfPolygon(vehicle_info_);
    odometry_ptr_ = std::make_shared<ACRT::nav_msgs::msg::Odometry>();

     // Initializer of SurroundObstacleCheckerDebugNode
    debug_ptr_ = startModule<SurroundObstacleCheckerDebugNode>(self_polygon, 
        vehicle_info_.max_longitudinal_offset_m, node_param_.surround_check_distance,
        node_param_.surround_check_recover_distance, odometry_ptr_->pose.pose);
    bool debug_ptr_flag = true;
    debug_ptr_flag = debug_ptr_flag && (debug_ptr_ != nullptr);
    {
        auto configModule = getModule<module::ConfigurationModule>();
        auto spec
            = configModule->getServiceSpecification("virtual_wall_pub",
                module::ConfigurationModule::ServiceRole::Server);
        InfoLog("SurroundObstacleCheckerDebugNode provider spec is %s.", spec);
        debug_ptr_flag = debug_ptr_flag && (debug_ptr_->initVirtualWallPub(spec));

        spec = configModule->getServiceSpecification("marker_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("SurroundObstacleCheckerDebugNode provider spec is %s.", spec);
        debug_ptr_flag = debug_ptr_flag && (debug_ptr_->initMarkerPub(spec));

        spec = configModule->getServiceSpecification("stop_reasons_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("SurroundObstacleCheckerDebugNode provider spec is %s.", spec);
        debug_ptr_flag = debug_ptr_flag && (debug_ptr_->initStopReasonsPub(spec));
        
        spec = configModule->getServiceSpecification("footprint_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("SurroundObstacleCheckerDebugNode provider spec is %s.", spec);
        debug_ptr_flag = debug_ptr_flag && (debug_ptr_->initFootprintPub(spec));

        spec = configModule->getServiceSpecification("footprint_offset_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("SurroundObstacleCheckerDebugNode provider spec is %s.", spec);
        debug_ptr_flag = debug_ptr_flag && (debug_ptr_->initFootprintOffsetPub(spec));

        spec = configModule->getServiceSpecification("footprint_recover_offset_pub",
            module::ConfigurationModule::ServiceRole::Server);
        InfoLog("SurroundObstacleCheckerDebugNode provider spec is %s.", spec);
        debug_ptr_flag = debug_ptr_flag && (debug_ptr_->initFootprintRecoverOffsetPub(spec));
    }
    if (!debug_ptr_flag)
    {
        ErrorLog("SurroundObstacleCheckerDebugNode init failure.");
        return false;
    }

    tf_listener_ = startModule<transform_frame_ac::tf2_acos::TransformListener>(domain_id);
    if (!tf_listener_)
    {
        ErrorLog("TransformListener init failure.");
        return false;
    }

    return true;
}

void Surround_obstacle_checker::onTimer(const core::ContextInfo& context, services::Timer::CycleId cycle)
{
    if (!odometry_ptr_) {
        WarnLogThrottle(5000 /* ms */, "waiting for current velocity...");
        return;
    }

    if (node_param_.publish_debug_footprints) {
        debug_ptr_->publishFootprints();
    }

    if (node_param_.use_pointcloud && !pointcloud_ptr_) {
        WarnLogThrottle(5000 /* ms */, "waiting for pointcloud info...");
        return;
    }

    if (node_param_.use_dynamic_object && !object_ptr_) {
        WarnLogThrottle(5000 /* ms */, "waiting for dynamic object info...");
        return;
    }

    const auto nearest_obstacle = getNearestObstacle();
    const auto is_vehicle_stopped = vehicle_stop_checker_->isVehicleStopped();

    switch (state_) {
        case State::PASS: {
            const auto is_obstacle_found =
                !nearest_obstacle ? false
                                : nearest_obstacle.get().first < node_param_.surround_check_distance;

            if (!isStopRequired(is_obstacle_found, is_vehicle_stopped)) {
                break;
            }

            state_ = State::STOP;

            auto velocity_limit = std::make_shared<VelocityLimit>();
            velocity_limit->stamp = getTimeStampNow();
            velocity_limit->max_velocity = 0.0;
            velocity_limit->use_constraints = false;
            velocity_limit->sender = "surround_obstacle_checker";

            m_max_velocity_candidates_pubProvider.sendEvent(velocity_limit.get());

            // do not start when there is a obstacle near the ego vehicle.
            WarnLog("do not start because there is obstacle near the ego vehicle.");

            break;
        }

        case State::STOP: {
            const auto is_obstacle_found =
                !nearest_obstacle
                ? false
                : nearest_obstacle.get().first < node_param_.surround_check_recover_distance;

            if (isStopRequired(is_obstacle_found, is_vehicle_stopped)) {
                break;
            }

            state_ = State::PASS;

            auto velocity_limit_clear_command = std::make_shared<VelocityLimitClearCommand>();
            velocity_limit_clear_command->stamp = getTimeStampNow();
            velocity_limit_clear_command->command = true;
            velocity_limit_clear_command->sender = "surround_obstacle_checker";

            m_clear_velocity_limit_pubProvider.sendEvent(velocity_limit_clear_command.get());

            break;
        }

        default:
        break;
    }

    if (nearest_obstacle) {
        debug_ptr_->pushObstaclePoint(nearest_obstacle.get().second, PointType::NoStart);
    }

    ACRT::diagnostic_msgs::msg::DiagnosticStatus no_start_reason_diag;
    if (state_ == State::STOP) {
        debug_ptr_->pushPose(odometry_ptr_->pose.pose, PoseType::NoStart);
        no_start_reason_diag = makeStopReasonDiag("obstacle", odometry_ptr_->pose.pose);
    }

    m_no_start_reason_pubProvider.sendEvent(&no_start_reason_diag);
    debug_ptr_->publish();
}

boost::optional<Obstacle> Surround_obstacle_checker::getNearestObstacle() const
{
    boost::optional<Obstacle> nearest_pointcloud{boost::none};
    boost::optional<Obstacle> nearest_object{boost::none};

    if (node_param_.use_pointcloud) {
        nearest_pointcloud = getNearestObstacleByPointCloud();
    }

    if (node_param_.use_dynamic_object) {
        nearest_object = getNearestObstacleByDynamicObject();
    }

    if (!nearest_pointcloud && !nearest_object) {
        return {};
    }

    if (!nearest_pointcloud) {
        return nearest_object;
    }

    if (!nearest_object) {
        return nearest_pointcloud;
    }

    return nearest_pointcloud.get().first < nearest_object.get().first ? nearest_pointcloud
                                                                        : nearest_object;
}

boost::optional<Obstacle> Surround_obstacle_checker::getNearestObstacleByPointCloud() const
{
    /*
    原生ros2实现中，查询的坐标为pointcloud_ptr_->header.frame_id到base_link的转换；
    经过确认该点云输入的坐标系其实也为base_link，故原生节点中的转换是多余的；
    如果后续流水线中，点云坐标系为map，则需要进行转换
    */

    pcl::PointCloud<pcl::PointXYZ> transformed_pointcloud;
    pcl::fromROSMsg(*pointcloud_ptr_, transformed_pointcloud);

    AC_ROS::geometry_msgs::msg::Point nearest_point;
    auto minimum_distance = std::numeric_limits<double>::max();

    const auto ego_polygon = createSelfPolygon(vehicle_info_);

    for (const auto & p : transformed_pointcloud) {
        Point2d boost_point(p.x, p.y);

        const auto distance_to_object = bg::distance(ego_polygon, boost_point);

        if (distance_to_object < minimum_distance) {
            nearest_point = createPoint(p.x, p.y, p.z);
            minimum_distance = distance_to_object;
        }
    }

    return std::make_pair(minimum_distance, nearest_point);
}

boost::optional<Obstacle> Surround_obstacle_checker::getNearestObstacleByDynamicObject() const
{
    // object_ptr_->header.frame_id是map，根据后续调用关系，这里的转换其实就是全局定位信息。
    const auto transform_stamped = tf_listener_->getTransformFromBaselinkToGlobal(
                                                object_ptr_->header.stamp, 0.5);

    AC_ROS::geometry_msgs::msg::Point nearest_point;
    auto minimum_distance = std::numeric_limits<double>::max();

    if (!transform_stamped) {
        return {};
    }

    tf2::Transform tf_src2target;
    tf2::fromMsg(transform_stamped.get().transform, tf_src2target);

    const auto ego_polygon = createSelfPolygon(vehicle_info_);

    for (const auto & object : object_ptr_->objects) {
        if(!object.classification.empty()){
            const uint8_t label = object.classification[0].label;
            if(label == 8){ // 标签8表示可忽略的障碍物
                // InfoLog("Skipping obstacle with OBSTACLE_WALL label");
                continue;
            }
        }
        const auto & object_pose = object.kinematics.initial_pose_with_covariance.pose;

        tf2::Transform tf_src2object;
        tf2::fromMsg(object_pose, tf_src2object);

        // 得到的是全局定位信息，这里取逆变换，即把全局障碍物信息转换到base_link坐标系下
        AC_ROS::geometry_msgs::msg::Pose transformed_object_pose;
        tf2::toMsg(tf_src2target.inverse() * tf_src2object, transformed_object_pose);

        const auto object_polygon =
        object.shape.type == Shape_Constants::POLYGON
            ? createObjPolygon(transformed_object_pose, object.shape.footprint)
            : createObjPolygon(transformed_object_pose, object.shape.dimensions);

        const auto distance_to_object = bg::distance(ego_polygon, object_polygon);

        if (distance_to_object < minimum_distance) {
        nearest_point = object_pose.position;
        minimum_distance = distance_to_object;
        }
    }

    return std::make_pair(minimum_distance, nearest_point);
}

bool Surround_obstacle_checker::isStopRequired(
  const bool is_obstacle_found, const bool is_vehicle_stopped)
{
    if (!is_vehicle_stopped) {
        return false;
    }

    if (is_obstacle_found) {
        last_obstacle_found_time_ = 
            std::make_shared<const AC_ROS::builtin_interfaces::msg::Time>(getTimeStampNow());
        return true;
    }

    if (state_ != State::STOP) {
        return false;
    }

    // Keep stop state
    if (last_obstacle_found_time_) {
        const auto elapsed_time = getDuration(getTimeStampNow(), *last_obstacle_found_time_);
        if (getSecFromDuration(elapsed_time) <= node_param_.state_clear_time) {
            return true;
        }
    }

    last_obstacle_found_time_ = {};
    return false;
}

void Surround_obstacle_checker::initTimer(const int &period_ms, const int &delay)
{
    timer_.create(*this,
        std::chrono::milliseconds(period_ms),
        utils::FunctionBuilder(&Surround_obstacle_checker::onTimer, *this));
    timer_.startAfter(std::chrono::seconds(delay));
}


//Export the runnable(Surround_obstacle_checker) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Surround_obstacle_checker)


} // namespace surround_obstacle_checker
