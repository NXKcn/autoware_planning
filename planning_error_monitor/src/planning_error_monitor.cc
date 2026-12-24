#include "planning_error_monitor.h"
#include <chrono>
#include <cmath>
#include <regex>
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/utils/Json.h"

namespace wch_design
{
namespace planning_diagnostics
{
Planning_error_monitor::Planning_error_monitor(
    acfw::rte::exec::Runnable::RunnableId runnableId,
    std::string runnableConfig)
    : Planning_error_monitorBase(runnableId, runnableConfig)
    , updater_(*this)
    , current_trajectory_(std::make_shared<Trajectory>())
{
}

// Initialize the runnable instance when it starts
bool Planning_error_monitor::init() noexcept
{
    // Read domain_id from configuration
    auto configModule = getModule<module::ConfigurationModule>();
    auto parameters_ = configModule->parameters();
    std::string err;
    auto res_json = acfw::rte::utils::Json::parse(parameters_, err);
    auto domain_params = res_json["domain"];
    if (domain_params.isNull()) {
        ErrorLog("parameters_: domain is null. Using domain_id 0");
        domain_id_ = 0;
    } else {
        domain_id_ = static_cast<int>(domain_params.numberValue());
        InfoLog("Using domain_id: %d", domain_id_);
    }

    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");

    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("Planning_error_monitor init, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("Planning_error_monitor init, cs is already");
    }
    else
    {
        WarnLog("Planning_error_monitor init, cs init fail : %d", (int)result);
    }
    // parameter init
    error_interval_ = paramClient.get({CS_LOADER_SPACE, "error_interval"});
    error_curvature_ = paramClient.get({CS_LOADER_SPACE, "error_curvature"});
    error_sharp_angle_ = paramClient.get({CS_LOADER_SPACE, "error_sharp_angle"});
    ignore_too_close_points_ = paramClient.get({CS_LOADER_SPACE, "ignore_too_close_points"});
    error_max_acceleration_ = paramClient.get({CS_LOADER_SPACE, "error_max_acceleration"});
    error_min_acceleration_ = paramClient.get({CS_LOADER_SPACE, "error_min_acceleration"});
    max_cumulative_distance_ = paramClient.get({CS_LOADER_SPACE, "max_cumulative_distance"});

    // Call initTrajSub and initDebugVizPub directly instead of calling base init
    if (!initTrajSub())
    {
        ErrorLog("failed to init TrajSub");
        return false;
    }
    if (!initDebugVizPub())
    {
        ErrorLog("failed to init DebugVizPub");
        return false;
    }

    // Start the services
    if (acfw::cm::Result::OK != m_traj_sub_Consumer.start())
    {
        ErrorLog("failed to start TrajSub");
        return false;
    }
    if (acfw::cm::Result::OK != m_debug_viz_pub_Provider.start())
    {
        ErrorLog("failed to start DebugVizPub");
        return false;
    }

    auto ret = true;
    if (!ret)
    {
        ErrorLog("Planning_error_monitor runnable init failure !");
        return false;
    }

    using std::placeholders::_1;
    using std::chrono_literals::operator""ms;

    if (!updater_.init())
    {
        ErrorLog("Planning_error_monitor updater_ init failure !");
        return false;
    }

    updater_.setHardwareID("planning_error_monitor");

    updater_.add("trajectory_point_validation", this,
        &Planning_error_monitor::onTrajectoryPointValueChecker);
    updater_.add("trajectory_interval_validation", this,
        &Planning_error_monitor::onTrajectoryIntervalChecker);
    updater_.add("trajectory_curvature_validation", this,
        &Planning_error_monitor::onTrajectoryCurvatureChecker);
    updater_.add("trajectory_relative_angle_validation", this,
        &Planning_error_monitor::onTrajectoryRelativeAngleChecker);
    updater_.add("trajectory_acceleration_validation", this,
        &Planning_error_monitor::onTrajectoryAccelerationChecker);

    // Start timer
    const auto period_ms = 100;
    if (!initTimer(period_ms, 0))
    {
        ErrorLog("failed to init timer");
        return false;
    }

    return true;
}

void Planning_error_monitor::onTimer(const core::ContextInfo& context,
    services::Timer::CycleId cycle)
{
    updater_.force_update();

    auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(
        &m_debug_viz_pub_Provider);
    debug_marker_.publish(*event);
    m_debug_viz_pub_Provider.sendEvent(event);
    ACRT::visualization_msgs::msg::MarkerArray::free(
        event, &m_debug_viz_pub_Provider);
}

bool Planning_error_monitor::initTimer(const int& period_ms, const int& delay)
{
    timer_.create(*this,
        std::chrono::milliseconds(period_ms),
        utils::FunctionBuilder(&Planning_error_monitor::onTimer, *this));
    timer_.startAfter(std::chrono::seconds(delay));

    return true;
}

void Planning_error_monitor::onTrajectoryPointValueChecker(
    DiagnosticStatusWrapper& stat)
{
    if (!current_trajectory_)
    {
        stat.summary(
            AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK,
            "No trajectory message was set.");
        return;
    }

    std::string error_msg;
    const auto diag_level
        = checkTrajectoryPointValue(*current_trajectory_, error_msg)
        ? AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK
        : AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::ERROR;
    stat.summary(diag_level, error_msg);
}

void Planning_error_monitor::onTrajectoryIntervalChecker(
    DiagnosticStatusWrapper& stat)
{
    if (!current_trajectory_)
    {
        stat.summary(
            AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK,
            "No trajectory message was set.");
        return;
    }

    std::string error_msg;
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "error_interval"});
    error_interval_ = csValue;
    const auto diag_level = checkTrajectoryInterval(*current_trajectory_,
                                error_interval_,
                                error_msg,
                                debug_marker_)
        ? AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK
        : AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::ERROR;
    stat.summary(diag_level, error_msg);
}

void Planning_error_monitor::onTrajectoryCurvatureChecker(
    DiagnosticStatusWrapper& stat)
{
    if (!current_trajectory_)
    {
        stat.summary(
            AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK,
            "No trajectory message was set.");
        return;
    }

    std::string error_msg;
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "error_curvature"});
    error_curvature_ = csValue;
    const auto diag_level = checkTrajectoryCurvature(*current_trajectory_,
                                error_curvature_,
                                max_cumulative_distance_,
                                error_msg,
                                debug_marker_)
        ? AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK
        : AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::ERROR;
    stat.summary(diag_level, error_msg);
}

void Planning_error_monitor::onTrajectoryRelativeAngleChecker(
    DiagnosticStatusWrapper& stat)
{
    if (!current_trajectory_)
    {
        stat.summary(
            AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK,
            "No trajectory message was set.");
        return;
    }

    std::string error_msg;
    acfw::cs::client::CSValue csValue1 = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "error_sharp_angle"});
    error_sharp_angle_ = csValue1;
    acfw::cs::client::CSValue csValue2 = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "ignore_too_close_points"});
    ignore_too_close_points_ = csValue2;
    const auto diag_level = checkTrajectoryRelativeAngle(*current_trajectory_,
                                error_sharp_angle_,
                                ignore_too_close_points_,
                                error_msg,
                                debug_marker_)
        ? AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK
        : AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::ERROR;
    stat.summary(diag_level, error_msg);
}

//Vmax amax
void Planning_error_monitor::onTrajectoryAccelerationChecker(
    DiagnosticStatusWrapper& stat)
{
    if (!current_trajectory_)
    {
        stat.summary(
            AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK,
            "No trajectory message was set.");
        return;
    }

    std::string error_msg;
    const auto diag_level = checkTrajectoryAcceleration(*current_trajectory_,
                                error_max_acceleration_,
                                error_min_acceleration_,
                                error_msg)
        ? AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::OK
        : AC_ROS::diagnostic_msgs::msg::DiagnosticStatus_Constants::ERROR;
    stat.summary(diag_level, error_msg);
}

bool Planning_error_monitor::checkTrajectoryAcceleration(const Trajectory& traj,
    const double max_acceleration_threshold,
    const double min_acceleration_threshold,
    std::string& error_msg)
{
    error_msg = "This trajectory's acceleration is within the expected range";

    // We need at least two points to compute acceleration
    const size_t acceleration_points_num = 2;
    if (traj.points.size() < acceleration_points_num)
    {
        return true;
    }

    for (size_t p1_id = 0; p1_id <= traj.points.size() - acceleration_points_num; ++p1_id)
    {
        //Get Point1
        const auto& p1 = traj.points.at(p1_id).pose.position;
        
        //Get Point2
        const auto& p2 = traj.points.at(p1_id + 1).pose.position;
        
        // ignore invert driving direction
        if (traj.points.at(p1_id).longitudinal_velocity_mps < 0
            || traj.points.at(p1_id + 1).longitudinal_velocity_mps < 0)
        {
            continue;
        }

        const double x = p2.x - p1.x;
        const double y = p2.y - p1.y;
        const double s = std::hypot(x, y);
        const double a1 = traj.points.at(p1_id).acceleration_mps2;
        const double a2 = traj.points.at(p1_id + 1).acceleration_mps2;
        const double max_dist = 1.0;
        
        //skip too close points case 30
        if (s > max_dist)
        {
            continue;
        }
        // amin<a1<amax
        if (a1 > max_acceleration_threshold || a1 < min_acceleration_threshold ||
             a2 > max_acceleration_threshold || a2 < min_acceleration_threshold)
        {
            InfoLogThrottle(5000, "This trajectory's acceleration is out of the expected range, a1: %f, a2: %f", a1, a2);
            error_msg = "This trajectory's acceleration is out of the expected range";
            return false;
        }
    }
    return true;
}

bool Planning_error_monitor::checkTrajectoryPointValue(const Trajectory& traj,
    std::string& error_msg)
{
    error_msg = "This Trajectory doesn't have any invalid values";
    for (const auto& p : traj.points)
    {
        if (!checkFinite(p))
        {
            error_msg = "This trajectory has an infinite value";
            return false;
        }
    }
    return true;
}

bool Planning_error_monitor::checkFinite(const TrajectoryPoint& point)
{
    const auto& o = point.pose.orientation;
    const auto& p = point.pose.position;
    const auto& v = point.longitudinal_velocity_mps;
    const auto& w = point.heading_rate_rps;
    const auto& a = point.acceleration_mps2;

    const bool quat_result = std::isfinite(o.x) && std::isfinite(o.y)
        && std::isfinite(o.z) && std::isfinite(o.w);
    const bool p_result
        = std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
    const bool v_result = std::isfinite(v);
    const bool w_result = std::isfinite(w);
    const bool a_result = std::isfinite(a);

    return quat_result && p_result && v_result && w_result && a_result;
}

bool Planning_error_monitor::checkTrajectoryInterval(const Trajectory& traj,
    const double& interval_threshold,
    std::string& error_msg,
    Planning_error_monitor_debug& debug_marker)
{
    error_msg = "Trajectory Interval Length is within the expected range";
    debug_marker.clearPoseMarker("trajectory_interval");
    for (size_t i = 1; i < traj.points.size(); ++i)
    {
        double ds = calcDistance2d(traj.points.at(i), traj.points.at(i - 1));

        if (ds > interval_threshold)
        {
            error_msg
                = "Trajectory Interval Length is longer than the expected "
                  "range";
            debug_marker.pushPoseMarker(
                traj.points.at(i - 1).pose, "trajectory_interval");
            debug_marker.pushPoseMarker(
                traj.points.at(i).pose, "trajectory_interval");
            return false;
        }
    }
    return true;
}

bool Planning_error_monitor::checkTrajectoryRelativeAngle(
    const Trajectory& traj,
    const double angle_threshold,
    const double min_dist_threshold,
    std::string& error_msg,
    Planning_error_monitor_debug& debug_marker)
{
    error_msg = "This trajectory's relative angle is within the expected range";
    debug_marker.clearPoseMarker("trajectory_relative_angle");

    // We need at least three points to compute relative angle
    const size_t relative_angle_points_num = 3;
    if (traj.points.size() < relative_angle_points_num)
    {
        return true;
    }

    for (size_t p1_id = 0;
        p1_id <= traj.points.size() - relative_angle_points_num;
        ++p1_id)
    {
        // Get Point1
        const auto& p1 = traj.points.at(p1_id).pose.position;

        // Get Point2
        const auto& p2 = traj.points.at(p1_id + 1).pose.position;

        // Get Point3
        const auto& p3 = traj.points.at(p1_id + 2).pose.position;

        // ignore invert driving direction
        if (traj.points.at(p1_id).longitudinal_velocity_mps < 0
            || traj.points.at(p1_id + 1).longitudinal_velocity_mps < 0
            || traj.points.at(p1_id + 2).longitudinal_velocity_mps < 0)
        {
            continue;
        }

        // convert to p1 coordinate
        const double x3 = p3.x - p1.x;
        const double x2 = p2.x - p1.x;
        const double y3 = p3.y - p1.y;
        const double y2 = p2.y - p1.y;

        // skip too close points case
        if (std::hypot(x3, y3) < min_dist_threshold
            || std::hypot(x2, y2) < min_dist_threshold)
        {
            continue;
        }

        // calculate relative angle of vector p3 based on p1p2 vector
        const double th  = std::atan2(y2, x2);
        const double th2 = std::atan2(-x3 * std::sin(th) + y3 * std::cos(th),
            x3 * std::cos(th) + y3 * std::sin(th));
        if (std::abs(th2) > angle_threshold)
        {
            error_msg
                = "This Trajectory's relative angle has larger value than the "
                  "expected value";
            // std::cout << error_msg << std::endl;
            debug_marker.pushPoseMarker(
                traj.points.at(p1_id).pose, "trajectory_relative_angle", 0);
            debug_marker.pushPoseMarker(
                traj.points.at(p1_id + 1).pose, "trajectory_relative_angle", 1);
            debug_marker.pushPoseMarker(
                traj.points.at(p1_id + 2).pose, "trajectory_relative_angle", 2);
            return false;
        }
    }
    return true;
}
bool Planning_error_monitor::checkTrajectoryCurvature(const Trajectory& traj,
    const double& curvature_threshold,
    const double& distance_threshold,
    std::string& error_msg,
    Planning_error_monitor_debug& debug_marker)
{
    error_msg = "This trajectory's curvature is within the expected range";
    debug_marker.clearPoseMarker("trajectory_curvature");

    // We need at least three points to compute curvature
    if (traj.points.size() < 3)
    {
        return true;
    }
    auto max_distance = distance_threshold;

    constexpr double points_distance = 0.2;
    const auto isValidDistance
        = [points_distance](const auto& p1, const auto& p2) {
              return calcDistance2d(p1, p2) >= points_distance;
          };

    double cumulative_distance = 0.0;

    for (size_t p1_id = 0; p1_id < traj.points.size() - 2; ++p1_id)
    {
        // Get Point1
        const auto p1 = traj.points.at(p1_id).pose.position;

        // Get Point2
        const auto p2_id = getIndexAfterDistance(traj, p1_id, points_distance);
        const auto p2    = traj.points.at(p2_id).pose.position;

        // Get Point3
        const auto p3_id = getIndexAfterDistance(traj, p2_id, points_distance);
        const auto p3    = traj.points.at(p3_id).pose.position;

        // no need to check for pi, since there is no point with
        // "points_distance" from p1.
        if (p1_id == p2_id || p1_id == p3_id || p2_id == p3_id)
        {
            break;
        }
        if (!isValidDistance(p1, p2) && !isValidDistance(p1, p3)
            && !isValidDistance(p2, p3))
        {
            break;
        }

        const double curvature = calcCurvature(p1, p2, p3);

        if (std::fabs(curvature) > curvature_threshold)
        {
            error_msg
                = "This Trajectory's curvature has larger value than the "
                  "expected value";
            debug_marker.pushPoseMarker(
                traj.points.at(p1_id).pose, "trajectory_curvature");
            debug_marker.pushPoseMarker(
                traj.points.at(p2_id).pose, "trajectory_curvature");
            debug_marker.pushPoseMarker(
                traj.points.at(p3_id).pose, "trajectory_curvature");
            return false;
        }

        cumulative_distance += calcDistance2d(p1, p2);
        if (cumulative_distance >= max_distance)
        {
            break;
        }
    }
    return true;
}

size_t Planning_error_monitor::getIndexAfterDistance(const Trajectory& traj,
    const size_t curr_id,
    const double distance)
{
    // Get Current Trajectory Point
    const TrajectoryPoint& curr_p = traj.points.at(curr_id);

    size_t target_id        = curr_id;
    double current_distance = 0.0;
    for (size_t traj_id = curr_id + 1; traj_id < traj.points.size(); ++traj_id)
    {
        current_distance = calcDistance2d(traj.points.at(traj_id), curr_p);
        if (current_distance >= distance)
        {
            target_id = traj_id;
            break;
        }
    }

    return target_id;
}

// It will be called when the state of the service is changed
void Planning_error_monitor::onTrajSubState(const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Planning_error_monitorBase::onTrajSubState(ctx, state);
}

// It will be called when the message of the service is received
void Planning_error_monitor::onTrajSubEvent(const core::ContextInfo&,
    const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event)
{
    current_trajectory_->header = event->header;
    current_trajectory_->points = event->points;
}

// It will be called when the body context is initialized
bool Planning_error_monitor::initTrajSub()
{
    using namespace acfw::rte;

    // Determine topic based on run_mode
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "run_mode"});
    run_mode_ = static_cast<acfw::cs::client::String>(csValue);

    std::string topic;
    if (run_mode_ == "avoidance")
    {
        topic = "rt/planning/scenario_planning/lane_driving/motion_planning/obstacle_avoidance_planner/trajectory";
    }
    else if (run_mode_ == "surround_obstacle")
    {
        topic = "rt/planning/scenario_planning/lane_driving/motion_planning/surround_obstacle_checker/trajectory";
    }
    else if (run_mode_ == "obstacle_stop")
    {
        topic = "rt/planning/scenario_planning/lane_driving/trajectory";
    }
    else
    {
        topic = "rt/planning/scenario_planning/trajectory";
    }

    // Build spec with JSON
    const char* spec_template = R"({
        "name": "traj_sub_",
        "role": "client",
        "type": "ACRT::autoware_auto_planning_msgs::msg::Trajectory",
        "class": "event",
        "endpoints": [{
            "type": "dds",
            "config": {
                "topic": "",
                "domain": 0
            }
        }]
    })";

    std::string err;
    auto original = utils::Json::parse(spec_template, err);
    if (!err.empty()) {
        ErrorLog("Failed to parse TrajSub JSON spec: %s", err.c_str());
        return false;
    }

    auto root = original.objectItems();
    auto endpoints = root["endpoints"].arrayItems();

    if (!endpoints.empty()) {
        utils::Json::Array newEndpoints;
        for (auto& endpoint : endpoints) {
            utils::Json::Object newEndpoint;
            newEndpoint["type"] = endpoint["type"];
            utils::Json::Object newEndpoint_config;

            newEndpoint_config["topic"] = topic;
            newEndpoint_config["domain"] = domain_id_;

            newEndpoint["config"] = std::move(newEndpoint_config);
            newEndpoints.push_back(std::move(newEndpoint));
        }
        root["endpoints"] = newEndpoints;
    }

    std::string spec = utils::Json(root).dump();
    InfoLog("consumer spec is %s.", spec.c_str());
    auto res = m_traj_sub_Consumer.create(spec.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_traj_sub_Consumer.enableStateInSchedule();
        m_traj_sub_Consumer.enablePolicy(comm::DispatchPolicy::Default);
        m_traj_sub_Consumer.setPriority(comm::Priority::Medium);
        m_traj_sub_Consumer.setWeight(1);
        m_traj_sub_Consumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(
                &Planning_error_monitor::onTrajSubState, *this));
        m_traj_sub_Consumer.registerHandler<
            ACRT::autoware_auto_planning_msgs::msg::Trajectory>(
            utils::FunctionBuilder(
                &Planning_error_monitor::onTrajSubEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

// It will be called when the state of the service is changed
void Planning_error_monitor::onDebugVizPubState(const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    Planning_error_monitorBase::onDebugVizPubState(ctx, state);
}

// It will be called when the body context is initialized
bool Planning_error_monitor::initDebugVizPub()
{
    auto ret = Planning_error_monitorBase::initDebugVizPub();

    // For example, following code needs to be moved to appropriate place based
    // on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(
        &m_debug_viz_pub_Provider);
    m_debug_viz_pub_Provider.sendEvent(event);
    ACRT::visualization_msgs::msg::MarkerArray::free(
        event, &m_debug_viz_pub_Provider);
#endif

    return ret;
}

// Export the runnable(Planning_error_monitor) definition for external loader
EXPORT_RUNNABLE_DEFINITION(Planning_error_monitor)

}  // namespace planning_diagnostics
}  // namespace wch_design
