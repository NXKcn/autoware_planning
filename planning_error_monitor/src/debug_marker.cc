#include "debug_marker.h"

#include <tier4_autoware_utils/tier4_autoware_utils.h>

#include <memory>
#include <string>
#include <vector>

Planning_error_monitor_debug::Planning_error_monitor_debug()
{
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");
    
    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("Planning_error_monitor_debug constructor, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("Planning_error_monitor_debug constructor, cs is already");
    }
    else
    {
        WarnLog("Planning_error_monitor_debug constructor, cs init fail : %d", (int)result);
    }
}

void Planning_error_monitor_debug::pushPoseMarker(
    const AC_ROS::geometry_msgs::msg::Pose& pose,
    const std::string& ns,
    int id)
{
    // append arrow marker
    AC_ROS::visualization_msgs::msg::Marker marker{};
    marker.header.frame_id = "map";
    marker.header.stamp    = migration_utils::getTimeStampNow();
    marker.ns              = ns;
    marker.id              = getMarkerId(ns);
    marker.lifetime        = migration_utils::getDurationFromSec(0.2);
    marker.type   = AC_ROS::visualization_msgs::msg::Marker_Constants::ARROW;
    marker.action = AC_ROS::visualization_msgs::msg::Marker_Constants::ADD;
    marker.pose   = pose;
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "marker_scale"});
    marker_scale_ = csValue;
    marker.scale
        = tier4_autoware_utils::createMarkerScale(0.2 * marker_scale_,
            0.1 * marker_scale_,
            0.3 * marker_scale_);
    if (id == 0)  // Red
    {
        marker.color
            = tier4_autoware_utils::createMarkerColor(1.0, 0.0, 0.0, 0.999);
    }
    if (id == 1)  // Green
    {
        marker.color
            = tier4_autoware_utils::createMarkerColor(0.0, 1.0, 0.0, 0.999);
    }
    if (id == 2)  // Blue
    {
        marker.color
            = tier4_autoware_utils::createMarkerColor(0.0, 0.0, 1.0, 0.999);
    }
    marker_array_.markers.push_back(marker);
}

void Planning_error_monitor_debug::clearPoseMarker(const std::string& ns)
{
    clearMarkerId(ns);

    if (marker_array_.markers.empty())
    {
        return;
    }

    for (int i = static_cast<int>(marker_array_.markers.size()) - 1; i >= 0;
        i--)
    {
        if (marker_array_.markers.at(i).ns == ns)
        {
            // clear markers with the namespace "ns"
            marker_array_.markers.erase(marker_array_.markers.begin() + i);
        }
    }
}

void Planning_error_monitor_debug::publish(
    ACRT::visualization_msgs::msg::MarkerArray& event)
{
    event.markers = marker_array_.markers;
}
