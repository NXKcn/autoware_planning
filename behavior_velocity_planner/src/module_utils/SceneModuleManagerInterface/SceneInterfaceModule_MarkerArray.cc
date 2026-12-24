#include "SceneInterfaceModule.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void SceneInterfaceModule::onPubDebugState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    SceneInterfaceModuleBase::onPubDebugState(ctx, state);
}


//It will be called when the body context is initialized
bool SceneInterfaceModule::initPubDebug()
{
    auto ret = SceneInterfaceModuleBase::initPubDebug();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(&m_pub_debugProvider);
    m_pub_debugProvider.sendEvent(event);
    ACRT::visualization_msgs::msg::MarkerArray::free(event, &m_pub_debugProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void SceneInterfaceModule::onPubVirtualWallState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    SceneInterfaceModuleBase::onPubVirtualWallState(ctx, state);
}


//It will be called when the body context is initialized
bool SceneInterfaceModule::initPubVirtualWall()
{
    auto ret = SceneInterfaceModuleBase::initPubVirtualWall();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(&m_pub_virtual_wallProvider);
    m_pub_virtual_wallProvider.sendEvent(event);
    ACRT::visualization_msgs::msg::MarkerArray::free(event, &m_pub_virtual_wallProvider);
#endif

    return ret;
}

void SceneInterfaceModule::publishDebugMarkerArray(const AC_ROS::visualization_msgs::msg::MarkerArray & debug_marker_array)
{
    ACRT::visualization_msgs::msg::MarkerArray pub_msg_;
    pub_msg_.markers = debug_marker_array.markers;
    m_pub_debugProvider.sendEvent(&pub_msg_);
}

void SceneInterfaceModule::publishVirtualWallMarkerArray(const AC_ROS::visualization_msgs::msg::MarkerArray & virtual_wall_marker_array)
{
    ACRT::visualization_msgs::msg::MarkerArray pub_msg_;
    pub_msg_.markers = virtual_wall_marker_array.markers;
    m_pub_virtual_wallProvider.sendEvent(&pub_msg_);
}
}
}