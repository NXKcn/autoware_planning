#include "SceneInterfaceModule.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void SceneInterfaceModule::onPubDebugPathState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    SceneInterfaceModuleBase::onPubDebugPathState(ctx, state);
}


//It will be called when the body context is initialized
bool SceneInterfaceModule::initPubDebugPath()
{
    auto ret = SceneInterfaceModuleBase::initPubDebugPath();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId::allocate(&m_pub_debug_pathProvider);
    m_pub_debug_pathProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId::free(event, &m_pub_debug_pathProvider);
#endif

    return ret;
}

void SceneInterfaceModule::publishDebugPath(const AC_ROS::autoware_auto_planning_msgs::msg::PathWithLaneId & debug_path)
{
    ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId pub_msg_;
    pub_msg_.header = debug_path.header;
    pub_msg_.points = debug_path.points;
    m_pub_debug_pathProvider.sendEvent(&pub_msg_);
}


}
}