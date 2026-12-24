#include "RunOutDebugModule.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void RunOutDebugModule::onPubDebugTrajectoryState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    RunOutDebugModuleBase::onPubDebugTrajectoryState(ctx, state);
}


//It will be called when the body context is initialized
bool RunOutDebugModule::initPubDebugTrajectory()
{
    auto ret = RunOutDebugModuleBase::initPubDebugTrajectory();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_pub_debug_trajectoryProvider);
    m_pub_debug_trajectoryProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_pub_debug_trajectoryProvider);
#endif

    return ret;
}

void RunOutDebugModule::publishDebugTrajectory(const AC_ROS::autoware_auto_planning_msgs::msg::Trajectory & trajectory)
{
    ACRT::autoware_auto_planning_msgs::msg::Trajectory pub_msg_;
    pub_msg_.header = trajectory.header;
    pub_msg_.points = trajectory.points;
    m_pub_debug_trajectoryProvider.sendEvent(&pub_msg_);
}


}
}