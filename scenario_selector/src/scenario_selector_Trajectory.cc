#include "scenario_selector.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace scenario_selector
{

//It will be called when the state of the service is changed
void Scenario_selector::onTrajectorypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onTrajectorypubState(ctx, state);
}


//It will be called when the body context is initialized
bool Scenario_selector::initTrajectorypub()
{
    auto ret = Scenario_selectorBase::initTrajectorypub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_trajectoryPubProvider);
    m_trajectoryPubProvider.sendEvent(event);
    autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_trajectoryPubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Scenario_selector::onLanedrivingtrajectorysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onLanedrivingtrajectorysubState(ctx, state);
}


//It will be called when the message of the service is received
void Scenario_selector::onLanedrivingtrajectorysubEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> sub_msg_ 
        = std::make_shared<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory>();
    sub_msg_->header = event->header;
    sub_msg_->points = event->points;
    onLaneDrivingTrajectory(sub_msg_);
}


//It will be called when the body context is initialized
bool Scenario_selector::initLanedrivingtrajectorysub()
{
    return Scenario_selectorBase::initLanedrivingtrajectorysub();
}


//It will be called when the state of the service is changed
void Scenario_selector::onParkingtrajectorysubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Scenario_selectorBase::onParkingtrajectorysubState(ctx, state);
}


//It will be called when the message of the service is received
void Scenario_selector::onParkingtrajectorysubEvent(const core::ContextInfo&, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory> sub_msg_ 
        = std::make_shared<AC_ROS::autoware_auto_planning_msgs::msg::Trajectory>();
    sub_msg_->header = event->header;
    sub_msg_->points = event->points;
    onParkingTrajectory(sub_msg_);
}


//It will be called when the body context is initialized
bool Scenario_selector::initParkingtrajectorysub()
{
    return Scenario_selectorBase::initParkingtrajectorysub();
}




}
}