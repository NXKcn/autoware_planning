#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onTrajectoryPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initTrajectoryPub()
{
    auto ret = Freespace_plannerBase::initTrajectoryPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_trajectory_pub_Provider);
    m_trajectory_pub_Provider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_trajectory_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Freespace_planner::onEbTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onEbTrajectoryPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initEbTrajectoryPub()
{
    auto ret = Freespace_plannerBase::initEbTrajectoryPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_eb_trajectory_pubProvider);
    m_eb_trajectory_pubProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_eb_trajectory_pubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Freespace_planner::onOriginTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onOriginTrajectoryPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initOriginTrajectoryPub()
{
    auto ret = Freespace_plannerBase::initOriginTrajectoryPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_origin_trajectory_pub_Provider);
    m_origin_trajectory_pub_Provider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_origin_trajectory_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Freespace_planner::onSqpTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onSqpTrajectoryPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initSqpTrajectoryPub()
{
    auto ret = Freespace_plannerBase::initSqpTrajectoryPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_sqp_trajectory_pub_Provider);
    m_sqp_trajectory_pub_Provider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_sqp_trajectory_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Freespace_planner::onNewSqpTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onNewSqpTrajectoryPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initNewSqpTrajectoryPub()
{
    auto ret = Freespace_plannerBase::initNewSqpTrajectoryPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_new_sqp_trajectory_pub_Provider);
    m_new_sqp_trajectory_pub_Provider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_new_sqp_trajectory_pub_Provider);
#endif

    return ret;
}




}
}