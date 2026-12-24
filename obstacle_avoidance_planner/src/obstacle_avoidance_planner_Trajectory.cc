#include "obstacle_avoidance_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onTrajPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initTrajPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initTrajPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_traj_pubProvider);
    m_traj_pubProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_traj_pubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugEbTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugEbTrajPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugEbTrajPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugEbTrajPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_debug_eb_traj_pubProvider);
    m_debug_eb_traj_pubProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_debug_eb_traj_pubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugExtendedFixedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugExtendedFixedTrajPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugExtendedFixedTrajPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugExtendedFixedTrajPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_debug_extended_fixed_traj_pubProvider);
    m_debug_extended_fixed_traj_pubProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_debug_extended_fixed_traj_pubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugExtendedNonFixedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugExtendedNonFixedTrajPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugExtendedNonFixedTrajPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugExtendedNonFixedTrajPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_debug_extended_non_fixed_traj_pubProvider);
    m_debug_extended_non_fixed_traj_pubProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_debug_extended_non_fixed_traj_pubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugMptFixedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugMptFixedTrajPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugMptFixedTrajPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugMptFixedTrajPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_debug_mpt_fixed_traj_pubProvider);
    m_debug_mpt_fixed_traj_pubProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_debug_mpt_fixed_traj_pubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugMptRefTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugMptRefTrajPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugMptRefTrajPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugMptRefTrajPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_debug_mpt_ref_traj_pubProvider);
    m_debug_mpt_ref_traj_pubProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_debug_mpt_ref_traj_pubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugMptTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugMptTrajPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugMptTrajPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugMptTrajPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_debug_mpt_traj_pubProvider);
    m_debug_mpt_traj_pubProvider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_debug_mpt_traj_pubProvider);
#endif

    return ret;
}




}
}