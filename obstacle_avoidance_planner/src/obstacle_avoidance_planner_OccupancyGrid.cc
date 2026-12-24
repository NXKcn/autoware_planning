#include "obstacle_avoidance_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugClearanceMapPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugClearanceMapPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugClearanceMapPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugClearanceMapPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::nav_msgs::msg::OccupancyGrid::allocate(&m_debug_clearance_map_pubProvider);
    m_debug_clearance_map_pubProvider.sendEvent(event);
    ACRT::nav_msgs::msg::OccupancyGrid::free(event, &m_debug_clearance_map_pubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugObjectClearanceMapPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugObjectClearanceMapPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugObjectClearanceMapPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugObjectClearanceMapPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::nav_msgs::msg::OccupancyGrid::allocate(&m_debug_object_clearance_map_pubProvider);
    m_debug_object_clearance_map_pubProvider.sendEvent(event);
    ACRT::nav_msgs::msg::OccupancyGrid::free(event, &m_debug_object_clearance_map_pubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugAreaWithObjectsPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugAreaWithObjectsPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugAreaWithObjectsPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugAreaWithObjectsPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::nav_msgs::msg::OccupancyGrid::allocate(&m_debug_area_with_objects_pubProvider);
    m_debug_area_with_objects_pubProvider.sendEvent(event);
    ACRT::nav_msgs::msg::OccupancyGrid::free(event, &m_debug_area_with_objects_pubProvider);
#endif

    return ret;
}




}
}