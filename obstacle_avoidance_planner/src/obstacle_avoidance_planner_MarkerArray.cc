#include "obstacle_avoidance_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugMarkersPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugMarkersPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugMarkersPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugMarkersPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(&m_debug_markers_pubProvider);
    m_debug_markers_pubProvider.sendEvent(event);
    ACRT::visualization_msgs::msg::MarkerArray::free(event, &m_debug_markers_pubProvider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Obstacle_avoidance_planner::onDebugWallMarkersPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_avoidance_plannerBase::onDebugWallMarkersPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_avoidance_planner::initDebugWallMarkersPub()
{
    auto ret = Obstacle_avoidance_plannerBase::initDebugWallMarkersPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(&m_debug_wall_markers_pubProvider);
    m_debug_wall_markers_pubProvider.sendEvent(event);
    ACRT::visualization_msgs::msg::MarkerArray::free(event, &m_debug_wall_markers_pubProvider);
#endif

    return ret;
}




}
}