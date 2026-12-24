#include "path_optimizer.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Path_optimizer::onVirtualWallPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Path_optimizerBase::onVirtualWallPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Path_optimizer::initVirtualWallPub()
{
    auto ret = Path_optimizerBase::initVirtualWallPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(&m_virtual_wall_pub_Provider);
    m_virtual_wall_pub_Provider.sendEvent(event);
    ACRT::visualization_msgs::msg::MarkerArray::free(event, &m_virtual_wall_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Path_optimizer::onDebugMarkersPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Path_optimizerBase::onDebugMarkersPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Path_optimizer::initDebugMarkersPub()
{
    auto ret = Path_optimizerBase::initDebugMarkersPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::visualization_msgs::msg::MarkerArray::allocate(&m_debug_markers_pub_Provider);
    m_debug_markers_pub_Provider.sendEvent(event);
    ACRT::visualization_msgs::msg::MarkerArray::free(event, &m_debug_markers_pub_Provider);
#endif

    return ret;
}




}
}