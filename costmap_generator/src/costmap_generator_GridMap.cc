#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service is changed
void Costmap_generator::onCostmappubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onCostmappubState(ctx, state);
}


//It will be called when the body context is initialized
bool Costmap_generator::initCostmappub()
{
    auto ret = Costmap_generatorBase::initCostmappub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::grid_map_msgs::msg::GridMap::allocate(&m_costmapPubProvider);
    m_costmapPubProvider.sendEvent(event);
    ACRT::grid_map_msgs::msg::GridMap::free(event, &m_costmapPubProvider);
#endif

    return ret;
}




}
}