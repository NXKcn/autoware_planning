#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service is changed
void Costmap_generator::onOccupancygridpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onOccupancygridpubState(ctx, state);
}


//It will be called when the body context is initialized
bool Costmap_generator::initOccupancygridpub()
{
    auto ret = Costmap_generatorBase::initOccupancygridpub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::nav_msgs::msg::OccupancyGrid::allocate(&m_occupancyGridPubProvider);
    m_occupancyGridPubProvider.sendEvent(event);
    ACRT::nav_msgs::msg::OccupancyGrid::free(event, &m_occupancyGridPubProvider);
#endif

    return ret;
}




}
}