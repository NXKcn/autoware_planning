#include "elastic_band_smoother.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Elastic_band_smoother::onDebugCalculationTimeStrPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Elastic_band_smootherBase::onDebugCalculationTimeStrPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Elastic_band_smoother::initDebugCalculationTimeStrPub()
{
    auto ret = Elastic_band_smootherBase::initDebugCalculationTimeStrPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_internal_debug_msgs::msg::StringStamped::allocate(&m_debug_calculation_time_str_pub_Provider);
    m_debug_calculation_time_str_pub_Provider.sendEvent(event);
    ACRT::autoware_internal_debug_msgs::msg::StringStamped::free(event, &m_debug_calculation_time_str_pub_Provider);
#endif

    return ret;
}




}
}