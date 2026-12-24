#include "path_optimizer.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Path_optimizer::onDebugCalculationTimeFloatPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Path_optimizerBase::onDebugCalculationTimeFloatPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Path_optimizer::initDebugCalculationTimeFloatPub()
{
    auto ret = Path_optimizerBase::initDebugCalculationTimeFloatPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_internal_debug_msgs::msg::Float64Stamped::allocate(&m_debug_calculation_time_float_pub_Provider);
    m_debug_calculation_time_float_pub_Provider.sendEvent(event);
    ACRT::autoware_internal_debug_msgs::msg::Float64Stamped::free(event, &m_debug_calculation_time_float_pub_Provider);
#endif

    return ret;
}




}
}