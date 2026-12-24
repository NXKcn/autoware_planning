#include "external_velocity_limit_selector.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace wch_design
{
namespace planning
{

// It will be called when the state of the service is changed
void External_velocity_limit_selector::onSubVelocityLimitClearCommandState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    External_velocity_limit_selectorBase::onSubVelocityLimitClearCommandState(
        ctx, state);
}

// It will be called when the body context is initialized
bool External_velocity_limit_selector::initSubVelocityLimitClearCommand()
{
    return External_velocity_limit_selectorBase::
        initSubVelocityLimitClearCommand();
}

}  // namespace planning
}  // namespace wch_design
