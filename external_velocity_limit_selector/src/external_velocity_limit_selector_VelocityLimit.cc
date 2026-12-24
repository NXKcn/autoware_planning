#include "external_velocity_limit_selector.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>

namespace wch_design
{
namespace planning
{

// It will be called when the state of the service is changed
void External_velocity_limit_selector::onPubExternalVelocityLimitState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    External_velocity_limit_selectorBase::onPubExternalVelocityLimitState(
        ctx, state);
}

// It will be called when the body context is initialized
bool External_velocity_limit_selector::initPubExternalVelocityLimit()
{
    auto ret
        = External_velocity_limit_selectorBase::initPubExternalVelocityLimit();

    // For example, following code needs to be moved to appropriate place based
    // on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_planning_msgs::msg::VelocityLimit::allocate(
        &m_pub_external_velocity_limit_Provider);
    m_pub_external_velocity_limit_Provider.sendEvent(event);
    ACRT::tier4_planning_msgs::msg::VelocityLimit::free(
        event, &m_pub_external_velocity_limit_Provider);
#endif

    return ret;
}

// It will be called when the state of the service is changed
void External_velocity_limit_selector::onSubExternalVelocityLimitFromApiState(
    const core::ContextInfo& ctx,
    acfw::cm::Service::State state)
{
    External_velocity_limit_selectorBase::
        onSubExternalVelocityLimitFromApiState(ctx, state);
}

// It will be called when the body context is initialized
bool External_velocity_limit_selector::initSubExternalVelocityLimitFromApi()
{
    return External_velocity_limit_selectorBase::
        initSubExternalVelocityLimitFromApi();
}

// It will be called when the state of the service is changed
void External_velocity_limit_selector::
    onSubExternalVelocityLimitFromInternalState(const core::ContextInfo& ctx,
        acfw::cm::Service::State state)
{
    External_velocity_limit_selectorBase::
        onSubExternalVelocityLimitFromInternalState(ctx, state);
}

// It will be called when the body context is initialized
bool External_velocity_limit_selector::
    initSubExternalVelocityLimitFromInternal()
{
    return External_velocity_limit_selectorBase::
        initSubExternalVelocityLimitFromInternal();
}

}  // namespace planning
}  // namespace wch_design
