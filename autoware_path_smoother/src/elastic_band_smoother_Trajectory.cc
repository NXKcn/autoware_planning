#include "elastic_band_smoother.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Elastic_band_smoother::onTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Elastic_band_smootherBase::onTrajPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Elastic_band_smoother::initTrajPub()
{
    auto ret = Elastic_band_smootherBase::initTrajPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_planning_msgs::msg::Trajectory::allocate(&m_traj_pub_Provider);
    m_traj_pub_Provider.sendEvent(event);
    ACRT::autoware_planning_msgs::msg::Trajectory::free(event, &m_traj_pub_Provider);
#endif

    return ret;
}

//It will be called when the state of the service is changed
void Elastic_band_smoother::onDebugExtendedTrajPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Elastic_band_smootherBase::onDebugExtendedTrajPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Elastic_band_smoother::initDebugExtendedTrajPub()
{
    auto ret = Elastic_band_smootherBase::initDebugExtendedTrajPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_planning_msgs::msg::Trajectory::allocate(&m_debug_extended_traj_pub_Provider);
    m_debug_extended_traj_pub_Provider.sendEvent(event);
    ACRT::autoware_planning_msgs::msg::Trajectory::free(event, &m_debug_extended_traj_pub_Provider);
#endif

    return ret;
}




}
}