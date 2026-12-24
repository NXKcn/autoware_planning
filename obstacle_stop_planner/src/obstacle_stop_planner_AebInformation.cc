#include "obstacle_stop_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace motion_planning
{

//It will be called when the state of the service is changed
void Obstacle_stop_planner::onAebInformationPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Obstacle_stop_plannerBase::onAebInformationPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Obstacle_stop_planner::initAebInformationPub()
{
    auto ret = Obstacle_stop_plannerBase::initAebInformationPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::kq_msgs::msg::AebInformation::allocate(m_aeb_Information_pubProvider.get());
    m_aeb_Information_pubProvider->sendEvent(event);
    ACRT::kq_msgs::msg::AebInformation::free(event, m_aeb_Information_pubProvider.get());
#endif

    return ret;
}




}