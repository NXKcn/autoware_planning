#include "path_optimizer.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Path_optimizer::onTrajGalacticPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Path_optimizerBase::onTrajGalacticPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Path_optimizer::initTrajGalacticPub()
{
    auto ret = Path_optimizerBase::initTrajGalacticPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_auto_planning_msgs::msg::Trajectory::allocate(&m_traj_galactic_pub_Provider);
    m_traj_galactic_pub_Provider.sendEvent(event);
    ACRT::autoware_auto_planning_msgs::msg::Trajectory::free(event, &m_traj_galactic_pub_Provider);
#endif

    return ret;
}




}
}