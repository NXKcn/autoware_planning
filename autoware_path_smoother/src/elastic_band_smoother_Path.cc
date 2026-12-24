#include "elastic_band_smoother.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Elastic_band_smoother::onPathPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Elastic_band_smootherBase::onPathPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Elastic_band_smoother::initPathPub()
{
    auto ret = Elastic_band_smootherBase::initPathPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::autoware_planning_msgs::msg::Path::allocate(&m_path_pub_Provider);
    m_path_pub_Provider.sendEvent(event);
    ACRT::autoware_planning_msgs::msg::Path::free(event, &m_path_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Elastic_band_smoother::onPathSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Elastic_band_smootherBase::onPathSubState(ctx, state);
}


//It will be called when the message of the service is received
void Elastic_band_smoother::onPathSubEvent(const core::ContextInfo&, const ACRT::autoware_planning_msgs::msg::Path* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::autoware_planning_msgs::msg::Path> path_msg = std::make_shared<AC_ROS::autoware_planning_msgs::msg::Path>();
    path_msg->header = event->header;
    path_msg->points = event->points;
    path_msg->left_bound = event->left_bound;
    path_msg->right_bound = event->right_bound;
    onPath(path_msg);
}


//It will be called when the body context is initialized
bool Elastic_band_smoother::initPathSub()
{
    return Elastic_band_smootherBase::initPathSub();
}




}
}