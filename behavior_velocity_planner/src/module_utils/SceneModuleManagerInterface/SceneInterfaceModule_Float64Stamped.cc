#include "SceneInterfaceModule.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void SceneInterfaceModule::onProcessingTimePublisherState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    SceneInterfaceModuleBase::onProcessingTimePublisherState(ctx, state);
}


//It will be called when the body context is initialized
bool SceneInterfaceModule::initProcessingTimePublisher()
{
    auto ret = SceneInterfaceModuleBase::initProcessingTimePublisher();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_debug_msgs::msg::Float64Stamped::allocate(&m_processing_time_publisherProvider);
    m_processing_time_publisherProvider.sendEvent(event);
    ACRT::tier4_debug_msgs::msg::Float64Stamped::free(event, &m_processing_time_publisherProvider);
#endif

    return ret;
}

void SceneInterfaceModule::publishProcessingTime(const AC_ROS::tier4_debug_msgs::msg::Float64Stamped & processing_time)
{
    ACRT::tier4_debug_msgs::msg::Float64Stamped pub_msg_;
    pub_msg_.stamp = processing_time.stamp;
    pub_msg_.data = processing_time.data;
    m_processing_time_publisherProvider.sendEvent(&pub_msg_);
}

}
}