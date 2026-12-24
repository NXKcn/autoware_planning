#include "SceneInterfaceModule.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void SceneInterfaceModule::onPubInfrastructureCommandsState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    SceneInterfaceModuleBase::onPubInfrastructureCommandsState(ctx, state);
}


//It will be called when the body context is initialized
bool SceneInterfaceModule::initPubInfrastructureCommands()
{
    auto ret = SceneInterfaceModuleBase::initPubInfrastructureCommands();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray::allocate(&m_pub_infrastructure_commandsProvider);
    m_pub_infrastructure_commandsProvider.sendEvent(event);
    ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray::free(event, &m_pub_infrastructure_commandsProvider);
#endif

    return ret;
}

void SceneInterfaceModule::publishInfrastructureCommand(const AC_ROS::tier4_v2x_msgs::msg::InfrastructureCommandArray & infrastructure_command_array)
{
    ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray pub_msg_;
    pub_msg_.stamp = infrastructure_command_array.stamp;
    pub_msg_.commands = infrastructure_command_array.commands;
    m_pub_infrastructure_commandsProvider.sendEvent(&pub_msg_);
}


}
}