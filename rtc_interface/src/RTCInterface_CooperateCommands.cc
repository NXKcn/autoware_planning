#include "RTCInterface.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace rtc_interface
{

//It will be called when the state of the service(tier4_rtc_msgs::srv::CooperateCommandsCallee) is changed
void RTCInterface::onCooperatecommandsserviceState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    RTCInterfaceBase::onCooperatecommandsserviceState(ctx, state);
}


//It will be called when the caller calls this method(tier4_rtc_msgs::srv::CooperateCommandsCallee)
void RTCInterface::onCallMethodCooperatecommandsservice(const core::ContextInfo&, acfw::cm::Id callRef, 
    const ACRT::tier4_rtc_msgs::srv::CooperateCommandsParams* param)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);

    ACRT::tier4_rtc_msgs::srv::CooperateCommandsReturn responses;
    responses.responses = validateCooperateCommands(param->CooperateCommands_Request.commands);
    auto r = m_cooperateCommandsServiceCallee.reply(callRef,acfw::cm::Result::OK,&responses);

    if (isLocked()) {
      stored_commands_ = param->CooperateCommands_Request.commands;
      return;
    }
  
    updateCooperateCommandStatus(param->CooperateCommands_Request.commands);
}


//It will be called when the body context is initialized
bool RTCInterface::initCooperatecommandsservice(const std::string & name)
{
    return RTCInterfaceBase::initCooperatecommandsservice(name);
}




}
}