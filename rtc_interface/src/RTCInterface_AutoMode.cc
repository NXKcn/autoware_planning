#include "RTCInterface.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace rtc_interface
{

//It will be called when the state of the service(tier4_rtc_msgs::srv::AutoModeCallee) is changed
void RTCInterface::onAutomodeserviceState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    RTCInterfaceBase::onAutomodeserviceState(ctx, state);
}


//It will be called when the caller calls this method(tier4_rtc_msgs::srv::AutoModeCallee)
void RTCInterface::onCallMethodAutomodeservice(const core::ContextInfo&, acfw::cm::Id callRef, 
    const ACRT::tier4_rtc_msgs::srv::AutoModeParams* param)
{
    //TODO: you need to process this message
    std::lock_guard<std::mutex> lock(mutex_);
    is_auto_mode_ = param->AutoMode_Request.enable;
    std::cout << "onCallMethodAutomodeservice module name = " << name_ << " is_auto_mode_ = " << is_auto_mode_ << std::endl;
    InfoLog("onCallMethodAutomodeservice module name = %s, is_auto_mode_ = %d", name_.c_str(), is_auto_mode_);
    for (auto & status : registered_status_.statuses) {
      status.auto_mode = param->AutoMode_Request.enable;
    }

    ACRT::tier4_rtc_msgs::srv::AutoModeReturn responses;
    responses.success = true;
    auto r = m_autoModeServiceCallee.reply(callRef,acfw::cm::Result::OK,&responses);
}

//It will be called when the body context is initialized
bool RTCInterface::initAutomodeservice(const std::string & name)
{
    return RTCInterfaceBase::initAutomodeservice(name);
}




}
}
