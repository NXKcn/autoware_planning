#include "RTCAutoModeManagerInterface.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service(tier4_rtc_msgs::srv::AutoModeCaller) is changed
void RTCAutoModeManagerInterface::onEnableCliState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    // std::cout << "============================onEnableCliState start==================================: " << int(state) << std::endl;
    RTCAutoModeManagerInterfaceBase::onEnableCliState(ctx, state);
    // std::cout << "============================client call enable cli start==================================: " << int(state) << std::endl;
    std::cout << "onEnableCliState module_name_: " << module_name_ << std::endl;
    std::cout << "onEnableCliState default_enable_: " << default_enable_ << std::endl;
    std::cout << "onEnableCliState state: " << int(state) << std::endl;
    if (acfw::cm::Service::State::STARTED == m_enable_cliCaller.getState() && default_enable_ == true) {
        ACRT::tier4_rtc_msgs::srv::AutoModeParams param_1;
        param_1.AutoMode_Request.enable = true;
        auto result = 0; 
        sleep(1);
        result = (int)m_enable_cliCaller.call(&param_1, std::chrono::seconds(3), utils::FunctionBuilder(&RTCAutoModeManagerInterface::onCallMethodEnableCliReply, *this));
        // std::cout << "============================client call enable cli success==================================: "<< std::endl;
    }
}


//It will be called when the calling method(tier4_rtc_msgs::srv::AutoModeCaller) returns
void RTCAutoModeManagerInterface::onCallMethodEnableCliReply(const core::ContextInfo&, acfw::cm::Result result, const ACRT::tier4_rtc_msgs::srv::AutoModeReturn* reply)
{
    //TODO: you need to process this message
    // std::cout << "+++++++++++++++++++++++onCallMethodEnableCliReply start++++++++++++++++++++++++++++: " << int(result) << std::endl;
    if (result == acfw::cm::Result::OK)
    {
        bool res = reply->success;
        std::cout << "************************client reply result ok********************************: " << res << std::endl;
    }
    else
    {
        std::cout << "************************client reply result error********************************: " << int(result) << std::endl;
    }
}


//It will be called when the body context is initialized
bool RTCAutoModeManagerInterface::initEnableCli()
{
    auto ret = RTCAutoModeManagerInterfaceBase::initEnableCli();
    //For example, following code needs to be moved to appropriate place based on the business, also fill the param_1 as need
    #ifdef __EXAMPLE__
        auto param_1 = ACRT::tier4_rtc_msgs::srv::AutoModeParams::allocate(&m_enable_cliCaller);
        m_enable_cliCaller.call(param_1, std::chrono::seconds(3), utils::FunctionBuilder(&RTCAutoModeManagerInterface::onCallMethodEnableCliReply, *this));
        ACRT::tier4_rtc_msgs::srv::AutoModeParams::free(param_1, &m_enable_cliCaller);
    #endif

    return ret;
}


//It will be called when the state of the service(tier4_rtc_msgs::srv::AutoModeCallee) is changed
void RTCAutoModeManagerInterface::onEnableSrvState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    // std::cout << "============================onEnableSrvState start==================================: " << int(state) << std::endl;
    RTCAutoModeManagerInterfaceBase::onEnableSrvState(ctx, state);
}


//It will be called when the caller calls this method(tier4_rtc_msgs::srv::AutoModeCallee)
void RTCAutoModeManagerInterface::onCallMethodEnableSrv(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::tier4_rtc_msgs::srv::AutoModeParams* param)
{
    //TODO: you need to process this message
    ACRT::tier4_rtc_msgs::srv::AutoModeParams param_1;
    param_1.AutoMode_Request.enable = true;
    if (acfw::cm::Service::State::STARTED == m_enable_cliCaller.getState()) {
        auto result = m_enable_cliCaller.call(&param_1, std::chrono::seconds(3), utils::FunctionBuilder(&RTCAutoModeManagerInterface::onCallMethodEnableCliReply, *this));
        std::cout << "onCallMethodEnableSrv result: " << int(result) << std::endl;
    }

    std::cout << "param: " << param->AutoMode_Request.enable << std::endl;
    ACRT::tier4_rtc_msgs::srv::AutoModeReturn responses;
    responses.success = true;
    auto r = m_enable_srvCallee.reply(callRef,acfw::cm::Result::OK,&responses);
}


//It will be called when the body context is initialized
bool RTCAutoModeManagerInterface::initEnableSrv()
{
    return RTCAutoModeManagerInterfaceBase::initEnableSrv();
}




}
}