// Copyright 2025 AutoCore
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// NOTICE !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
// Do not change me, it will be automatically replaced by updating
// !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

#include "RTCAutoModeManagerInterfaceBase.h"
#include <iostream>


namespace wch_design
{
namespace planning
{

RTCAutoModeManagerInterfaceBase::RTCAutoModeManagerInterfaceBase(exec::Runnable& runnable, const std::string& module_name, const bool& default_enable)
: module_name_(module_name), default_enable_(default_enable), exec::Module(runnable)
{
    std::cout << "module: " << module_name_ << " RTCAutoModeManagerInterfaceBase constructor" << std::endl;
}

//Call it once when the runnable start this module
bool RTCAutoModeManagerInterfaceBase::startup()
{
    //Initialize the service(tier4_rtc_msgs::srv::AutoModeCaller)
    if (!initEnableCli())
    {
        ErrorLog("failed to init tier4_rtc_msgs::srv::AutoModeCaller");
        return false;
    }
    //Initialize the service(tier4_rtc_msgs::srv::AutoModeCallee)
    if (!initEnableSrv())
    {
        ErrorLog("failed to init tier4_rtc_msgs::srv::AutoModeCallee");
        return false;
    }

    //Start the service(tier4_rtc_msgs::srv::AutoModeCaller)
    if (acfw::cm::Result::OK != m_enable_cliCaller.start())
    {
        ErrorLog("failed to start tier4_rtc_msgs::srv::AutoModeCaller");
        return false;
    }
 
    //Start the service(tier4_rtc_msgs::srv::AutoModeCallee)
    if (acfw::cm::Result::OK != m_enable_srvCallee.start())
    {
        ErrorLog("failed to start tier4_rtc_msgs::srv::AutoModeCallee");
        return false;
    }
    
    return true;
}

//It will be called when the state of the service(tier4_rtc_msgs::srv::AutoModeCaller) is changed
void RTCAutoModeManagerInterfaceBase::onEnableCliState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    // std::cout << "=====================onEnableCliState module_name_:===================== " << module_name_ << " start" << std::endl;
    InfoLog("State:MethodCaller tier4_rtc_msgs::srv::AutoMode is called with state = %d.", static_cast<int>(state));
  
    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start tier4_rtc_msgs::srv::AutoMode caller due service stopped");
        m_enable_cliCaller.start();
    }
    // std::cout << "=====================onEnableCliState module_name_:===================== " << module_name_ << " end" << std::endl;
}


//It will be called when the calling method(tier4_rtc_msgs::srv::AutoModeCaller) returns
void RTCAutoModeManagerInterfaceBase::onCallMethodEnableCliReply(const core::ContextInfo&, acfw::cm::Result result, const ACRT::tier4_rtc_msgs::srv::AutoModeReturn* reply)
{
    // Sub Class RTCAutoModeManagerInterface should override it by need
}


//It will be called when the body context is initialized
bool RTCAutoModeManagerInterfaceBase::initEnableCli()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("AutoModeSub",
            module::ConfigurationModule::ServiceRole::Client);

    // Convert spec to std::string
    std::string spec_str(spec);
    
    // List of valid module names
    const std::vector<std::string> valid_modules = {
        "blind_spot", "crosswalk", "detection_area", "intersection",
        "no_stopping_area", "traffic_light", "lane_change_left",
        "lane_change_right", "avoidance_left", "avoidance_right",
        "pull_out", "pull_over"
    };

    // Check if module_name_ is valid, otherwise use detection_area as default
    std::string topic_name = module_name_;
    if (std::find(valid_modules.begin(), valid_modules.end(), module_name_) != valid_modules.end()) {
        topic_name = module_name_;
    }

    // Find the position of "topic": "
    const std::string topic_key = "\"topic\": \"";
    size_t pos = spec_str.find(topic_key);
    if (pos != std::string::npos) {
        // Find the position of the closing quote after the topic path
        size_t quote_pos = spec_str.find("\"", pos + topic_key.length());
        if (quote_pos != std::string::npos) {
            // Insert topic_name before the closing quote
            spec_str.insert(quote_pos, topic_name);
        }
    }

    InfoLog("caller spec is %s.", spec_str.c_str());
    auto res = m_enable_cliCaller.create(spec_str.c_str(), *this);
    std::cout<< "cli_res: " << int(res) << std::endl;
    if (res == acfw::cm::Result::OK)
    {
        // std::cout << "enable_cliCaller.enableStateInSchedule() start" << std::endl;
        m_enable_cliCaller.enableStateInSchedule();
        m_enable_cliCaller.enablePolicy(comm::DispatchPolicy::Default);
        m_enable_cliCaller.setPriority(comm::Priority::Medium);
        m_enable_cliCaller.setWeight(1);
        m_enable_cliCaller.registerHandler<acfw::cm::Service::State>(utils::FunctionBuilder(&RTCAutoModeManagerInterfaceBase::onEnableCliState, *this));
        // std::cout << "enable_cliCaller.enableStateInSchedule() end" << std::endl; 
    }
    else
    {
        ErrorLog("Fails to create method caller service.");
    }


    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service(tier4_rtc_msgs::srv::AutoModeCallee) is changed
void RTCAutoModeManagerInterfaceBase::onEnableSrvState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    // std::cout << "=====================onEnableSrvState module_name_:===================== " << module_name_ << " start" << std::endl;
    InfoLog("State:MethodCallee tier4_rtc_msgs::srv::AutoMode is called with state = %d.", static_cast<int>(state));
    // std::cout << "=====================onEnableSrvState module_name_:===================== " << module_name_ << " end" << std::endl;
}


//It will be called when the caller calls this method(tier4_rtc_msgs::srv::AutoModeCallee)
void RTCAutoModeManagerInterfaceBase::onCallMethodEnableSrv(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::tier4_rtc_msgs::srv::AutoModeParams* param)
{
    // Sub Class RTCAutoModeManagerInterface should override it by need
    // std::cout << "************************onCallMethodEnableSrv module_name_************************: " << module_name_ << " start" << std::endl;
}


//It will be called when the body context is initialized
bool RTCAutoModeManagerInterfaceBase::initEnableSrv()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("enable_srv",
            module::ConfigurationModule::ServiceRole::Server);

    // Convert spec to std::string
    std::string spec_str(spec);

    // List of valid module names
    const std::vector<std::string> valid_modules = {
        "blind_spot", "crosswalk", "detection_area", "intersection",
        "no_stopping_area", "traffic_light", "lane_change_left",
        "lane_change_right", "avoidance_left", "avoidance_right",
        "pull_out", "pull_over"
    };

    // Check if module_name_ is valid, otherwise use detection_area as default
    std::string topic_name = module_name_;
    if (std::find(valid_modules.begin(), valid_modules.end(), module_name_) != valid_modules.end()) {
        topic_name = module_name_;
    }

    // Find the position of "topic": "
    const std::string topic_key = "\"topic\": \"";
    size_t pos = spec_str.find(topic_key);
    if (pos != std::string::npos) {
        // Find the position of the closing quote after the topic path
        size_t quote_pos = spec_str.find("\"", pos + topic_key.length());
        if (quote_pos != std::string::npos) {
            // Insert topic_name before the closing quote
            spec_str.insert(quote_pos, topic_name);
        }
    }

    InfoLog("callee spec is %s.", spec_str.c_str());
    auto res = m_enable_srvCallee.create(spec_str.c_str(), *this);
    std::cout<< "srv_res: " << int(res) << std::endl;
    if (res == acfw::cm::Result::OK)
    {
        // std::cout << "************************onCallMethodEnableSrv module_name_************************: " << module_name_ << " start" << std::endl;
        m_enable_srvCallee.enableStateInSchedule();
        m_enable_srvCallee.enablePolicy(comm::DispatchPolicy::Default);
        m_enable_srvCallee.setPriority(comm::Priority::Medium);
        m_enable_srvCallee.setWeight(1);
        m_enable_srvCallee.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&RTCAutoModeManagerInterfaceBase::onEnableSrvState, *this));
        m_enable_srvCallee.registerHandler<ACRT::tier4_rtc_msgs::srv::AutoModeParams>(utils::FunctionBuilder(&RTCAutoModeManagerInterfaceBase::onCallMethodEnableSrv, *this));
        // std::cout << "************************onCallMethodEnableSrv module_name_************************: " << module_name_ << " end" << std::endl;
    }
    else
    {
        ErrorLog("Fails to create method callee service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}