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

#include "TrafficLightStateModuleBase.h"


namespace wch_design
{
namespace planning
{

//Call it once when the runnable start this module
bool TrafficLightStateModuleBase::startup()
{
    //Initialize the service(ACRT::autoware_auto_perception_msgs::msg::LookingTrafficSignalProvider)
    if (!initPubTlState())
    {
        ErrorLog("failed to init ACRT::autoware_auto_perception_msgs::msg::LookingTrafficSignalProvider");
        return false;
    }

    //Start the service(ACRT::autoware_auto_perception_msgs::msg::LookingTrafficSignalProvider)
    if (acfw::cm::Result::OK != m_pub_tl_stateProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_perception_msgs::msg::LookingTrafficSignalProvider");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void TrafficLightStateModuleBase::onPubTlStateState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_perception_msgs::msg::LookingTrafficSignal is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool TrafficLightStateModuleBase::initPubTlState()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_tl_state",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_tl_stateProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_tl_stateProvider.enableStateInSchedule();
        m_pub_tl_stateProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pub_tl_stateProvider.setPriority(comm::Priority::Medium);
        m_pub_tl_stateProvider.setWeight(1);
        m_pub_tl_stateProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&TrafficLightStateModuleBase::onPubTlStateState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}