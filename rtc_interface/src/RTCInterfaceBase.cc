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

#include <chrono>
#include "acfw/rte/utils/Json.h"
#include "RTCInterfaceBase.h"


namespace planning
{
namespace rtc_interface
{
RTCInterfaceBase::RTCInterfaceBase(exec::Runnable& r, const std::string & name, int domain_id)
    : Module(r), name_{name}, domain_id_{domain_id}{
}
//Call it once when the runnable start this module
bool RTCInterfaceBase::startup()
{
    //Initialize the service(tier4_rtc_msgs::msg::CooperateStatusArrayProvider)
    if (!initCooperatestatuspub(name_))
    {
        ErrorLog("failed to init tier4_rtc_msgs::msg::CooperateStatusArrayProvider");
        return false;
    }
    //Initialize the service(tier4_rtc_msgs::srv::AutoModeCallee)
    if (!initAutomodeservice(name_))
    {
        ErrorLog("failed to init tier4_rtc_msgs::srv::AutoModeCallee");
        return false;
    }
    //Initialize the service(tier4_rtc_msgs::srv::CooperateCommandsCallee)
    if (!initCooperatecommandsservice(name_))
    {
        ErrorLog("failed to init tier4_rtc_msgs::srv::CooperateCommandsCallee");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void RTCInterfaceBase::onCooperatestatuspubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider tier4_rtc_msgs::msg::CooperateStatusArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool RTCInterfaceBase::initCooperatestatuspub(const std::string & name)
{
    // List of valid module names
    const std::vector<std::string> valid_modules = {
        "blind_spot", "crosswalk", "detection_area",
        "intersection", "no_stopping_area", "occlusion_spot",
        "stop_line", "traffic_light", "virtual_traffic_light",
        "lane_change_left", "lane_change_right", "avoidance_left",
        "avoidance_right", "pull_over", "pull_out"
    };

    // Check if module_name_ is valid
    std::string topic_name = name;
    if (std::find(valid_modules.begin(), valid_modules.end(), name) != valid_modules.end()) {
        topic_name = name;
    }

    // Build topic string
    std::string topic = "rt/planning/cooperate_status/" + topic_name;

    // Build JSON spec with topic
    using namespace acfw::rte;
    std::string err;
    const char* json_template = R"({
        "name": "CooperateStatusPub",
        "role": "server",
        "type": "tier4_rtc_msgs::msg::CooperateStatusArray",
        "class": "event",
        "endpoints": [{
            "type": "dds",
            "config": {
                "topic": "",
                "domain": 0
            }
        }],
        "heartbeat_interval": 1000,
        "heartbeat_timeout": 3000,
        "meta": "{\"endpoint_auto_select\":false}"
    })";

    auto original = utils::Json::parse(json_template, err);
    if (!err.empty()) {
        ErrorLog("Failed to parse CooperateStatusPub JSON spec: %s", err.c_str());
        return false;
    }

    auto root = original.objectItems();
    auto endpoints = root["endpoints"].arrayItems();
    if (!endpoints.empty()) {
        utils::Json::Array newEndpoints;
        for (auto& endpoint : endpoints) {
            utils::Json::Object newEndpoint;
            newEndpoint["type"] = endpoint["type"];
            utils::Json::Object newEndpoint_config;
            newEndpoint_config["topic"] = topic;
            newEndpoint_config["domain"] = domain_id_;

            auto original_config = endpoint["config"].objectItems();
            for (auto& item : original_config) {
                if (item.first != "topic" && item.first != "domain") {
                    newEndpoint_config[item.first] = item.second;
                }
            }

            newEndpoint["config"] = std::move(newEndpoint_config);
            newEndpoints.push_back(std::move(newEndpoint));
        }
        root["endpoints"] = newEndpoints;
    }

    std::string spec = utils::Json(root).dump();
    InfoLog("CooperateStatusPub spec: %s", spec.c_str());
    
    InfoLog("provider spec is %s.", spec.c_str());
    auto res = m_cooperateStatusPubProvider.create(spec.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_cooperateStatusPubProvider.enableStateInSchedule();
        m_cooperateStatusPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_cooperateStatusPubProvider.setPriority(comm::Priority::Medium);
        m_cooperateStatusPubProvider.setWeight(1);
        m_cooperateStatusPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&RTCInterfaceBase::onCooperatestatuspubState, *this));
        res = m_cooperateStatusPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service(tier4_rtc_msgs::srv::AutoModeCallee) is changed
void RTCInterfaceBase::onAutomodeserviceState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:MethodCallee tier4_rtc_msgs::srv::AutoMode is called with state = %d.", static_cast<int>(state));
}


//It will be called when the caller calls this method(tier4_rtc_msgs::srv::AutoModeCallee)
void RTCInterfaceBase::onCallMethodAutomodeservice(const core::ContextInfo&, acfw::cm::Id callRef, 
    const ACRT::tier4_rtc_msgs::srv::AutoModeParams* param)
{
    // Sub Class RTCInterface should override it by need
}


//It will be called when the body context is initialized
bool RTCInterfaceBase::initAutomodeservice(const std::string & name)
{
    // List of valid module names
    const std::vector<std::string> valid_modules = {
        "blind_spot", "crosswalk", "detection_area",
        "intersection", "no_stopping_area", "occlusion_spot",
        "stop_line", "traffic_light", "virtual_traffic_light",
        "lane_change_left", "lane_change_right", "avoidance_left",
        "avoidance_right", "pull_over", "pull_out"
    };

    // Check if module_name_ is valid
    std::string topic_name = name;
    if (std::find(valid_modules.begin(), valid_modules.end(), name) != valid_modules.end()) {
        topic_name = name;
    }

    // Build topic string
    std::string topic = "planning/enable_auto_mode/internal/" + topic_name;

    // Build JSON spec with topic
    using namespace acfw::rte;
    std::string err;
    const char* json_template = R"({
        "name": "AutoModeSub",
        "role": "server",
        "type": "tier4_rtc_msgs::srv::AutoMode",
        "class": "method",
        "endpoints": [{
            "type": "dds",
            "config": {
                "ros2_compatible": true,
                "topic": "",
                "domain": 0
            }
        }],
        "heartbeat_interval": 1000,
        "heartbeat_timeout": 3000,
        "meta": "{\"endpoint_auto_select\":false}"
    })";

    auto original = utils::Json::parse(json_template, err);
    if (!err.empty()) {
        ErrorLog("Failed to parse AutoModeSub JSON spec: %s", err.c_str());
        return false;
    }

    auto root = original.objectItems();
    auto endpoints = root["endpoints"].arrayItems();
    if (!endpoints.empty()) {
        utils::Json::Array newEndpoints;
        for (auto& endpoint : endpoints) {
            utils::Json::Object newEndpoint;
            newEndpoint["type"] = endpoint["type"];
            utils::Json::Object newEndpoint_config;
            newEndpoint_config["topic"] = topic;
            newEndpoint_config["domain"] = domain_id_;

            auto original_config = endpoint["config"].objectItems();
            for (auto& item : original_config) {
                if (item.first != "topic" && item.first != "domain") {
                    newEndpoint_config[item.first] = item.second;
                }
            }

            newEndpoint["config"] = std::move(newEndpoint_config);
            newEndpoints.push_back(std::move(newEndpoint));
        }
        root["endpoints"] = newEndpoints;
    }

    std::string spec = utils::Json(root).dump();
    InfoLog("AutoModeSub spec: %s", spec.c_str());
    
    InfoLog("callee spec is %s.", spec.c_str());
    auto res = m_autoModeServiceCallee.create(spec.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_autoModeServiceCallee.enableStateInSchedule();
        m_autoModeServiceCallee.enablePolicy(comm::DispatchPolicy::Default);
        m_autoModeServiceCallee.setPriority(comm::Priority::Medium);
        m_autoModeServiceCallee.setWeight(1);
        m_autoModeServiceCallee.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&RTCInterfaceBase::onAutomodeserviceState, *this));
        m_autoModeServiceCallee.registerHandler<ACRT::tier4_rtc_msgs::srv::AutoModeParams>(utils::FunctionBuilder(&RTCInterfaceBase::onCallMethodAutomodeservice, *this));
        res = m_autoModeServiceCallee.start();
    }
    else
    {
        ErrorLog("Fails to create method callee service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service(tier4_rtc_msgs::srv::CooperateCommandsCallee) is changed
void RTCInterfaceBase::onCooperatecommandsserviceState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:MethodCallee tier4_rtc_msgs::srv::CooperateCommands is called with state = %d.", static_cast<int>(state));
}


//It will be called when the caller calls this method(tier4_rtc_msgs::srv::CooperateCommandsCallee)
void RTCInterfaceBase::onCallMethodCooperatecommandsservice(const core::ContextInfo&, acfw::cm::Id callRef, 
    const ACRT::tier4_rtc_msgs::srv::CooperateCommandsParams* param)
{
    // Sub Class RTCInterface should override it by need
}


//It will be called when the body context is initialized
bool RTCInterfaceBase::initCooperatecommandsservice(const std::string & name)
{
    // List of valid module names
    const std::vector<std::string> valid_modules = {
        "blind_spot", "crosswalk", "detection_area",
        "intersection", "no_stopping_area", "occlusion_spot",
        "stop_line", "traffic_light", "virtual_traffic_light",
        "lane_change_left", "lane_change_right", "avoidance_left",
        "avoidance_right", "pull_over", "pull_out"
    };

    // Check if module_name_ is valid
    std::string topic_name = name;
    if (std::find(valid_modules.begin(), valid_modules.end(), name) != valid_modules.end()) {
        topic_name = name;
    }

    // Build topic string
    std::string topic = "planning/cooperate_commands/" + topic_name;

    // Build JSON spec with topic
    using namespace acfw::rte;
    std::string err;
    const char* json_template = R"({
        "name": "CooperateCommandsService",
        "role": "server",
        "type": "tier4_rtc_msgs::srv::CooperateCommands",
        "class": "method",
        "endpoints": [{
            "type": "dds",
            "config": {
                "ros2_compatible": true,
                "topic": "",
                "domain": 0
            }
        }],
        "heartbeat_interval": 1000,
        "heartbeat_timeout": 3000,
        "meta": "{\"endpoint_auto_select\":false}"
    })";

    auto original = utils::Json::parse(json_template, err);
    if (!err.empty()) {
        ErrorLog("Failed to parse CooperateCommandsService JSON spec: %s", err.c_str());
        return false;
    }

    auto root = original.objectItems();
    auto endpoints = root["endpoints"].arrayItems();
    if (!endpoints.empty()) {
        utils::Json::Array newEndpoints;
        for (auto& endpoint : endpoints) {
            utils::Json::Object newEndpoint;
            newEndpoint["type"] = endpoint["type"];
            utils::Json::Object newEndpoint_config;
            newEndpoint_config["topic"] = topic;
            newEndpoint_config["domain"] = domain_id_;

            auto original_config = endpoint["config"].objectItems();
            for (auto& item : original_config) {
                if (item.first != "topic" && item.first != "domain") {
                    newEndpoint_config[item.first] = item.second;
                }
            }

            newEndpoint["config"] = std::move(newEndpoint_config);
            newEndpoints.push_back(std::move(newEndpoint));
        }
        root["endpoints"] = newEndpoints;
    }

    std::string spec = utils::Json(root).dump();
    InfoLog("CooperateCommandsService spec: %s", spec.c_str());
    
    InfoLog("callee spec is %s.", spec.c_str());
    auto res = m_cooperateCommandsServiceCallee.create(spec.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_cooperateCommandsServiceCallee.enableStateInSchedule();
        m_cooperateCommandsServiceCallee.enablePolicy(comm::DispatchPolicy::Default);
        m_cooperateCommandsServiceCallee.setPriority(comm::Priority::Medium);
        m_cooperateCommandsServiceCallee.setWeight(1);
        m_cooperateCommandsServiceCallee.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&RTCInterfaceBase::onCooperatecommandsserviceState, *this));
        m_cooperateCommandsServiceCallee.registerHandler<ACRT::tier4_rtc_msgs::srv::CooperateCommandsParams>(utils::FunctionBuilder(&RTCInterfaceBase::onCallMethodCooperatecommandsservice, *this));
        res = m_cooperateCommandsServiceCallee.start();
    }
    else
    {
        ErrorLog("Fails to create method callee service.");
    }

    return res == acfw::cm::Result::OK;
}

}
}
