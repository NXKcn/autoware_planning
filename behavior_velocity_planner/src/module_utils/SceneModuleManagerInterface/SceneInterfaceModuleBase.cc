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

#include "SceneInterfaceModuleBase.h"
#include "acfw/rte/utils/Json.h"


namespace wch_design
{
namespace planning
{

//Call it once when the runnable start this module
bool SceneInterfaceModuleBase::startup()
{
    //Initialize the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (!initPubDebug())
    {
        ErrorLog("failed to init ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdProvider)
    if (!initPubDebugPath())
    {
        ErrorLog("failed to init ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdProvider");
        return false;
    }
    //Initialize the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (!initPubVirtualWall())
    {
        ErrorLog("failed to init ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::StopReasonArrayProvider)
    if (!initPubStopReason())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::StopReasonArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayProvider)
    if (!initPubInfrastructureCommands())
    {
        ErrorLog("failed to init ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_debug_msgs::msg::Float64StampedProvider)
    if (!initProcessingTimePublisher())
    {
        ErrorLog("failed to init ACRT::tier4_debug_msgs::msg::Float64StampedProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitProvider)
    if (!initPubVelLimit())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitProvider");
        return false;
    }
    //Initialize the service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider)
    if (!initPubClearVelLimit())
    {
        ErrorLog("failed to init ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider");
        return false;
    }

    //Start the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (acfw::cm::Result::OK != m_pub_debugProvider.start())
    {
        ErrorLog("failed to start ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Start the service(ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdProvider)
    if (acfw::cm::Result::OK != m_pub_debug_pathProvider.start())
    {
        ErrorLog("failed to start ACRT::autoware_auto_planning_msgs::msg::PathWithLaneIdProvider");
        return false;
    }
    //Start the service(ACRT::visualization_msgs::msg::MarkerArrayProvider)
    if (acfw::cm::Result::OK != m_pub_virtual_wallProvider.start())
    {
        ErrorLog("failed to start ACRT::visualization_msgs::msg::MarkerArrayProvider");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::StopReasonArrayProvider)
    if (acfw::cm::Result::OK != m_pub_stop_reasonProvider.start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::StopReasonArrayProvider");
        return false;
    }
    //Start the service(ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayProvider)
    if (acfw::cm::Result::OK != m_pub_infrastructure_commandsProvider.start())
    {
        ErrorLog("failed to start ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArrayProvider");
        return false;
    }
    //Start the service(ACRT::tier4_debug_msgs::msg::Float64StampedProvider)
    if (acfw::cm::Result::OK != m_processing_time_publisherProvider.start())
    {
        ErrorLog("failed to start ACRT::tier4_debug_msgs::msg::Float64StampedProvider");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitProvider)
    if (acfw::cm::Result::OK != m_pub_vel_limitProvider.start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitProvider");
        return false;
    }
    //Start the service(ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider)
    if (acfw::cm::Result::OK != m_pub_clear_vel_limitProvider.start())
    {
        ErrorLog("failed to start ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider");
        return false;
    }
    return true;
}

//It will be called when the state of the service is changed
void SceneInterfaceModuleBase::onPubDebugState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool SceneInterfaceModuleBase::initPubDebug()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_debug",
            module::ConfigurationModule::ServiceRole::Server);
    // Convert spec to std::string
    std::string spec_str(spec);

    // List of valid module names
    const std::vector<std::string> valid_modules = {
        "blind_spot", "crosswalk", "walkway", "detection_area",
        "intersection", "merge_from_private", "no_stopping_area", "occlusion_spot", "run_out",
        "stop_line", "traffic_light", "virtual_traffic_light", "speed_bump"
    };

    // Check if module_name_ is valid, otherwise use detection_area as default
    std::string topic_name = "detection_area";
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

    InfoLog("provider spec is %s.", spec_str.c_str());
    auto res = m_pub_debugProvider.create(spec_str.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_debugProvider.enableStateInSchedule();
        m_pub_debugProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pub_debugProvider.setPriority(comm::Priority::Medium);
        m_pub_debugProvider.setWeight(1);
        m_pub_debugProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SceneInterfaceModuleBase::onPubDebugState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void SceneInterfaceModuleBase::onPubDebugPathState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::autoware_auto_planning_msgs::msg::PathWithLaneId is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool SceneInterfaceModuleBase::initPubDebugPath()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_debug_path",
            module::ConfigurationModule::ServiceRole::Server);
    // Convert spec to std::string
    std::string spec_str(spec);

    // List of valid module names
    const std::vector<std::string> valid_modules = {
        "blind_spot", "crosswalk", "walkway", "detection_area",
        "intersection", "merge_from_private", "no_stopping_area", "occlusion_spot", "run_out",
        "stop_line", "traffic_light", "virtual_traffic_light", "speed_bump"
    };

    // Check if module_name_ is valid, otherwise use detection_area as default
    std::string topic_name = "detection_area";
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

    InfoLog("provider spec is %s.", spec_str.c_str());
    auto res = m_pub_debug_pathProvider.create(spec_str.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_debug_pathProvider.enableStateInSchedule();
        m_pub_debug_pathProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pub_debug_pathProvider.setPriority(comm::Priority::Medium);
        m_pub_debug_pathProvider.setWeight(1);
        m_pub_debug_pathProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SceneInterfaceModuleBase::onPubDebugPathState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void SceneInterfaceModuleBase::onPubVirtualWallState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool SceneInterfaceModuleBase::initPubVirtualWall()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_virtual_wall",
            module::ConfigurationModule::ServiceRole::Server);
    // Convert spec to std::string
    std::string spec_str(spec);

    // List of valid module names
    const std::vector<std::string> valid_modules = {
        "blind_spot", "crosswalk", "walkway", "detection_area",
        "intersection", "merge_from_private", "no_stopping_area", "occlusion_spot", "run_out",
        "stop_line", "traffic_light", "virtual_traffic_light", "speed_bump"
    };

    // Check if module_name_ is valid, otherwise use detection_area as default
    std::string topic_name = "detection_area";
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

    InfoLog("provider spec is %s.", spec_str.c_str());
    auto res = m_pub_virtual_wallProvider.create(spec_str.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_virtual_wallProvider.enableStateInSchedule();
        m_pub_virtual_wallProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pub_virtual_wallProvider.setPriority(comm::Priority::Medium);
        m_pub_virtual_wallProvider.setWeight(1);
        m_pub_virtual_wallProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SceneInterfaceModuleBase::onPubVirtualWallState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void SceneInterfaceModuleBase::onPubStopReasonState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::StopReasonArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool SceneInterfaceModuleBase::initPubStopReason()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_stop_reason",
            module::ConfigurationModule::ServiceRole::Server);

    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_stop_reasonProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_stop_reasonProvider.enableStateInSchedule();
        m_pub_stop_reasonProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pub_stop_reasonProvider.setPriority(comm::Priority::Medium);
        m_pub_stop_reasonProvider.setWeight(1);
        m_pub_stop_reasonProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SceneInterfaceModuleBase::onPubStopReasonState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


//It will be called when the state of the service is changed
void SceneInterfaceModuleBase::onPubInfrastructureCommandsState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_v2x_msgs::msg::InfrastructureCommandArray is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool SceneInterfaceModuleBase::initPubInfrastructureCommands()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_infrastructure_commands",
            module::ConfigurationModule::ServiceRole::Server);

    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_infrastructure_commandsProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_infrastructure_commandsProvider.enableStateInSchedule();
        m_pub_infrastructure_commandsProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_pub_infrastructure_commandsProvider.setPriority(comm::Priority::Medium);
        m_pub_infrastructure_commandsProvider.setWeight(1);
        m_pub_infrastructure_commandsProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SceneInterfaceModuleBase::onPubInfrastructureCommandsState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}

//It will be called when the state of the service is changed
void SceneInterfaceModuleBase::onProcessingTimePublisherState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_debug_msgs::msg::Float64Stamped is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool SceneInterfaceModuleBase::initProcessingTimePublisher()
{
    using namespace acfw::rte;

    // List of valid module names
    const std::vector<std::string> valid_modules = {
        "blind_spot", "crosswalk", "walkway", "detection_area",
        "intersection", "merge_from_private", "no_stopping_area", "occlusion_spot", "run_out",
        "stop_line", "traffic_light", "virtual_traffic_light", "speed_bump"
    };

    // Check if module_name_ is valid, otherwise use detection_area as default
    std::string topic_name = "detection_area";
    if (std::find(valid_modules.begin(), valid_modules.end(), module_name_) != valid_modules.end()) {
        topic_name = module_name_;
    }

    // Build topic path
    std::string topic_path = "rt/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/debug/" + topic_name + "/processing_time_ms";

    // Common JSON template
    const char* spec_template = R"({
        "name": "processing_time_publisher",
        "role": "server",
        "type": "ACRT::tier4_debug_msgs::msg::Float64Stamped",
        "class": "event",
        "endpoints": [
            {
                "type": "dds",
                "config": {
                  "topic": "",
                  "domain": 0
                }
            }
        ],
        "heartbeat_interval": 1000,
        "heartbeat_timeout": 3000,
        "meta": "{\"endpoint_auto_select\":false}"
    })";

    std::string err;
    auto original = utils::Json::parse(spec_template, err);
    if (!err.empty()) {
        ErrorLog("Failed to parse JSON spec: %s", err.c_str());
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

            newEndpoint_config["topic"] = topic_path;
            newEndpoint_config["domain"] = domain_id_;

            newEndpoint["config"] = std::move(newEndpoint_config);
            newEndpoints.push_back(std::move(newEndpoint));
        }
        root["endpoints"] = newEndpoints;
    }

    std::string spec = utils::Json(root).dump();

    InfoLog("provider spec is %s.", spec.c_str());
    auto res = m_processing_time_publisherProvider.create(spec.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_processing_time_publisherProvider.enableStateInSchedule();
        m_processing_time_publisherProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_processing_time_publisherProvider.setPriority(comm::Priority::Medium);
        m_processing_time_publisherProvider.setWeight(1);
        m_processing_time_publisherProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SceneInterfaceModuleBase::onProcessingTimePublisherState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}

//It will be called when the state of the service is changed
void SceneInterfaceModuleBase::onPubVelLimitState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::VelocityLimit is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool SceneInterfaceModuleBase::initPubVelLimit()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_vel_limit",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_vel_limitProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_vel_limitProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SceneInterfaceModuleBase::onPubVelLimitState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}

//It will be called when the state of the service is changed
void SceneInterfaceModuleBase::onPubClearVelLimitState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand is called with state = %d.", static_cast<int>(state));
}


//It will be called when the body context is initialized
bool SceneInterfaceModuleBase::initPubClearVelLimit()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("pub_clear_vel_limit",
            module::ConfigurationModule::ServiceRole::Server);
    InfoLog("provider spec is %s.", spec);
    auto res = m_pub_clear_vel_limitProvider.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_pub_clear_vel_limitProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SceneInterfaceModuleBase::onPubClearVelLimitState, *this));
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}


}
}