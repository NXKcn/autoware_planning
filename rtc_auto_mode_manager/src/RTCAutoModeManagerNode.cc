#include "RTCAutoModeManagerNode.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"
#include "cs/CSClient.h"
#include "cs/CSTypes.h"
#define PARAM_SPACE "planning__RTCAutoModeManagerNode"

namespace wch_design
{
namespace planning
{

//Initialize the runnable instance when it starts
bool RTCAutoModeManagerNode::init() noexcept
{   
    auto ret = RTCAutoModeManagerNodeBase::init();
    if (!ret)
    {
        ErrorLog("RTCAutoModeManagerNode runnable init failure !");
        return false;
    }

    // TODO: add other init code here by need
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");
    
    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("RTCAutoModeManagerNode constructor, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("RTCAutoModeManagerNode constructor, cs is already");
    }
    else
    {
        WarnLog("RTCAutoModeManagerNode constructor, cs init fail : %d", (int)result);
    }

    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "module_list"});
    std::vector<std::string> module_list = static_cast<acfw::cs::client::StringArray>(csValue);
    // yamlRead<std::vector<std::string>>(ros_params, "module_list", module_list, std::vector<std::string>());
    std::cout << "module_list contents:" << std::endl;
    for (const auto& module : module_list) {
        std::cout << module << std::endl;
    }

    csValue = acfw::cs::client::CSClient::instance().get({PARAM_SPACE, "default_enable_list"});
    std::vector<std::string> default_enable_list = static_cast<acfw::cs::client::StringArray>(csValue);
    // yamlRead<std::vector<std::string>>(ros_params, "default_enable_list", default_enable_list, std::vector<std::string>());
    std::cout << "default_enable_list contents:" << std::endl;
    for (const auto& module : default_enable_list) {
        std::cout << module << std::endl;
    }

    for (const auto & module_name : module_list) {
        const bool enabled =
        std::count(default_enable_list.begin(), default_enable_list.end(), module_name) != 0;
        // std::cout<< "module_name: " << module_name << " enabled: " << enabled << std::endl;
        if (module_name == "blind_spot") {
            startModule<blind_spot>(module_name, enabled);
        } else if (module_name == "crosswalk") {
            startModule<crosswalk>(module_name, enabled);
        } else if (module_name == "detection_area") {
            startModule<detection_area>(module_name, enabled);
        } else if (module_name == "intersection") {
            startModule<intersection>(module_name, enabled);
        } else if (module_name == "no_stopping_area") {
            startModule<no_stopping_area>(module_name, enabled);
        } else if (module_name == "traffic_light") {
            startModule<traffic_light>(module_name, enabled);
        } else if (module_name == "lane_change_left") {
            startModule<lane_change_left>(module_name, enabled);
        } else if (module_name == "lane_change_right") {
            startModule<lane_change_right>(module_name, enabled);
        } else if (module_name == "avoidance_left") {
            startModule<avoidance_left>(module_name, enabled);
        } else if (module_name == "avoidance_right") {
            startModule<avoidance_right>(module_name, enabled);
        } else if (module_name == "pull_over") {
            startModule<pull_over>(module_name, enabled);
        } else if (module_name == "pull_out") {
            startModule<pull_out>(module_name, enabled);
        }
    }

    return true;
}


//Export the runnable(RTCAutoModeManagerNode) definition for external loader
EXPORT_RUNNABLE_DEFINITION(RTCAutoModeManagerNode)


}
}