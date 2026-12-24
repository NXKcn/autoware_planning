#include "module_utils/scene_interface.h"
#include "acfw/rte/utils/Json.h"

#include <unordered_map>
#include <vector>

namespace module_utils
{

/** \brief 处理 MarkerArray JSON spec，替换 domain_id 和 topic */
void SceneInterface::processMarkerArrayJsonSpec() {
  using namespace acfw::rte;

  // Map module names to their corresponding topic names
  static const std::unordered_map<std::string, std::string> name_to_topic = {
      {"SideShift", "debug/sideshift"},
      {"Avoidance", "debug/avoidance"},
      {"LaneFollowing", "debug/lanefollowing"},
      {"LaneChange", "debug/lanechange"},
      {"PullOver", "debug/pullover"},
      {"PullOut", "debug/pullout"},
      {"DeviationRecovery", "debug/deviationrecovery"},
      {"DrivableArea", "drivable_area_boundary"},
      {"Bound", "debug/bound"}
  };

  auto it = name_to_topic.find(name_);
  std::string topic_suffix = (it != name_to_topic.end()) ? it->second : "markerarray";
  std::string full_topic = "rt/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/" + topic_suffix;

  const char* spec_template = R"({
    "name": "MarkerArrayPub",
    "role": "server",
    "type": "visualization_msgs::msg::MarkerArray",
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

  std::string err;
  auto original = utils::Json::parse(spec_template, err);
  if (!err.empty()) {
    ErrorLog("Failed to parse JSON spec: %s", err.c_str());
    return;
  }

  auto root = original.objectItems();
  auto endpoints = root["endpoints"].arrayItems();

  if (!endpoints.empty()) {
    utils::Json::Array newEndpoints;
    for (auto& endpoint : endpoints) {
      utils::Json::Object newEndpoint;
      newEndpoint["type"] = endpoint["type"];
      utils::Json::Object newEndpoint_config;

      newEndpoint_config["topic"] = full_topic;
      newEndpoint_config["domain"] = domain_id_;

      newEndpoint["config"] = std::move(newEndpoint_config);
      newEndpoints.push_back(std::move(newEndpoint));
    }
    root["endpoints"] = newEndpoints;
  }

  spec_ = utils::Json(root).dump();
  InfoLog("MarkerArray spec: %s", spec_.c_str());
}

bool SceneInterface::initMarkerarraypub()
{
    InfoLog("provider spec is %s.", spec_.c_str());
    auto res = m_markerArrayPubProvider.create(spec_.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_markerArrayPubProvider.enableStateInSchedule();
        m_markerArrayPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_markerArrayPubProvider.setPriority(comm::Priority::Medium);
        m_markerArrayPubProvider.setWeight(1);
        m_markerArrayPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SceneInterface::onMarkerarraypubState, *this));
        res = m_markerArrayPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}
void SceneInterface::onMarkerarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider visualization_msgs::msg::MarkerArray is called with state = %d.", static_cast<int>(state));
}

void SceneInterface::publishMarkerArray(AC_ROS::visualization_msgs::msg::MarkerArray* ptr_)
{
    m_pub_.markers = ptr_->markers;
    m_markerArrayPubProvider.sendEvent(&m_pub_);
}

// bool SceneInterface::setData(AC_ROS::visualization_msgs::msg::MarkerArray* ptr_)
// {
//     mutex_.lock();
//     m_pub_.markers = ptr_->markers;
//     mutex_.unlock();
//     return true;
// }

// bool SceneInterface::initTimer(const int &period_ms, const int &delay)
// {
//     timer_.create(*this,
//         std::chrono::milliseconds(period_ms),
//         utils::FunctionBuilder(&SceneInterface::run, *this));
//     timer_.startAfter(std::chrono::seconds(delay));

//     return true;
// }

// void SceneInterface::run(const core::ContextInfo& context, services::Timer::CycleId cycle)
// {
// //   std::cout << " SceneInterface::run::name = " << name_ << std::endl;
//   mutex_.lock();
//   m_markerArrayPubProvider.sendEvent(&m_pub_);
//   mutex_.unlock();
// }

}  // namespace module_utils
