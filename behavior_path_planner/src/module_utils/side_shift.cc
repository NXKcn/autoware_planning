#include "module_utils/side_shift.h"
#include "acfw/rte/utils/Json.h"

#include <vector>

namespace module_utils
{

/** \brief 处理 LateralOffset JSON spec，替换 domain_id */
void SideShift::processLateralOffsetJsonSpec() {
  using namespace acfw::rte;

  const char* spec_template = R"({
    "class": "event",
    "role": "client",
    "type": "tier4_planning_msgs::msg::LateralOffset",
    "name": "LateralOffsetsub",
    "endpoints": [
      {
        "type": "dds",
        "config": {
          "topic": "rt/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/input/lateral_offset",
          "domain": 0
        }
      }
    ]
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

      auto original_config = endpoint["config"].objectItems();
      newEndpoint_config["topic"] = original_config["topic"];
      newEndpoint_config["domain"] = domain_id_;

      newEndpoint["config"] = std::move(newEndpoint_config);
      newEndpoints.push_back(std::move(newEndpoint));
    }
    root["endpoints"] = newEndpoints;
  }

  spec_ = utils::Json(root).dump();
  InfoLog("LateralOffset spec: %s", spec_.c_str());
}


//It will be called when the state of the service is changed
void SideShift::onLateralOffsetsubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer nav_msgs::msg::Odometry is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start nav_msgs::msg::Odometry consumer due service stopped");
        m_lateralOffsetSubConsumer.start();
    }
}


//It will be called when the message of the service is received
void SideShift::onLateralOffsetsubEvent(const core::ContextInfo& ctx, 
    const ACRT::tier4_planning_msgs::msg::LateralOffset* event)
{
    // Add data type transformation in the future 
    mutex_.lock();
    m_sub_.stamp = event->stamp;
    m_sub_.lateral_offset = event->lateral_offset;
    mutex_.unlock();
}


//It will be called when the body context is initialized
bool SideShift::initLateralOffsetsub()
{
    InfoLog("consumer spec is %s.", spec_.c_str());
    auto res = m_lateralOffsetSubConsumer.create(spec_.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_lateralOffsetSubConsumer.enableStateInSchedule();
        m_lateralOffsetSubConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_lateralOffsetSubConsumer.setPriority(comm::Priority::Medium);
        m_lateralOffsetSubConsumer.setWeight(1);
        m_lateralOffsetSubConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&SideShift::onLateralOffsetsubState, *this));
        m_lateralOffsetSubConsumer.registerHandler<ACRT::tier4_planning_msgs::msg::LateralOffset>(
            utils::FunctionBuilder(&SideShift::onLateralOffsetsubEvent, *this));
        res = m_lateralOffsetSubConsumer.start();
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}

bool SideShift::getData(AC_ROS::tier4_planning_msgs::msg::LateralOffset* ptr_)
{
    mutex_.lock();
    ptr_ = &m_sub_;
    mutex_.unlock();
    return true;
}

}  // namespace module_utils
