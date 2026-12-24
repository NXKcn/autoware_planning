#include "module_utils/pull_over.h"
#include "acfw/rte/utils/Json.h"

#include <vector>

namespace module_utils
{

//It will be called when the state of the service is changed
void PullOver::onPosestampedpubState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventProvider geometry_msgs::msg::onPosestampedpubState is called with state = %d.", static_cast<int>(state));
}

/** \brief 处理 PoseStamped JSON spec，替换 domain_id */
void PullOver::processPoseStampedJsonSpec() {
  using namespace acfw::rte;

  const char* spec_template = R"({
    "name": "PoseStampedPub",
    "role": "server",
    "type": "geometry_msgs::msg::PoseStamped",
    "class": "event",
    "endpoints": [{
      "type": "dds",
      "config": {
        "topic": "rt/planning/scenario_planning/modified_goal",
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

      auto original_config = endpoint["config"].objectItems();
      if (original_config.find("topic") != original_config.end()) {
        newEndpoint_config["topic"] = original_config["topic"];
      }
      newEndpoint_config["domain"] = domain_id_;

      newEndpoint["config"] = std::move(newEndpoint_config);
      newEndpoints.push_back(std::move(newEndpoint));
    }
    root["endpoints"] = newEndpoints;
  }

  spec_ = utils::Json(root).dump();
  InfoLog("PoseStamped spec: %s", spec_.c_str());
}

//It will be called when the body context is initialized
bool PullOver::initPosestampedpub()
{
    InfoLog("provider spec is %s.", spec_.c_str());
    auto res = m_PoseStampedPubProvider.create(spec_.c_str(), *this);
    if (res == acfw::cm::Result::OK)
    {
        m_PoseStampedPubProvider.enableStateInSchedule();
        m_PoseStampedPubProvider.enablePolicy(comm::DispatchPolicy::Default);
        m_PoseStampedPubProvider.setPriority(comm::Priority::Medium);
        m_PoseStampedPubProvider.setWeight(1);
        m_PoseStampedPubProvider.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&PullOver::onPosestampedpubState, *this));
        res = m_PoseStampedPubProvider.start();
    }
    else
    {
        ErrorLog("Fails to create event provider service.");
    }

    return res == acfw::cm::Result::OK;
}
void PullOver::publishPoseStamped(AC_ROS::geometry_msgs::msg::PoseStamped* ptr_)
{
  m_pub_.header = ptr_->header;
  m_pub_.pose = ptr_->pose;
  m_PoseStampedPubProvider.sendEvent(&m_pub_);
}

// bool PullOver::setData(AC_ROS::geometry_msgs::msg::PoseStamped* ptr_)
// {
//   mutex_.lock();
//   m_pub_.header = ptr_->header;
//   m_pub_.pose = ptr_->pose;
//   mutex_.unlock();
//   return true;
// }

// bool PullOver::initTimer(const int &period_ms, const int &delay)
// {
//     timer_.create(*this,
//         std::chrono::milliseconds(period_ms),
//         utils::FunctionBuilder(&PullOver::run, *this));
//     timer_.startAfter(std::chrono::seconds(delay));

//     return true;
// }

// void PullOver::run(const core::ContextInfo& context, services::Timer::CycleId cycle)
// {
//   // std::cout << " PullOver::run !!!" << std::endl;
//   mutex_.lock();
//   m_PoseStampedPubProvider.sendEvent(&m_pub_);
//   mutex_.unlock();
// }
}  // namespace module_utils
