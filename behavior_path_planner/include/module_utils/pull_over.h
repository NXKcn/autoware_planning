#ifndef MODULE_UTILS_PULL_OVER_H_
#define MODULE_UTILS_PULL_OVER_H_

#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"

#include "geometry_msgs_ros2_event.h"

#include <iostream>
#include <memory>
#include <vector>

using namespace acfw::rte;

namespace module_utils
{

class PullOver : public exec::Module
{
public:
  PullOver(exec::Runnable& r, int domain_id = 0) : Module(r), domain_id_(domain_id) {
    // std::cout << " Constructor:PullOver !!! " << std::endl;
  }

  bool startup(){
    // Process spec with domain_id
    processPoseStampedJsonSpec();

    if (!initPosestampedpub()){
        ErrorLog("failed to init initPosestampedpub");
        return false;
    }

    // if (!initTimer(50, 0))
    // {
    //     ErrorLog("failed to init timer");
    //     return false;
    // }

    // std::cout << " PullOver startup() !!!" << std::endl;
    return true;
  }
  // bool initTimer(const int &period_ms, const int &delay);
  // bool setData(AC_ROS::geometry_msgs::msg::PoseStamped* ptr_);
  void publishPoseStamped(AC_ROS::geometry_msgs::msg::PoseStamped* ptr_);
  
private:
  // std::mutex mutex_;
  services::Timer timer_;
  ACRT::geometry_msgs::msg::PoseStamped m_pub_;
  void onPosestampedpubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
  bool initPosestampedpub();
  // void run(const core::ContextInfo& context, services::Timer::CycleId cycle);

  /** \brief 处理 PoseStamped JSON spec，替换 domain_id */
  void processPoseStampedJsonSpec();

  comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedProvider> m_PoseStampedPubProvider;

  // domain ID and processed spec
  int64_t domain_id_;
  std::string spec_;
};

}  // namespace module_utils

#endif  // MODULE_UTILS_H_
