#ifndef MODULE_UTILS_SCENE_INTERFACE_H_
#define MODULE_UTILS_SCENE_INTERFACE_H_

#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"

#include "visualization_msgs_ros2_event.h"

#include <iostream>
#include <memory>
#include <vector>

using namespace acfw::rte;

namespace module_utils
{

class SceneInterface : public exec::Module
{
public:
  SceneInterface(exec::Runnable& r, const std::string & name, int domain_id = 0)
    : Module(r), name_(name), domain_id_(domain_id) {
    // std::cout << " Constructor:SceneInterface():name:" << name_ << std::endl;
  }

  bool startup(){
    // Process spec with domain_id
    processMarkerArrayJsonSpec();

    if (!initMarkerarraypub()){
        ErrorLog("failed to init initMarkerarraypub");
        return false;
    }

    // if (!initTimer(50, 0))
    // {
    //     ErrorLog("failed to init timer");
    //     return false;
    // }

    // std::cout << " SceneInterface startup():name:" << name_ << std::endl;
    return true;
  }
  // bool initTimer(const int &period_ms, const int &delay);
  // bool setData(AC_ROS::visualization_msgs::msg::MarkerArray* ptr_);
  void publishMarkerArray(AC_ROS::visualization_msgs::msg::MarkerArray* ptr_);
private:
  std::string name_;
  // std::mutex mutex_;
  // services::Timer timer_;
  ACRT::visualization_msgs::msg::MarkerArray m_pub_;
  void onMarkerarraypubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
  bool initMarkerarraypub();
  // void run(const core::ContextInfo& context, services::Timer::CycleId cycle);

  /** \brief 处理 MarkerArray JSON spec，替换 domain_id 和 topic */
  void processMarkerArrayJsonSpec();

  comm::SOAService<ACRT::visualization_msgs::msg::MarkerArrayProvider> m_markerArrayPubProvider;

  // domain ID and processed spec
  int domain_id_;
  std::string spec_;
};

}  // namespace module_utils

#endif  // MODULE_UTILS_SCENE_INTERFACE_H_
