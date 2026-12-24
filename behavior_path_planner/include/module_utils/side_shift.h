#ifndef MODULE_UTILS_SIDE_SHIFT_H_
#define MODULE_UTILS_SIDE_SHIFT_H_

#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"

#include "tier4_planning_msgs_ros2_event.h"

#include <iostream>
#include <memory>
#include <vector>

using namespace acfw::rte;

namespace module_utils
{

class SideShift : public exec::Module
{
public:
  SideShift(exec::Runnable& r, int domain_id = 0) : Module(r), domain_id_(domain_id) {
    // std::cout << " Constructor:SideShift !!! " << std::endl;
  }

  bool startup(){
    // Process spec with domain_id
    processLateralOffsetJsonSpec();

    if (!initLateralOffsetsub()){
        ErrorLog("failed to init initLateralOffsetsub");
        return false;
    }
    // std::cout << " SideShift startup() !!!" << std::endl;
    return true;
  }
  bool getData(AC_ROS::tier4_planning_msgs::msg::LateralOffset* ptr_);
private:
  std::mutex mutex_;
  AC_ROS::tier4_planning_msgs::msg::LateralOffset m_sub_;
  void onLateralOffsetsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
  void onLateralOffsetsubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::LateralOffset* event);
  bool initLateralOffsetsub();

  /** \brief 处理 LateralOffset JSON spec，替换 domain_id */
  void processLateralOffsetJsonSpec();

  comm::SOAService<ACRT::tier4_planning_msgs::msg::LateralOffsetConsumer> m_lateralOffsetSubConsumer;

  // domain ID and processed spec
  int domain_id_;
  std::string spec_;

};

}  // namespace module_utils

#endif  // MODULE_UTILS_SIDE_SHIFT_H_
