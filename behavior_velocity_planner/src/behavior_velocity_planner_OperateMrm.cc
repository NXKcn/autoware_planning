#include "behavior_velocity_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service(ACRT::tier4_system_msgs::srv::OperateMrmCallee) is changed
void Behavior_velocity_planner::onMrmServiceOperationState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Behavior_velocity_plannerBase::onMrmServiceOperationState(ctx, state);
}


//It will be called when the caller calls this method(ACRT::tier4_system_msgs::srv::OperateMrmCallee)
void Behavior_velocity_planner::onCallMethodMrmServiceOperation(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::tier4_system_msgs::srv::OperateMrmParams* param)
{

    if (param->OperateMrm_Request.operate == true) {
        
        planner_data_.comfortable_stop_enabled = true;
        InfoLog("舒适制动已激活");
    } else {
        planner_data_.comfortable_stop_enabled = false;
        InfoLog("舒适制动已取消");
        auto pre_comfort_stop = planner_manager_.getComfortableStopActive();
        if (pre_comfort_stop == true) {
            auto velocity_limit_clear_command = ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand::allocate(m_mrm_service_operationCallee.get());
            velocity_limit_clear_command->stamp = migration_utils::getTimeStampNow();
            velocity_limit_clear_command->command = true;
            velocity_limit_clear_command->sender = "comfort_stop";
            m_pub_clear_vel_limitProvider->sendEvent(velocity_limit_clear_command);
            InfoLog("pub clear velocity limit");
            ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand::free(velocity_limit_clear_command, m_mrm_service_operationCallee.get());
        }
    }
    
    // 使用SOA框架的reply方法发送响应
    ACRT::tier4_system_msgs::srv::OperateMrmReturn response;
    response.response.success = true;
    response.response.message = "Behavior_velocity_planner_operate_mrm";
    auto result = m_mrm_service_operationCallee->reply(callRef, acfw::cm::Result::OK, &response);
    if (result != acfw::cm::Result::OK) {
        ErrorLog("发送舒适停车服务响应失败: %d", static_cast<int>(result));
    }
}


//It will be called when the body context is initialized
bool Behavior_velocity_planner::initMrmServiceOperation()
{
    return Behavior_velocity_plannerBase::initMrmServiceOperation();
}




}
}