#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service(ACRT::kq_msgs::srv::ClearObjectCostmapCallee) is changed
void Costmap_generator::onClearServiceState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onClearServiceState(ctx, state);
}


//It will be called when the caller calls this method(ACRT::kq_msgs::srv::ClearObjectCostmapCallee)
void Costmap_generator::onCallMethodClearService(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::kq_msgs::srv::ClearObjectCostmapParams* param)
{
    ACRT::kq_msgs::srv::ClearObjectCostmapReturn responses;
    if(!costmap_.exists(LayerName::objects)){
        InfoLog("objects costmap not exist ,cannot clear ");
        responses.response = true;
        auto r = m_clear_service_Callee.reply(callRef,acfw::cm::Result::OK,&responses);
        return;
    }

    try{
        costmap_[LayerName::objects].setConstant(grid_min_value_);

        costmap_[LayerName::combined] = generateCombinedCostmap();
        publishCostmap(costmap_);
        responses.response = true;
        InfoLog("clear objects costmap success");
    }catch(const std::exception& e){
        responses.response = false;
        InfoLog("clear objects costmap failed: %s", e.what());
    }
    auto r = m_clear_service_Callee.reply(callRef,acfw::cm::Result::OK,&responses);
}


//It will be called when the body context is initialized
bool Costmap_generator::initClearService()
{
    return Costmap_generatorBase::initClearService();
}




}
}