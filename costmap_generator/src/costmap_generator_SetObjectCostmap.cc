#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service(ACRT::kq_msgs::srv::SetObjectCostmapCallee) is changed
void Costmap_generator::onObjectsServiceState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onObjectsServiceState(ctx, state);
}


//It will be called when the caller calls this method(ACRT::kq_msgs::srv::SetObjectCostmapCallee)
void Costmap_generator::onCallMethodObjectsService(const core::ContextInfo&, acfw::cm::Id callRef, const ACRT::kq_msgs::srv::SetObjectCostmapParams* param)
{
    ACRT::kq_msgs::srv::SetObjectCostmapReturn responses;
    auto objects_ptr = std::make_shared<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects>(
        param->SetObjectCostmap_Request.objects);
    InfoLog("objects_ptr:Received %zu ",objects_ptr->objects.size());

    try{
        costmap_[LayerName::objects] = generateObjectsCostmap(objects_ptr);
        costmap_[LayerName::combined] = generateCombinedCostmap();
        publishCostmap(costmap_);
        responses.response = true;
        InfoLog("set objects costmap success");
    }catch(const std::exception& e){
        responses.response = false;
        InfoLog("set objects costmap failed: %s", e.what());
    }
    auto r = m_objects_service_Callee.reply(callRef,acfw::cm::Result::OK,&responses);
}


//It will be called when the body context is initialized
bool Costmap_generator::initObjectsService()
{
    return Costmap_generatorBase::initObjectsService();
}




}
}