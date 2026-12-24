#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service is changed
void Costmap_generator::onIsinlanesubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onIsinlanesubState(ctx, state);
}


//It will be called when the message of the service is received
void Costmap_generator::onIsinlanesubEvent(const core::ContextInfo&, const ACRT::std_msgs::msg::Bool* event)
{
    //TODO: you need to process this message
    // is_in_lane_ = event->data;
}


//It will be called when the body context is initialized
bool Costmap_generator::initIsinlanesub()
{
    return Costmap_generatorBase::initIsinlanesub();
}




}
}