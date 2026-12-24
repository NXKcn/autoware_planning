#include "freespace_planner.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace wch_design
{
namespace planning
{

//It will be called when the state of the service is changed
void Freespace_planner::onDebugPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onDebugPoseArrayPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initDebugPoseArrayPub()
{
    auto ret = Freespace_plannerBase::initDebugPoseArrayPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseArray::allocate(&m_debug_pose_array_pub_Provider);
    m_debug_pose_array_pub_Provider.sendEvent(event);
    ACRT::geometry_msgs::msg::PoseArray::free(event, &m_debug_pose_array_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Freespace_planner::onDebugPartialPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onDebugPartialPoseArrayPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initDebugPartialPoseArrayPub()
{
    auto ret = Freespace_plannerBase::initDebugPartialPoseArrayPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseArray::allocate(&m_debug_partial_pose_array_pub_Provider);
    m_debug_partial_pose_array_pub_Provider.sendEvent(event);
    ACRT::geometry_msgs::msg::PoseArray::free(event, &m_debug_partial_pose_array_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Freespace_planner::onDebugPartialEbPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onDebugPartialEbPoseArrayPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initDebugPartialEbPoseArrayPub()
{
    auto ret = Freespace_plannerBase::initDebugPartialEbPoseArrayPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseArray::allocate(&m_debug_partial_eb_pose_array_pub_Provider);
    m_debug_partial_eb_pose_array_pub_Provider.sendEvent(event);
    ACRT::geometry_msgs::msg::PoseArray::free(event, &m_debug_partial_eb_pose_array_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Freespace_planner::onDebugSqpPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onDebugSqpPoseArrayPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initDebugSqpPoseArrayPub()
{
    auto ret = Freespace_plannerBase::initDebugSqpPoseArrayPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseArray::allocate(&m_debug_sqp_pose_array_pub_Provider);
    m_debug_sqp_pose_array_pub_Provider.sendEvent(event);
    ACRT::geometry_msgs::msg::PoseArray::free(event, &m_debug_sqp_pose_array_pub_Provider);
#endif

    return ret;
}


//It will be called when the state of the service is changed
void Freespace_planner::onDebugNewSqpPoseArrayPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Freespace_plannerBase::onDebugNewSqpPoseArrayPubState(ctx, state);
}


//It will be called when the body context is initialized
bool Freespace_planner::initDebugNewSqpPoseArrayPub()
{
    auto ret = Freespace_plannerBase::initDebugNewSqpPoseArrayPub();

    //For example, following code needs to be moved to appropriate place based on the business, also fill the event as need
#ifdef __EXAMPLE__
    auto event = ACRT::geometry_msgs::msg::PoseArray::allocate(&m_debug_new_sqp_pose_array_pub_Provider);
    m_debug_new_sqp_pose_array_pub_Provider.sendEvent(event);
    ACRT::geometry_msgs::msg::PoseArray::free(event, &m_debug_new_sqp_pose_array_pub_Provider);
#endif

    return ret;
}




}
}