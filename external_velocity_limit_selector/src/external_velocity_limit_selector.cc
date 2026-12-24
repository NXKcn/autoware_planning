#include "external_velocity_limit_selector.h"
#include <chrono>
#include "acfw/rte/services/Logger.h"

#include <cmath>
#include <time_utils/time_utils.h>

namespace wch_design
{
namespace planning
{

External_velocity_limit_selector::External_velocity_limit_selector(
    acfw::rte::exec::Runnable::RunnableId runnableId,
    std::string runnableConfig)
    : External_velocity_limit_selectorBase(runnableId, runnableConfig)
{
    acfw::cs::client::CSClient& paramClient = acfw::cs::client::CSClient::instance();
    acfw::cs::client::ErrorCode result = paramClient.start("conf/user_parameters.json");
    
    if (result == acfw::cs::client::ErrorCode::SUCCESS)
    {
        InfoLog("External_velocity_limit_selector constructor, cs init success");
    }
    else if (result == acfw::cs::client::ErrorCode::ALREADY_INITIALIZED)
    {
        InfoLog("External_velocity_limit_selector constructor, cs is already");
    }
    else
    {
        WarnLog("External_velocity_limit_selector constructor, cs init fail : %d", (int)result);
    }
}

// Initialize the runnable instance when it starts
bool External_velocity_limit_selector::init() noexcept
{
    auto ret = External_velocity_limit_selectorBase::init();
    if (!ret)
    {
        ErrorLog("External_velocity_limit_selector runnable init failure !");
        return false;
    }

    auto& p           = node_param_;
    acfw::cs::client::CSValue csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "max_velocity"});
    max_velocity_ = csValue;
    p.max_velocity    = max_velocity_;
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "normal_min_acc"});
    normal_min_acc_ = csValue;
    p.normal_min_acc  = normal_min_acc_;
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "normal_max_acc"});
    normal_max_acc_ = csValue;
    p.normal_max_acc  = normal_max_acc_;
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "normal_min_jerk"});
    normal_min_jerk_ = csValue;
    p.normal_min_jerk = normal_min_jerk_;
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "normal_max_jerk"});
    normal_max_jerk_ = csValue;
    p.normal_max_jerk = normal_max_jerk_;
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "limit_min_acc"});
    limit_min_acc_ = csValue;
    p.limit_min_acc   = limit_min_acc_;
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "limit_max_acc"});
    limit_max_acc_ = csValue;
    p.limit_max_acc   = limit_max_acc_;
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "limit_min_jerk"});
    limit_min_jerk_ = csValue;
    p.limit_min_jerk  = limit_min_jerk_;
    csValue = acfw::cs::client::CSClient::instance().get({CS_LOADER_SPACE, "limit_max_jerk"});
    limit_max_jerk_ = csValue;
    p.limit_max_jerk  = limit_max_jerk_;

    return true;
}

VelocityLimit getHardestLimit(
    const std::unordered_map<std::string, VelocityLimit>& velocity_limits,
    const External_velocity_limit_selector::NodeParam& node_param)
{
    VelocityLimit hardest_limit{};
    hardest_limit.max_velocity = node_param.max_velocity;

    VelocityLimitConstraints normal_constraints{};
    normal_constraints.min_acceleration = node_param.normal_min_acc;
    normal_constraints.min_jerk         = node_param.normal_min_jerk;
    normal_constraints.max_jerk         = node_param.normal_max_jerk;

    double hardest_max_velocity = node_param.max_velocity;
    double hardest_max_jerk     = 0.0;

    for (const auto& limit : velocity_limits)
    {
        // guard nan, inf
        const auto max_velocity = std::isfinite(limit.second.max_velocity)
            ? limit.second.max_velocity
            : node_param.max_velocity;

        // find hardest max velocity
        if (max_velocity < hardest_max_velocity)
        {
            hardest_limit.stamp        = limit.second.stamp;
            hardest_limit.max_velocity = max_velocity;
            hardest_max_velocity       = max_velocity;
        }

        const auto constraints = limit.second.use_constraints
                && std::isfinite(limit.second.constraints.max_jerk)
            ? limit.second.constraints
            : normal_constraints;

        // find hardest jerk
        if (hardest_max_jerk < constraints.max_jerk)
        {
            hardest_limit.constraints     = constraints;
            hardest_limit.use_constraints = true;
            hardest_max_jerk              = constraints.max_jerk;
        }
    }

    return hardest_limit;
}

ACRT::tier4_planning_msgs::msg::VelocityLimit
External_velocity_limit_selector::msg_to_event(
    const VelocityLimit& velocity_limit)
{
    ACRT::tier4_planning_msgs::msg::VelocityLimit event;
    event.stamp           = velocity_limit.stamp;
    event.max_velocity    = velocity_limit.max_velocity;
    event.use_constraints = velocity_limit.use_constraints;
    event.constraints.min_acceleration
        = velocity_limit.constraints.min_acceleration;
    event.constraints.max_jerk = velocity_limit.constraints.max_jerk;
    event.constraints.min_jerk = velocity_limit.constraints.min_jerk;
    event.sender               = velocity_limit.sender;

    return event;
}

VelocityLimit External_velocity_limit_selector::event_to_msg(
    const ACRT::tier4_planning_msgs::msg::VelocityLimit& event)
{
    VelocityLimit velocity_limit;
    velocity_limit.stamp           = event.stamp;
    velocity_limit.max_velocity    = event.max_velocity;
    velocity_limit.use_constraints = event.use_constraints;
    velocity_limit.constraints.min_acceleration
        = event.constraints.min_acceleration;
    velocity_limit.constraints.max_jerk = event.constraints.max_jerk;
    velocity_limit.constraints.min_jerk = event.constraints.min_jerk;
    velocity_limit.sender               = event.sender;

    return velocity_limit;
}

VelocityLimitClearCommand External_velocity_limit_selector::event_to_msg(
    const ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand& event)
{
    VelocityLimitClearCommand velocity_limit_clear_command;
    velocity_limit_clear_command.stamp   = event.stamp;
    velocity_limit_clear_command.command = event.command;
    velocity_limit_clear_command.sender  = event.sender;

    return velocity_limit_clear_command;
}

void External_velocity_limit_selector::onSubExternalVelocityLimitFromApiEvent(
    const core::ContextInfo& ctx,
    const ACRT::tier4_planning_msgs::msg::VelocityLimit* event)
{
    DebugLog("set velocity limit. sender:%s", event->sender.c_str());
    VelocityLimit msg = event_to_msg(*event);
    setVelocityLimitFromAPI(msg);

    const auto velocity_limit = getCurrentVelocityLimit();
    publishVelocityLimit(velocity_limit);
}

void External_velocity_limit_selector::
    onSubExternalVelocityLimitFromInternalEvent(const core::ContextInfo& ctx,
        const ACRT::tier4_planning_msgs::msg::VelocityLimit* event)
{
    DebugLog("set velocity limit. sender:%s", event->sender.c_str());
    setVelocityLimitFromInternal(event_to_msg(*event));

    const auto velocity_limit = getCurrentVelocityLimit();
    publishVelocityLimit(velocity_limit);
}

void External_velocity_limit_selector::onSubVelocityLimitClearCommandEvent(
    const core::ContextInfo& ctx,
    const ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommand* event)
{
    if (!event->command)
    {
        return;
    }

    clearVelocityLimit(event->sender);

    const auto velocity_limit = getCurrentVelocityLimit();
    publishVelocityLimit(velocity_limit);
}

void External_velocity_limit_selector::publishVelocityLimit(
    const VelocityLimit& velocity_limit)
{
    ACRT::tier4_planning_msgs::msg::VelocityLimit event
        = msg_to_event(velocity_limit);
    m_pub_external_velocity_limit_Provider.sendEvent(&event);
}

void External_velocity_limit_selector::setVelocityLimitFromAPI(
    const VelocityLimit& velocity_limit)
{
    const std::string sender = "api";

    if (velocity_limit_table_.count(sender) == 0)
    {
        velocity_limit_table_.emplace(sender, velocity_limit);
    }
    else
    {
        velocity_limit_table_.at(sender) = velocity_limit;
        DebugLog("overwrite velocity limit. sender:%s", sender.c_str());
    }

    updateVelocityLimit();
}

void External_velocity_limit_selector::setVelocityLimitFromInternal(
    const VelocityLimit& velocity_limit)
{
    const auto sender = velocity_limit.sender;

    if (velocity_limit_table_.count(sender) == 0)
    {
        velocity_limit_table_.emplace(sender, velocity_limit);
    }
    else
    {
        velocity_limit_table_.at(sender) = velocity_limit;
        DebugLog("overwrite velocity limit. sender:%s", sender.c_str());
    }

    updateVelocityLimit();
}

void External_velocity_limit_selector::clearVelocityLimit(
    const std::string& sender)
{
    if (velocity_limit_table_.empty())
    {
        WarnLog("no velocity limit has been set from internal.");
        updateVelocityLimit();
        return;
    }

    velocity_limit_table_.erase(sender);

    updateVelocityLimit();
}

void External_velocity_limit_selector::updateVelocityLimit()
{
    if (velocity_limit_table_.empty())
    {
        VelocityLimit default_velocity_limit{};
        default_velocity_limit.stamp = migration_utils::getTimeStampNow();
        default_velocity_limit.max_velocity = node_param_.max_velocity;

        hardest_limit_ = default_velocity_limit;

        DebugLog(
            "no velocity limit has been set or latest velocity limit has been "
            "already cleared.");

        return;
    }

    hardest_limit_ = getHardestLimit(velocity_limit_table_, node_param_);
}

// Export the runnable(External_velocity_limit_selector) definition for external
// loader
EXPORT_RUNNABLE_DEFINITION(External_velocity_limit_selector)

}  // namespace planning
}  // namespace wch_design
