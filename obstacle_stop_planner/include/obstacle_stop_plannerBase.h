// Copyright 2025 AutoCore
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// NOTICE !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
// Do not change me, it will be automatically replaced by updating
// !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!

#pragma once

#include <chrono>
#include <memory>
#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "acfw/rte/comm/SOAService.h"
#include "acfw/rte/core/ContextInfo.h"
#include "acfw/rte/module/ConfigurationModule.h"

using namespace acfw::rte;



namespace ACRT {
namespace std_msgs {
namespace msg {
class UInt8;
}
}
}

namespace ACRT {
namespace std_msgs {
namespace msg {
class UInt8Consumer;
}
}
}




namespace ACRT {
namespace geometry_msgs {
namespace msg {
class PoseStamped;
}
}
}

namespace ACRT {
namespace geometry_msgs {
namespace msg {
class PoseStampedConsumer;
}
}
}




namespace ACRT {
namespace geometry_msgs {
namespace msg {
class AccelWithCovarianceStamped;
}
}
}

namespace ACRT {
namespace geometry_msgs {
namespace msg {
class AccelWithCovarianceStampedConsumer;
}
}
}




namespace ACRT {
namespace nav_msgs {
namespace msg {
class Odometry;
}
}
}

namespace ACRT {
namespace nav_msgs {
namespace msg {
class OdometryConsumer;
}
}
}




namespace ACRT {
namespace tier4_planning_msgs {
namespace msg {
class ExpandStopRange;
}
}
}

namespace ACRT {
namespace tier4_planning_msgs {
namespace msg {
class ExpandStopRangeConsumer;
}
}
}




namespace ACRT {
namespace autoware_auto_perception_msgs {
namespace msg {
class PredictedObjects;
}
}
}

namespace ACRT {
namespace autoware_auto_perception_msgs {
namespace msg {
class PredictedObjectsConsumer;
}
}
}




namespace ACRT {
namespace sensor_msgs {
namespace msg {
class PointCloud2;
}
}
}

namespace ACRT {
namespace sensor_msgs {
namespace msg {
class PointCloud2Consumer;
}
}
}




namespace ACRT {
namespace geometry_msgs {
namespace msg {
class PoseStamped;
}
}
}

namespace ACRT {
namespace geometry_msgs {
namespace msg {
class PoseStampedConsumer;
}
}
}




namespace ACRT {
namespace kq_msgs {
namespace msg {
class GoalReached;
}
}
}

namespace ACRT {
namespace kq_msgs {
namespace msg {
class GoalReachedConsumer;
}
}
}




namespace ACRT {
namespace std_msgs {
namespace msg {
class Int8;
}
}
}

namespace ACRT {
namespace std_msgs {
namespace msg {
class Int8Consumer;
}
}
}




namespace ACRT {
namespace geometry_msgs {
namespace msg {
class PoseStamped;
}
}
}

namespace ACRT {
namespace geometry_msgs {
namespace msg {
class PoseStampedConsumer;
}
}
}




namespace ACRT {
namespace tier4_planning_msgs {
namespace msg {
class VelocityLimit;
}
}
}

namespace ACRT {
namespace tier4_planning_msgs {
namespace msg {
class VelocityLimitConsumer;
}
}
}




namespace ACRT {
namespace autoware_auto_planning_msgs {
namespace msg {
class Trajectory;
}
}
}

namespace ACRT {
namespace autoware_auto_planning_msgs {
namespace msg {
class TrajectoryConsumer;
}
}
}




namespace ACRT {
namespace kq_msgs {
namespace msg {
class AebInformationProvider;
}
}
}



namespace ACRT {
namespace std_msgs {
namespace msg {
class BoolProvider;
}
}
}



namespace ACRT {
namespace tier4_planning_msgs {
namespace msg {
class VelocityLimitClearCommandProvider;
}
}
}



namespace ACRT {
namespace autoware_auto_planning_msgs {
namespace msg {
class TrajectoryProvider;
}
}
}



namespace ACRT {
namespace tier4_planning_msgs {
namespace msg {
class VelocityLimitProvider;
}
}
}



namespace ACRT {
namespace diagnostic_msgs {
namespace msg {
class DiagnosticStatusProvider;
}
}
}



namespace ACRT {
namespace std_msgs {
namespace msg {
class Bool;
}
}
}

namespace ACRT {
namespace std_msgs {
namespace msg {
class BoolConsumer;
}
}
}




namespace ACRT {
namespace autoware_auto_perception_msgs {
namespace msg {
class PredictedObjectsProvider;
}
}
}



namespace ACRT {
namespace geometry_msgs {
namespace msg {
class PoseStampedProvider;
}
}
}



namespace ACRT {
namespace kq_msgs {
namespace msg {
class PoseInMap;
}
}
}

namespace ACRT {
namespace kq_msgs {
namespace msg {
class PoseInMapConsumer;
}
}
}



#define SOA_CALLBACK_DECLARE_FOR_OBSTACLE_STOP_PLANNER() \
    void onDroppingBucketStateSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onDroppingBucketStateSubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::UInt8* event) override; \
    bool initDroppingBucketStateSub() override; \
    void onModifiedGoalSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onModifiedGoalSubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initModifiedGoalSub() override; \
    void onAccelerationSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onAccelerationSubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped* event) override; \
    bool initAccelerationSub() override; \
    void onKinematicStateSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onKinematicStateSubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event) override; \
    bool initKinematicStateSub() override; \
    void onExpandStopRangeSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onExpandStopRangeSubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::ExpandStopRange* event) override; \
    bool initExpandStopRangeSub() override; \
    void onObjectsSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onObjectsSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event) override; \
    bool initObjectsSub() override; \
    void onPointcloudSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPointcloudSubEvent(const core::ContextInfo& ctx, const ACRT::sensor_msgs::msg::PointCloud2* event) override; \
    bool initPointcloudSub() override; \
    void onStopPointSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onStopPointSubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initStopPointSub() override; \
    void onPlanning2controlSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPlanning2controlSubEvent(const core::ContextInfo& ctx, const ACRT::kq_msgs::msg::GoalReached* event) override; \
    bool initPlanning2controlSub() override; \
    void onPrioritySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPrioritySubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Int8* event) override; \
    bool initPrioritySub() override; \
    void onGoal2SubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onGoal2SubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event) override; \
    bool initGoal2Sub() override; \
    void onMaxVelocitySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onMaxVelocitySubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::VelocityLimit* event) override; \
    bool initMaxVelocitySub() override; \
    void onTrajectorySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onTrajectorySubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event) override; \
    bool initTrajectorySub() override; \
    void onAebInformationPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initAebInformationPub() override; \
    void onIsArrivedFixedpointarrivedPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initIsArrivedFixedpointarrivedPub() override; \
    void onClearVelocityLimitPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initClearVelocityLimitPub() override; \
    void onTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initTrajectoryPub() override; \
    void onMaxVelocityCandidatesPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initMaxVelocityCandidatesPub() override; \
    void onStopReasonPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initStopReasonPub() override; \
    void onPlanningStateSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPlanningStateSubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Bool* event) override; \
    bool initPlanningStateSub() override; \
    void onStopObjectPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initStopObjectPub() override; \
    void onStopPointPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    bool initStopPointPub() override; \
    void onPoseInMapSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state) override; \
    void onPoseInMapSubEvent(const core::ContextInfo& ctx, const ACRT::kq_msgs::msg::PoseInMap* event) override; \
    bool initPoseInMapSub() override;


namespace wch_design
{
namespace planning
{

class Obstacle_stop_plannerBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    Obstacle_stop_plannerBase(RunnableId runnableId, std::string runnableConfig);
    ~Obstacle_stop_plannerBase() noexcept;

    virtual bool init() noexcept override;

protected:
    virtual void onDroppingBucketStateSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onDroppingBucketStateSubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::UInt8* event);
    virtual bool initDroppingBucketStateSub();
    virtual void onModifiedGoalSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onModifiedGoalSubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initModifiedGoalSub();
    virtual void onAccelerationSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onAccelerationSubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::AccelWithCovarianceStamped* event);
    virtual bool initAccelerationSub();
    virtual void onKinematicStateSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onKinematicStateSubEvent(const core::ContextInfo& ctx, const ACRT::nav_msgs::msg::Odometry* event);
    virtual bool initKinematicStateSub();
    virtual void onExpandStopRangeSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onExpandStopRangeSubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::ExpandStopRange* event);
    virtual bool initExpandStopRangeSub();
    virtual void onObjectsSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onObjectsSubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event);
    virtual bool initObjectsSub();
    virtual void onPointcloudSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPointcloudSubEvent(const core::ContextInfo& ctx, const ACRT::sensor_msgs::msg::PointCloud2* event);
    virtual bool initPointcloudSub();
    virtual void onStopPointSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onStopPointSubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initStopPointSub();
    virtual void onPlanning2controlSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPlanning2controlSubEvent(const core::ContextInfo& ctx, const ACRT::kq_msgs::msg::GoalReached* event);
    virtual bool initPlanning2controlSub();
    virtual void onPrioritySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPrioritySubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Int8* event);
    virtual bool initPrioritySub();
    virtual void onGoal2SubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onGoal2SubEvent(const core::ContextInfo& ctx, const ACRT::geometry_msgs::msg::PoseStamped* event);
    virtual bool initGoal2Sub();
    virtual void onMaxVelocitySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onMaxVelocitySubEvent(const core::ContextInfo& ctx, const ACRT::tier4_planning_msgs::msg::VelocityLimit* event);
    virtual bool initMaxVelocitySub();
    virtual void onTrajectorySubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onTrajectorySubEvent(const core::ContextInfo& ctx, const ACRT::autoware_auto_planning_msgs::msg::Trajectory* event);
    virtual bool initTrajectorySub();
    virtual void onAebInformationPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initAebInformationPub();
    virtual void onIsArrivedFixedpointarrivedPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initIsArrivedFixedpointarrivedPub();
    virtual void onClearVelocityLimitPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initClearVelocityLimitPub();
    virtual void onTrajectoryPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initTrajectoryPub();
    virtual void onMaxVelocityCandidatesPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initMaxVelocityCandidatesPub();
    virtual void onStopReasonPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initStopReasonPub();
    virtual void onPlanningStateSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPlanningStateSubEvent(const core::ContextInfo& ctx, const ACRT::std_msgs::msg::Bool* event);
    virtual bool initPlanningStateSub();
    virtual void onStopObjectPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initStopObjectPub();
    virtual void onStopPointPubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual bool initStopPointPub();
    virtual void onPoseInMapSubState(const core::ContextInfo& ctx, acfw::cm::Service::State state);
    virtual void onPoseInMapSubEvent(const core::ContextInfo& ctx, const ACRT::kq_msgs::msg::PoseInMap* event);
    virtual bool initPoseInMapSub();

protected:
    std::unique_ptr<comm::SOAService<ACRT::std_msgs::msg::UInt8Consumer>> m_dropping_bucket_state_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer>> m_modified_goal_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::geometry_msgs::msg::AccelWithCovarianceStampedConsumer>> m_acceleration_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::nav_msgs::msg::OdometryConsumer>> m_kinematic_state_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::tier4_planning_msgs::msg::ExpandStopRangeConsumer>> m_expand_stop_range_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsConsumer>> m_objects_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::sensor_msgs::msg::PointCloud2Consumer>> m_pointcloud_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer>> m_stop_point_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::kq_msgs::msg::GoalReachedConsumer>> m_planning2control_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::std_msgs::msg::Int8Consumer>> m_priority_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedConsumer>> m_goal2_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitConsumer>> m_max_velocity_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryConsumer>> m_trajectory_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::kq_msgs::msg::AebInformationProvider>> m_aeb_Information_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::std_msgs::msg::BoolProvider>> m_is_arrived_fixedpointarrived_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitClearCommandProvider>> m_clear_velocity_limit_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_planning_msgs::msg::TrajectoryProvider>> m_trajectory_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::tier4_planning_msgs::msg::VelocityLimitProvider>> m_max_velocity_candidates_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::diagnostic_msgs::msg::DiagnosticStatusProvider>> m_stop_reason_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::std_msgs::msg::BoolConsumer>> m_planning_state_subConsumer;
    std::unique_ptr<comm::SOAService<ACRT::autoware_auto_perception_msgs::msg::PredictedObjectsProvider>> m_stop_object_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::geometry_msgs::msg::PoseStampedProvider>> m_stop_point_pubProvider;
    std::unique_ptr<comm::SOAService<ACRT::kq_msgs::msg::PoseInMapConsumer>> m_pose_in_map_subConsumer;
};


}
}