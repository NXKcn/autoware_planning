// Copyright 2022 TIER IV, Inc.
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

#ifndef OBSTACLE_VELOCITY_LIMITER__PARAMETERS_H_
#define OBSTACLE_VELOCITY_LIMITER__PARAMETERS_H_

#include "acfw/rte/services/Logger.h"

#include "types.h"

#include "transform_frame_ac/tf2/utils.h"

#include <string>
#include <vector>

namespace wch_design
{
namespace planning
{

struct Params
{
    double trajectory_preprocessing_start_distance;
    double obstacles_dynamic_obstacles_buffer;
    int obstacles_occupancy_grid_threshold;
    std::string simulation_distance_method;
    double trajectory_preprocessing_max_length;
    double simulation_steering_offset;
    std::string obstacles_dynamic_source;
    bool obstacles_filter_envelope;
    std::vector<std::string> obstacles_static_map_tags;
    double obstacles_ignore_extra_distance;
    bool obstacles_ignore_obstacles_on_path;
    double min_ttc;
    double trajectory_preprocessing_max_duration;
    int obstacles_rtree_min_segments;
    int trajectory_preprocessing_downsample_factor;
    std::string simulation_model;
    double obstacles_dynamic_obstacles_min_vel;
    double min_adjusted_velocity;
    bool trajectory_preprocessing_calculate_steering_angles;
    double distance_buffer;
    int obstacles_rtree_min_points;
    double max_deceleration;
    int simulation_nb_points;
    double max_velocity;
    double min_acceleration;
    double min_jerk;
    double ignore_distance_min;
    double ignore_distance_max;
    double distance_1;

    Params()
        : trajectory_preprocessing_start_distance(0.0),
          obstacles_dynamic_obstacles_buffer(1.5),
          obstacles_occupancy_grid_threshold(60),
          simulation_distance_method("exact"),
          trajectory_preprocessing_max_length(100.0),
          simulation_steering_offset(0.01),
          obstacles_dynamic_source("static_only"),
          obstacles_filter_envelope(false),
          obstacles_static_map_tags({"- guard_rail"}),
          obstacles_ignore_extra_distance(1.0),
          obstacles_ignore_obstacles_on_path(false),
          min_ttc(1.0),
          trajectory_preprocessing_max_duration(10.0),
          obstacles_rtree_min_segments(1600),
          trajectory_preprocessing_downsample_factor(10),
          simulation_model("PARTICLE"),
          obstacles_dynamic_obstacles_min_vel(0.5),
          min_adjusted_velocity(2.5),
          trajectory_preprocessing_calculate_steering_angles(false),
          distance_buffer(0.0),
          obstacles_rtree_min_points(500),
          max_deceleration(2.0),
          simulation_nb_points(5),
          max_velocity(20.0),
          min_acceleration(-0.5),
          min_jerk(-1.0),
          ignore_distance_min(1.0),
          ignore_distance_max(2.5),
          distance_1(1.5)
    {
    }
};

struct ObstacleParameters
{
    enum
    {
        POINTCLOUD,
        OCCUPANCYGRID,
        STATIC_ONLY
    } dynamic_source
        = OCCUPANCYGRID;
    int8_t occupancy_grid_threshold{};
    Float dynamic_obstacles_buffer{};
    Float dynamic_obstacles_min_vel{};
    std::vector<std::string> static_map_tags{};
    bool filter_envelope;
    bool ignore_on_path;
    Float ignore_extra_distance;
    size_t rtree_min_points{};
    size_t rtree_min_segments{};

    ObstacleParameters() = default;
    explicit ObstacleParameters(const Params node_params)
    {
        updateType(node_params.obstacles_dynamic_source);
        occupancy_grid_threshold = static_cast<int8_t>(
            node_params.obstacles_occupancy_grid_threshold);
        dynamic_obstacles_buffer = static_cast<Float>(
            node_params.obstacles_dynamic_obstacles_buffer);
        dynamic_obstacles_min_vel = static_cast<Float>(
            node_params.obstacles_dynamic_obstacles_min_vel);
        static_map_tags = node_params.obstacles_static_map_tags;
        filter_envelope = node_params.obstacles_filter_envelope;
        ignore_on_path  = node_params.obstacles_ignore_obstacles_on_path;
        ignore_extra_distance
            = static_cast<Float>(node_params.obstacles_ignore_extra_distance);
        updateRtreeMinPoints(
            static_cast<int>(node_params.obstacles_rtree_min_points));
        updateRtreeMinSegments(
            static_cast<int>(node_params.obstacles_rtree_min_segments));
    }

    bool updateType(const std::string& type)
    {
        if (type == "point_cloud")
        {
            dynamic_source = POINTCLOUD;
        }
        else if (type == "occupancy_grid")
        {
            dynamic_source = OCCUPANCYGRID;
        }
        else if (type == "static_only")
        {
            dynamic_source = STATIC_ONLY;
        }
        else
        {
            dynamic_source = STATIC_ONLY;
            WarnLog(
                "Unknown 'obstacles_dynamic_source' value: '%s'. Using default "
                "'static_only'.",
                type.c_str());
            return false;
        }
        return true;
    }

    bool updateRtreeMinPoints(const int& size)
    {
        if (size < 0)
        {
            WarnLog("Min points for the Rtree must be positive. %d was given.",
                size);
            return false;
        }
        rtree_min_segments = static_cast<size_t>(size);
        return true;
    }

    bool updateRtreeMinSegments(const int& size)
    {
        if (size < 0)
        {
            WarnLog(
                "Min segments for the Rtree must be positive. %d was given.",
                size);
            return false;
        }
        rtree_min_segments = static_cast<size_t>(size);
        return true;
    }
};

struct ProjectionParameters
{
    enum
    {
        PARTICLE,
        BICYCLE
    } model
        = PARTICLE;
    enum
    {
        EXACT,
        APPROXIMATION
    } distance_method
        = EXACT;
    double duration{};
    double extra_length{};
    double velocity{};
    double heading{};
    // parameters specific to the bicycle model
    int points_per_projection = 5;
    double wheel_base{};
    double steering_angle{};
    double steering_angle_offset{};

    ProjectionParameters() = default;
    explicit ProjectionParameters(const Params node_params)
    {
        updateModel(node_params.simulation_model);
        updateDistanceMethod(node_params.simulation_distance_method);
        updateNbPoints(node_params.simulation_nb_points);
        steering_angle_offset = node_params.simulation_steering_offset;
        duration              = node_params.min_ttc;
    }

    bool updateModel(const std::string& model_str)
    {
        if (model_str == "particle")
        {
            model = PARTICLE;
        }
        else if (model_str == "bicycle")
        {
            model = BICYCLE;
        }
        else
        {
            WarnLog(
                "Unknown projection model: '%s'. Using default PARTICLE model.",
                model_str.c_str());

            return false;
        }
        return true;
    }

    bool updateDistanceMethod(const std::string& method_str)
    {
        if (method_str == "exact")
        {
            distance_method = EXACT;
        }
        else if (method_str == "approximation")
        {
            distance_method = APPROXIMATION;
        }
        else
        {
            WarnLog(
                "Unknown distance calculation method: '%s'. Using default "
                "EXACT method.",
                method_str.c_str());

            return false;
        }
        return true;
    }

    bool updateNbPoints(const int nb_points)
    {
        if (nb_points < 2)
        {
            WarnLog(
                "Cannot use less than 2 points per projection. Using value %d "
                "instead.",
                points_per_projection);
            return false;
        }
        points_per_projection = nb_points;
        return true;
    }

    void update(const TrajectoryPoint& point)
    {
        velocity = point.longitudinal_velocity_mps;
        heading  = transform_frame_ac::tf2::getYaw(point.pose.orientation);
        steering_angle = point.front_wheel_angle_rad;
    }
};

struct VelocityParameters
{
    static constexpr auto MIN_VEL_PARAM   = "min_adjusted_velocity";
    static constexpr auto MAX_DECEL_PARAM = "max_deceleration";

    Float min_velocity{};
    Float max_deceleration{};
    Float current_ego_velocity{};

    VelocityParameters() = default;
    explicit VelocityParameters(const Params node_params)
    {
        min_velocity = static_cast<Float>(node_params.min_adjusted_velocity);
        max_deceleration = static_cast<Float>(node_params.max_deceleration);
    }
};

struct PreprocessingParameters
{
    int downsample_factor{};
    Float start_distance{};
    bool calculate_steering_angles{};
    Float max_length{};
    Float max_duration{};

    PreprocessingParameters() = default;
    explicit PreprocessingParameters(const Params node_params)
    {
        downsample_factor
            = node_params.trajectory_preprocessing_downsample_factor;
        start_distance = static_cast<Float>(
            node_params.trajectory_preprocessing_start_distance);
        calculate_steering_angles
            = node_params.trajectory_preprocessing_calculate_steering_angles;
        max_length   = node_params.trajectory_preprocessing_max_length;
        max_duration = node_params.trajectory_preprocessing_max_duration;
    }

    bool updateDownsampleFactor(const int new_downsample_factor)
    {
        if (new_downsample_factor > 0)
        {
            downsample_factor = new_downsample_factor;
            return true;
        }
        return false;
    }
};

}  // namespace planning
}  // namespace wch_design
#endif  // OBSTACLE_VELOCITY_LIMITER__PARAMETERS_H_
