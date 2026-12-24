// Copyright 2021 Tier IV, Inc.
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

#ifndef UTILIZATION__STATE_MACHINE_HPP_
#define UTILIZATION__STATE_MACHINE_HPP_

#include <memory>
#include <string>
#include <utility>
#include <utilization/util.h>


namespace behavior_velocity_planner
{
/**
 * @brief Manage stop-go states with safety margin time.
 */
class StateMachine
{
public:
  enum State {
    STOP = 0,
    GO,
  };
  static std::string toString(const State & state)
  {
    if (state == State::STOP) {
      return "STOP";
    } else if (state == State::GO) {
      return "GO";
    } else {
      return "";
    }
  }
  StateMachine()
  {
    state_ = State::GO;
    margin_time_ = 0.0;
    duration_ = 0.0;
  }
  void setStateWithMarginTime(State state)
  {
    /* same state request */
    if (state_ == state) {
      start_time_ = nullptr;  // reset timer
      return;
    }

    /* GO -> STOP */
    if (state == State::STOP) {
      state_ = State::STOP;
      start_time_ = nullptr;  // reset timer
      return;
    }

    /* STOP -> GO */
    if (state == State::GO) {
      if (start_time_ == nullptr) {
        start_time_ = std::make_shared<AC_ROS::builtin_interfaces::msg::Time>(migration_utils::getTimeStampNow());
      } else {
        duration_ = (migration_utils::getTimeStampNow().sec - start_time_->sec);
        if (duration_ > margin_time_) {
          state_ = State::GO;
          start_time_ = nullptr;  // reset timer
        }
      }
      return;
    }
    ErrorLog("[state_machine]: Unsuitable state. ignore request.");
  }

  void setMarginTime(const double t) { margin_time_ = t; }
  void setState(State state) { state_ = state; }
  State getState() const { return state_; }
  double getDuration() const { return duration_; }

private:
  State state_;                               //! current state
  double margin_time_;                        //! margin time when transit to Go from Stop
  double duration_;                           //! duration time when transit to Go from Stop
  std::shared_ptr<AC_ROS::builtin_interfaces::msg::Time> start_time_;  //! first time received GO when STOP state
};

}  // namespace behavior_velocity_planner
#endif  // UTILIZATION__STATE_MACHINE_HPP_
