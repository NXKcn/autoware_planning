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
#include "acfw/rte/exec/Runnable.h"
#include "acfw/rte/services/Logger.h"
#include "RTCAutoModeManagerInterface.h"

#include <memory>
#include <string>
#include <vector>

using namespace acfw::rte;

#define SOA_CALLBACK_DECLARE_FOR_RTCAUTOMODEMANAGERNODE()


namespace wch_design
{
namespace planning
{

class blind_spot : public RTCAutoModeManagerInterface
{
public:
    // 默认使用RTCAutoModeManagerInterface的构造函数
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class crosswalk : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class detection_area : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class intersection : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class no_stopping_area : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class traffic_light : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class lane_change_left : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class lane_change_right : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class avoidance_left : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class avoidance_right : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class pull_over : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class pull_out : public RTCAutoModeManagerInterface
{
public:
    using RTCAutoModeManagerInterface::RTCAutoModeManagerInterface;
};

class RTCAutoModeManagerNodeBase : public exec::Runnable
{
public:
    using Runnable::Runnable;

    ~RTCAutoModeManagerNodeBase() noexcept = default;

    virtual bool init() noexcept override;

};


}
}