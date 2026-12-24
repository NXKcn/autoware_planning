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

#include "CompareMapFilteredPointCloudBase.h"


namespace wch_design
{
namespace planning
{

//Call it once when the runnable start this module
bool CompareMapFilteredPointCloudBase::startup()
{
    //Initialize the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (!initSubCompareMapFilteredPointcloud())
    {
        ErrorLog("failed to init ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }

    //Start the service(ACRT::sensor_msgs::msg::PointCloud2Consumer)
    if (acfw::cm::Result::OK != m_sub_compare_map_filtered_pointcloudConsumer.start())
    {
        ErrorLog("failed to start ACRT::sensor_msgs::msg::PointCloud2Consumer");
        return false;
    }

    return true;
}

//It will be called when the state of the service is changed
void CompareMapFilteredPointCloudBase::onSubCompareMapFilteredPointcloudState(const core::ContextInfo&, acfw::cm::Service::State state)
{
    InfoLog("State:EventConsumer ACRT::sensor_msgs::msg::PointCloud2 is called with state = %d.", static_cast<int>(state));

    if (acfw::cm::Service::State::STOPPED == state)
    {
        WarnLog("re-start ACRT::sensor_msgs::msg::PointCloud2 consumer due service stopped");
        m_sub_compare_map_filtered_pointcloudConsumer.start();
    }
}


//It will be called when the message of the service is received
void CompareMapFilteredPointCloudBase::onSubCompareMapFilteredPointcloudEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2*)
{
    // Sub Class CompareMapFilteredPointCloud should override it by need
}


//It will be called when the body context is initialized
bool CompareMapFilteredPointCloudBase::initSubCompareMapFilteredPointcloud()
{
    auto& r           = owner();
    auto configModule = r.getModule<module::ConfigurationModule>();
    auto spec
        = configModule->getServiceSpecification("sub_compare_map_filtered_pointcloud",
            module::ConfigurationModule::ServiceRole::Client);
    InfoLog("consumer spec is %s.", spec);
    auto res = m_sub_compare_map_filtered_pointcloudConsumer.create(spec, *this);
    if (res == acfw::cm::Result::OK)
    {
        m_sub_compare_map_filtered_pointcloudConsumer.enableStateInSchedule();
        m_sub_compare_map_filtered_pointcloudConsumer.enablePolicy(comm::DispatchPolicy::Default);
        m_sub_compare_map_filtered_pointcloudConsumer.setPriority(comm::Priority::Medium);
        m_sub_compare_map_filtered_pointcloudConsumer.setWeight(1);
        m_sub_compare_map_filtered_pointcloudConsumer.registerHandler<acfw::cm::Service::State>(
            utils::FunctionBuilder(&CompareMapFilteredPointCloudBase::onSubCompareMapFilteredPointcloudState, *this));
        m_sub_compare_map_filtered_pointcloudConsumer.registerHandler<ACRT::sensor_msgs::msg::PointCloud2>(
            utils::FunctionBuilder(&CompareMapFilteredPointCloudBase::onSubCompareMapFilteredPointcloudEvent, *this));
    }
    else
    {
        ErrorLog("Fails to create event consumer service.");
    }

    return res == acfw::cm::Result::OK;
}




}
}