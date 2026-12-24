#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service is changed
void Costmap_generator::onPointcloudsubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onPointcloudsubState(ctx, state);
}


//It will be called when the message of the service is received
void Costmap_generator::onPointcloudsubEvent(const core::ContextInfo&, const ACRT::sensor_msgs::msg::PointCloud2* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::sensor_msgs::msg::PointCloud2> sub_msg = 
        std::make_shared<AC_ROS::sensor_msgs::msg::PointCloud2>();
    sub_msg->header = event->header;
    sub_msg->height = event->height;
    sub_msg->width = event->width;
    sub_msg->fields = event->fields;
    sub_msg->is_bigendian = event->is_bigendian;
    sub_msg->point_step = event->point_step;
    sub_msg->row_step = event->row_step;
    sub_msg->data = event->data;
    sub_msg->is_dense = event->is_dense;
    onPoints(sub_msg);
    
    // // 打印 sub_msg 的基本信息
    // std::cout << "=== PointCloud2 sub_msg Debug Info ===" << std::endl;
    // std::cout << "Frame ID: " << sub_msg->header.frame_id << std::endl;
    // std::cout << "Timestamp: " << sub_msg->header.stamp.sec << "." << sub_msg->header.stamp.nanosec << std::endl;
    // std::cout << "Width: " << sub_msg->width << std::endl;
    // std::cout << "Height: " << sub_msg->height << std::endl;
    // std::cout << "Total points: " << sub_msg->width * sub_msg->height << std::endl;
    // std::cout << "Point step: " << sub_msg->point_step << " bytes" << std::endl;
    // std::cout << "Row step: " << sub_msg->row_step << " bytes" << std::endl;
    // std::cout << "Data size: " << sub_msg->data.size() << " bytes" << std::endl;
    // std::cout << "Is dense: " << (sub_msg->is_dense ? "true" : "false") << std::endl;
    // std::cout << "Is bigendian: " << (sub_msg->is_bigendian ? "true" : "false") << std::endl;
    
    // // 打印字段信息
    // std::cout << "Fields count: " << sub_msg->fields.size() << std::endl;
    // for (size_t i = 0; i < sub_msg->fields.size(); ++i) {
    //     const auto& field = sub_msg->fields[i];
    //     std::cout << "  Field[" << i << "]: name=" << field.name 
    //               << ", offset=" << field.offset 
    //               << ", datatype=" << field.datatype 
    //               << ", count=" << field.count << std::endl;
    // }
    
    // // 计算点云的基本统计信息（如果数据有效）
    // if (!sub_msg->data.empty() && sub_msg->fields.size() >= 3) {
    //     // 查找 x, y, z 字段
    //     int x_idx = -1, y_idx = -1, z_idx = -1;
    //     for (size_t i = 0; i < sub_msg->fields.size(); ++i) {
    //         if (sub_msg->fields[i].name == "x") x_idx = i;
    //         if (sub_msg->fields[i].name == "y") y_idx = i;
    //         if (sub_msg->fields[i].name == "z") z_idx = i;
    //     }
        
    //     if (x_idx >= 0 && y_idx >= 0 && z_idx >= 0) {
    //         std::cout << "Point cloud has x, y, z coordinates" << std::endl;
    //         std::cout << "X field offset: " << sub_msg->fields[x_idx].offset << std::endl;
    //         std::cout << "Y field offset: " << sub_msg->fields[y_idx].offset << std::endl;
    //         std::cout << "Z field offset: " << sub_msg->fields[z_idx].offset << std::endl;
    //     } else {
    //         std::cout << "Warning: Point cloud missing x, y, z coordinates" << std::endl;
    //     }
    // }
    
    // std::cout << "=== End PointCloud2 sub_msg Debug Info ===" << std::endl;
}


//It will be called when the body context is initialized
bool Costmap_generator::initPointcloudsub()
{
    return Costmap_generatorBase::initPointcloudsub();
}




}
}