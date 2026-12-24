#include "costmap_generator.h"
#include "acfw/rte/services/Logger.h"
#include <chrono>


namespace planning
{
namespace costmap_generator
{

//It will be called when the state of the service is changed
void Costmap_generator::onObjectssubState(const core::ContextInfo& ctx, acfw::cm::Service::State state)
{
    Costmap_generatorBase::onObjectssubState(ctx, state);
}


//It will be called when the message of the service is received
void Costmap_generator::onObjectssubEvent(const core::ContextInfo&, const ACRT::autoware_auto_perception_msgs::msg::PredictedObjects* event)
{
    //TODO: you need to process this message
    std::shared_ptr<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects> sub_msg = 
        std::make_shared<AC_ROS::autoware_auto_perception_msgs::msg::PredictedObjects>();
    sub_msg->header = event->header;
    sub_msg->objects = event->objects;
    onObjects(sub_msg);
    
    // // 打印 sub_msg->objects 的详细信息
    // std::cout << "Objects count: " << sub_msg->objects.size() << std::endl;
    
    // for (size_t i = 0; i < sub_msg->objects.size(); ++i) {
    //     const auto& obj = sub_msg->objects[i];
    //     std::cout << "Object[" << i << "]:" << std::endl;
    //     std::cout << "  - Position: (" << obj.kinematics.initial_pose_with_covariance.pose.position.x 
    //               << ", " << obj.kinematics.initial_pose_with_covariance.pose.position.y 
    //               << ", " << obj.kinematics.initial_pose_with_covariance.pose.position.z << ")" << std::endl;
    //     std::cout << "  - Orientation: (" << obj.kinematics.initial_pose_with_covariance.pose.orientation.x 
    //               << ", " << obj.kinematics.initial_pose_with_covariance.pose.orientation.y 
    //               << ", " << obj.kinematics.initial_pose_with_covariance.pose.orientation.z 
    //               << ", " << obj.kinematics.initial_pose_with_covariance.pose.orientation.w << ")" << std::endl;
        
    //     // 打印形状信息
    //     std::cout << "  - Shape type: " << obj.shape.type << std::endl;
    //     if (obj.shape.type == AC_ROS::autoware_auto_perception_msgs::msg::Shape_Constants::BOUNDING_BOX) {
    //         std::cout << "  - Dimensions: (" << obj.shape.dimensions.x 
    //                   << ", " << obj.shape.dimensions.y 
    //                   << ", " << obj.shape.dimensions.z << ")" << std::endl;
    //     }
        
    //     // 打印分类信息
    //     std::cout << "  - Classification count: " << obj.classification.size() << std::endl;
    //     for (size_t j = 0; j < obj.classification.size(); ++j) {
    //         const auto& cls = obj.classification[j];
    //         std::cout << "    Classification[" << j << "]: label=" << cls.label 
    //                   << ", probability=" << cls.probability << std::endl;
    //     }
        
    //     // 打印预测轨迹
    //     std::cout << "  - Predicted paths count: " << obj.kinematics.predicted_paths.size() << std::endl;
    //     for (size_t k = 0; k < obj.kinematics.predicted_paths.size(); ++k) {
    //         const auto& path = obj.kinematics.predicted_paths[k];
    //         std::cout << "    Path[" << k << "]: points count=" << path.path.size() << std::endl;
    //     }
        
    //     std::cout << "  -------------------------" << std::endl;
    // }
}


//It will be called when the body context is initialized
bool Costmap_generator::initObjectssub()
{
    return Costmap_generatorBase::initObjectssub();
}




}
}