#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "urban_road_filter/parameter_manager.hpp"
#include "urban_road_filter/data_structures.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

using namespace std::chrono_literals;


class UrbanRoadFilter : public rclcpp::Node
{
public:
    UrbanRoadFilter(const rclcpp::NodeOptions & options)
    : Node("urban_road_filter", options)
    {
        // Initialization will be done in the init method
    }

    void init()
    {
        param_manager_ = std::make_shared<ParameterManager>(shared_from_this());

        std::string topic_name = param_manager_->getParameter<std::string>("topic_name", "/left_os1/os1_cloud_node/points");


        if (topic_name.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Topic name parameter is empty. Using default value.");
            topic_name = "/left_os1/os1_cloud_node/points";
        }

        // subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        //     topic_name, 10,
        //     std::bind(&UrbanRoadFilter::topic_callback, this, std::placeholders::_1));

        // timer_ = this->create_wall_timer(200ms, std::bind(&UrbanRoadFilter::timer_callback, this));
        callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&ParameterManager::parametersCallback, param_manager_.get(), std::placeholders::_1));
 
        detector_ = std::make_shared<Detector>(shared_from_this());
    }

private:
    // void timer_callback()
    // {
        
    // }

    // void topic_callback(const sensor_msgs::msg::PointCloud2 msg)
    // {
    //     RCLCPP_INFO(this->get_logger(), "Received: '%s'", msg.header.frame_id.c_str());
    // }

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
    std::shared_ptr<ParameterManager> param_manager_;
    std::shared_ptr<Detector> detector_;
    OnSetParametersCallbackHandle::SharedPtr callback_handle_;


};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto options = rclcpp::NodeOptions();
    auto node = std::make_shared<UrbanRoadFilter>(options);
    node->init();
    RCLCPP_INFO(node->get_logger(), "Urban road filter node is active.");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}