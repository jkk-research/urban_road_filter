#include "parameter_manager.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/integer_range.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

ParameterManager::ParameterManager(rclcpp::Node::SharedPtr node) : node_(node) {
    declareParameters();
    // Load parameters into the map
    for (const auto &param : node_->list_parameters({}, 0).names) {
        parameters_[param] = node_->get_parameter(param);
    }
}

// add parametersCallback

rcl_interfaces::msg::SetParametersResult ParameterManager::parametersCallback(const std::vector<rclcpp::Parameter> &parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto &param : parameters) {
        parameters_[param.get_name()] = param;
        RCLCPP_INFO(node_->get_logger(), "Parameter '%s' set to '%s'", param.get_name().c_str(), param.value_to_string().c_str());
    }
    return result;
}




void ParameterManager::declareParameters() {
    // Declare common parameters
    node_->declare_parameter<std::string>("topic_name", "/left_os1/os1_cloud_node/points");
    node_->declare_parameter<bool>("x_zero_method", true);
    node_->declare_parameter<bool>("z_zero_method", true);
    node_->declare_parameter<bool>("star_shaped_method", true);
    node_->declare_parameter<bool>("blind_spots_method", true);

    node_->declare_parameter<std::string>("cloud_topic", "/points");
    node_->declare_parameter<std::string>("world_frame", "laser_data_frame");
    node_->declare_parameter<std::string>("camera_frame", "laser_data_frame");


    node_->declare_parameter<double>("voxel_leaf_size", 0.25);
    node_->declare_parameter<double>("x_filter_min", 1.0);
    node_->declare_parameter<double>("x_filter_max", 120.0);
    node_->declare_parameter<double>("y_filter_min", -25.0);
    node_->declare_parameter<double>("y_filter_max", 10.0);
    node_->declare_parameter<double>("z_filter_min", -1.0);
    node_->declare_parameter<double>("z_filter_max", 8.0);
    node_->declare_parameter<int>("plane_max_iterations", 100);
    node_->declare_parameter<double>("plane_distance_threshold", 0.4);
    node_->declare_parameter<double>("cluster_tolerance", 1.5);
    node_->declare_parameter<int>("cluster_min_size", 3);
    node_->declare_parameter<int>("cluster_max_size", 1500);
    
    node_->declare_parameter<double>(
        "interval", 
        0.18, 
        rcl_interfaces::msg::ParameterDescriptor()
          .set__description("LIDAR's vertical resolution")
          .set__floating_point_range({rcl_interfaces::msg::FloatingPointRange().set__from_value(0.01).set__to_value(10.0)})
    );
    
    node_->declare_parameter<double>(
        "curb_height", 
        0.05, 
        rcl_interfaces::msg::ParameterDescriptor()
          .set__description("Estimated minimum height of the curb.[m]")
          .set__floating_point_range({rcl_interfaces::msg::FloatingPointRange().set__from_value(0.01).set__to_value(0.5)})
    );
    node_->declare_parameter<int>(
        "curb_points", 
        5, 
        rcl_interfaces::msg::ParameterDescriptor()
          .set__description("Estimated number of points on the curb.[pcs]")
          .set__integer_range({rcl_interfaces::msg::IntegerRange().set__from_value(1).set__to_value(30)})
    );
    node_->declare_parameter<double>(
        "beamZone", 
        30.0, 
        rcl_interfaces::msg::ParameterDescriptor()
          .set__description("Width of the beam zone.[deg]")
          .set__floating_point_range({rcl_interfaces::msg::FloatingPointRange().set__from_value(10.0).set__to_value(100.0)})
    );
    
    // Declare the additional parameters only if x_zero_method is true.
    bool x_zero = node_->get_parameter("x_zero_method").as_bool();
    if (x_zero) {
        node_->declare_parameter<float>(
            "angleFilter1", 
            0.0, 
            rcl_interfaces::msg::ParameterDescriptor().set__description("Angle given by three points (with X = 0)")
        );
        node_->declare_parameter<float>(
            "curbHeight", 
            0.05, 
            rcl_interfaces::msg::ParameterDescriptor().set__description("Estimated minimal height of the curb")
        );
        node_->declare_parameter<int>(
            "curbPoints", 
            5, 
            rcl_interfaces::msg::ParameterDescriptor().set__description("Estimated number of curb points")
        );
    }

    std::string topic_name = node_->get_parameter("topic_name").as_string();
    if (topic_name == "/left_os1/os1_cloud_node/points") {
        node_->declare_parameter<std::string>("fixed_frame", "left_os1/os1_lidar");
    }
}
