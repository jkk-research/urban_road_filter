#ifndef URBAN_ROAD_FILTER_PARAMETER_MANAGER_HPP
#define URBAN_ROAD_FILTER_PARAMETER_MANAGER_HPP

#include "rclcpp/rclcpp.hpp"
#include <string>
#include <unordered_map>
#include "rcl_interfaces/msg/set_parameters_result.hpp"

class ParameterManager {
public:
    explicit ParameterManager(rclcpp::Node::SharedPtr node);

    template<typename T>
    T getParameter(const std::string &name, const T &default_value) const;
    // void parametersCallback(const rcl_interfaces::msg::ParameterEvent::SharedPtr event);
    rcl_interfaces::msg::SetParametersResult parametersCallback(const std::vector<rclcpp::Parameter> &parameters);

private:
    void declareParameters();
    rclcpp::Node::SharedPtr node_;
    std::unordered_map<std::string, rclcpp::Parameter> parameters_;
};

template<typename T>
T ParameterManager::getParameter(const std::string &name, const T &default_value) const {
    auto it = parameters_.find(name);
    if (it != parameters_.end()) {
        return it->second.get_value<T>();
    }
    return default_value;
}

#endif // URBAN_ROAD_FILTER_PARAMETER_MANAGER_HPP
