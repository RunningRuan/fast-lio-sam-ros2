#pragma once

#include <cmath>
#include <rclcpp/rclcpp.hpp>

inline rclcpp::Logger fastLioLogger()
{
    return rclcpp::get_logger("fast_lio_sam_ros2");
}

inline rclcpp::Clock &steadyClock()
{
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}

inline rclcpp::Time timeFromSeconds(double seconds)
{
    return rclcpp::Time(static_cast<int64_t>(std::llround(seconds * 1e9)), RCL_ROS_TIME);
}
