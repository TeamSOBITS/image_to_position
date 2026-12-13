#pragma once

#include <rclcpp/rclcpp.hpp>

namespace image_to_position
{

// Reliability, history and depth can be set per topic from yaml:
// qos_overrides./<topic>.subscription.reliability: best_effort
inline rclcpp::SubscriptionOptions overridableQosOptions()
{
  rclcpp::SubscriptionOptions options;
  options.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
  return options;
}

// Detections are reliable: large masks fragment and get dropped as a whole under best effort
inline rmw_qos_profile_t detectionQos()
{
  rmw_qos_profile_t qos = rmw_qos_profile_default;
  qos.depth = 10;
  return qos;
}

}  // namespace image_to_position
