#pragma once

#include "simulation.hpp"
#include <ma_mujoco_sim/msg/match_event.hpp>
#include <ma_mujoco_sim/msg/radar.hpp>
#include <ma_mujoco_sim/msg/referee.hpp>
#include <ma_mujoco_sim/msg/sentry_order.hpp>
#include <rclcpp/rclcpp.hpp>

arena::Config readMatchConfig(rclcpp::Node & node);

class MatchBridge {
 public:
  MatchBridge(rclcpp::Node & node, Simulation & sim, const bool & paused);
  void publish(const rclcpp::Time & stamp, bool state_only = false);

 private:
  Simulation & sim_;
  const bool & paused_;
  rclcpp::Publisher<ma_mujoco_sim::msg::Referee>::SharedPtr referee_;
  rclcpp::Publisher<ma_mujoco_sim::msg::Radar>::SharedPtr radar_;
  rclcpp::Publisher<ma_mujoco_sim::msg::MatchEvent>::SharedPtr event_;
  rclcpp::Subscription<ma_mujoco_sim::msg::SentryOrder>::SharedPtr order_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> inputs_;
};
