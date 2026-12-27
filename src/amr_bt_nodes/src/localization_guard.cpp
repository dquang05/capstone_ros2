// SPDX-License-Identifier: MIT
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"

namespace amr
{
// Keep the navigator action alive, but halt all Nav2 work below this decorator.
// A new tick after recovery starts at the planner, never at a stale FollowPath.
class LocalizationGuard : public BT::DecoratorNode
{
public:
  LocalizationGuard(const std::string & name, const BT::NodeConfig & config)
  : BT::DecoratorNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    // Poll only the latest permission, including when the tree was idle for a long time.
    permission_ = node_->create_subscription<std_msgs::msg::Header>(
      "localization_permit", 1, [](std_msgs::msg::Header::ConstSharedPtr) {}, options);
  }

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    std_msgs::msg::Header msg;
    rclcpp::MessageInfo info;
    if (permission_->take(msg, info)) {
      stamp_ = msg.stamp;
    }
    const double age = (node_->now() - stamp_).seconds();
    if (stamp_.nanoseconds() == 0 || age < -0.1 || age > 0.5) {
      resetChild();
      return BT::NodeStatus::RUNNING;
    }
    return child_node_->executeTick();
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr permission_;
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
};
}  // namespace amr

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<amr::LocalizationGuard>("LocalizationGuard");
}
