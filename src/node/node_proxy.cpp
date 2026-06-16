#include "nature/node/node_proxy.h"

namespace nature {
namespace node {

#ifdef ROS_1

Rate::Rate(double hz) : rate_(hz) {
}

void Rate::sleep() {
    rate_.sleep();
}

NodeProxy::NodeProxy(const std::string &node_name) {
}

double NodeProxy::get_now_seconds() const {
    return get_stamp().toSec();
}

ros::Time NodeProxy::get_stamp() const {
    return ros::Time::now();
}

void NodeProxy::spin_some() {
    ros::spinOnce();
}

#else

    Rate::Rate(double hz) : rate_(hz) {
    }

    Rate::Rate(double hz, std::shared_ptr<NodeProxy> node)
      : rate_(hz),
        clock_(node ? node->get_clock() : nullptr),
        period_(rclcpp::Duration::from_seconds(1.0 / hz)) {
    }

    void Rate::sleep() {
      if (clock_ && clock_->ros_time_is_active()) {
        auto now = clock_->now();
        if (next_.nanoseconds() == 0 || next_ < now) {
          next_ = now;  // first call, or we fell behind — restart from now
        }
        next_ = next_ + period_;
        clock_->sleep_until(next_);
        return;
      }
      rate_.sleep();
    }

    NodeProxy::NodeProxy(const std::string &node_name) {
      node_ = rclcpp::Node::make_shared("nature_control_node");
      this->get_parameter("/is_empty_waypoints", is_empty_waypoints_, false);
    }

    rclcpp::Logger NodeProxy::get_logger() const {
      return node_->get_logger();
    }

    rclcpp::Time NodeProxy::get_stamp() const {
      return node_->get_clock()->now();
    }

    rclcpp::Clock::SharedPtr NodeProxy::get_clock() const {
      return node_->get_clock();
    }

    double NodeProxy::get_now_seconds() const {
      return get_stamp().seconds();
    }

    void NodeProxy::spin_some() {
      rclcpp::spin_some(node_);
    }

#endif


} // namespace node
} // namespace nature
