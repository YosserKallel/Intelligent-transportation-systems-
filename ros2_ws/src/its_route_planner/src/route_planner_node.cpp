#include <chrono>
#include <memory>
#include <vector>

#include "its_interfaces/msg/lane_decision.hpp"
#include "its_interfaces/msg/planned_route.hpp"
#include "its_interfaces/msg/traffic_array.hpp"
#include "its_interfaces/msg/truck_state.hpp"
#include "its_interfaces/msg/waypoint.hpp"
#include "its_route_planner/route_planner.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class RoutePlannerNode : public rclcpp::Node {
 public:
  RoutePlannerNode() : Node("its_route_planner_node") {
    its_route_planner::PlannerConfig cfg;
    cfg.lane_width = declare_parameter<double>("lane_width", 3.7);
    cfg.num_lanes = declare_parameter<int>("num_lanes", 3);
    cfg.planning_horizon_m = declare_parameter<double>("planning_horizon_m", 90.0);
    cfg.waypoint_spacing_m = declare_parameter<double>("waypoint_spacing_m", 3.0);
    cfg.max_speed_mps = declare_parameter<double>("max_speed_mps", 22.2);
    planner_ = std::make_unique<its_route_planner::HighwayRoutePlanner>(cfg);

    state_sub_ = create_subscription<its_interfaces::msg::TruckState>(
        "/truck/state", 10,
        [this](const its_interfaces::msg::TruckState::SharedPtr msg) {
          latest_state_ = *msg;
          has_state_ = true;
        });

    traffic_sub_ = create_subscription<its_interfaces::msg::TrafficArray>(
        "/traffic/vehicles", 10,
        [this](const its_interfaces::msg::TrafficArray::SharedPtr msg) {
          latest_traffic_.clear();
          latest_traffic_.reserve(msg->vehicles.size());
          for (const auto &v : msg->vehicles) {
            its_route_planner::ObstacleSummary obs;
            obs.x = v.x;
            obs.y = v.y;
            obs.speed = v.speed;
            obs.lane_id = v.lane_id;
            obs.length = v.length;
            latest_traffic_.push_back(obs);
          }
        });

    decision_sub_ = create_subscription<its_interfaces::msg::LaneDecision>(
        "/planning/lane_decision", 10,
        [this](const its_interfaces::msg::LaneDecision::SharedPtr msg) {
          latest_decision_ = *msg;
          has_decision_ = true;
        });

    route_pub_ = create_publisher<its_interfaces::msg::PlannedRoute>("/planning/route", 10);
    timer_ = create_wall_timer(50ms, std::bind(&RoutePlannerNode::on_timer, this));

    RCLCPP_INFO(get_logger(), "HighwayRoutePlanner C++ node started.");
  }

 private:
  void on_timer() {
    if (!has_state_) {
      return;
    }

    const int target_lane = has_decision_ ? latest_decision_.target_lane : latest_state_.lane_id;
    const double desired_speed = has_decision_ ? latest_decision_.target_speed : 22.2;

    const auto planned = planner_->plan(
        latest_state_.x,
        latest_state_.y,
        latest_state_.speed,
        target_lane,
        desired_speed,
        latest_traffic_);

    its_interfaces::msg::PlannedRoute route_msg;
    route_msg.header.stamp = now();
    route_msg.header.frame_id = "map";
    route_msg.target_lane = target_lane;
    route_msg.waypoints.reserve(planned.size());

    for (const auto &pt : planned) {
      its_interfaces::msg::Waypoint wp;
      wp.x = pt.x;
      wp.y = pt.y;
      wp.target_speed = pt.target_speed;
      route_msg.waypoints.push_back(wp);
    }

    route_pub_->publish(route_msg);
  }

  std::unique_ptr<its_route_planner::HighwayRoutePlanner> planner_;
  its_interfaces::msg::TruckState latest_state_;
  its_interfaces::msg::LaneDecision latest_decision_;
  std::vector<its_route_planner::ObstacleSummary> latest_traffic_;
  bool has_state_{false};
  bool has_decision_{false};

  rclcpp::Subscription<its_interfaces::msg::TruckState>::SharedPtr state_sub_;
  rclcpp::Subscription<its_interfaces::msg::TrafficArray>::SharedPtr traffic_sub_;
  rclcpp::Subscription<its_interfaces::msg::LaneDecision>::SharedPtr decision_sub_;
  rclcpp::Publisher<its_interfaces::msg::PlannedRoute>::SharedPtr route_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RoutePlannerNode>());
  rclcpp::shutdown();
  return 0;
}
