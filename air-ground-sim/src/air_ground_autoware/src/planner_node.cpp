#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>

#include <nav_msgs/srv/get_plan.hpp>
#include <rclcpp/rclcpp.hpp>

#include "astar_search/astar_search.h"

class HybridPlanner : public rclcpp::Node
{
public:
  HybridPlanner() : Node("autoware_hybrid_astar")
  {
    map_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/ground/map", rclcpp::QoS(1).transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {map_ = std::move(map);});
    service_ = create_service<nav_msgs::srv::GetPlan>(
      "/ground/autoware/get_plan",
      std::bind(&HybridPlanner::make_plan, this, std::placeholders::_1, std::placeholders::_2));
  }

private:
  void make_plan(const nav_msgs::srv::GetPlan::Request::SharedPtr request,
                 nav_msgs::srv::GetPlan::Response::SharedPtr response)
  {
    if (!map_ || map_->info.width == 0 || map_->info.height == 0 ||
        map_->info.resolution <= 0 ||
        map_->data.size() != static_cast<size_t>(map_->info.width) * map_->info.height ||
        request->start.header.frame_id != map_->header.frame_id ||
        request->goal.header.frame_id != map_->header.frame_id)
    {
      RCLCPP_WARN(get_logger(), "Planning needs a valid map and matching start and goal frames");
      return;
    }

    const auto begin = std::chrono::steady_clock::now();
    AstarSearch search;
    search.initialize(*map_);
    if (!search.makePlan(request->start.pose, request->goal.pose))
    {
      RCLCPP_WARN(get_logger(), "Hybrid A* found no route");
      return;
    }

    response->plan = search.getPath();
    response->plan.header.stamp = now();
    for (auto &pose : response->plan.poses)
      pose.header = response->plan.header;
    const auto elapsed = std::chrono::steady_clock::now() - begin;
    RCLCPP_INFO(get_logger(), "Hybrid A* returned %zu poses in %.1f ms",
                response->plan.poses.size(),
                std::chrono::duration<double, std::milli>(elapsed).count());
  }

  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_subscription_;
  rclcpp::Service<nav_msgs::srv::GetPlan>::SharedPtr service_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HybridPlanner>());
  rclcpp::shutdown();
}
