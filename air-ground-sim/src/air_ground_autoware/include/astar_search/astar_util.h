/*
 * Copyright 2015-2019 Autoware Foundation. All rights reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 * Modified for ROS 2 Humble and the Gazebo rover.
 */

#ifndef ASTAR_UTIL_H
#define ASTAR_UTIL_H

#include <cstdint>
#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Transform.h>

inline tf2::Quaternion toQuaternion(const geometry_msgs::msg::Quaternion& q)
{
  return {q.x, q.y, q.z, q.w};
}

inline tf2::Transform toTransform(const geometry_msgs::msg::Pose& pose)
{
  return tf2::Transform(toQuaternion(pose.orientation),
                        tf2::Vector3(pose.position.x, pose.position.y, pose.position.z));
}

inline geometry_msgs::msg::Pose toPose(const tf2::Transform& transform)
{
  geometry_msgs::msg::Pose pose;
  const auto& p = transform.getOrigin();
  auto q = transform.getRotation();
  pose.position.x = p.x();
  pose.position.y = p.y();
  pose.position.z = p.z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

inline tf2::Quaternion fromYaw(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0, 0, yaw);
  return q;
}

inline double getYaw(const tf2::Quaternion& q)
{
  return std::atan2(2 * (q.w() * q.z() + q.x() * q.y()),
                    1 - 2 * (q.y() * q.y() + q.z() * q.z()));
}

enum class STATUS : uint8_t
{
  NONE,
  OPEN,
  CLOSED,
  OBS
};

struct AstarNode
{
  double x, y, theta;            // Coordinate of each node
  STATUS status = STATUS::NONE;  // NONE, OPEN, CLOSED or OBS
  double gc = 0;                 // Actual cost
  double hc = 0;                 // heuristic cost
  double move_distance = 0;      // actual move distance
  bool back;                     // true if the current direction of the vehicle is back
  AstarNode* parent = NULL;      // parent node
};

struct WaveFrontNode
{
  int index_x;
  int index_y;
  double hc;

  WaveFrontNode();
  WaveFrontNode(int x, int y, double cost);
};

struct NodeUpdate
{
  double shift_x;
  double shift_y;
  double rotation;
  double step;
  int index_theta;
  bool curve;
  bool back;
};

// For open list and goal list
struct SimpleNode
{
  int index_x;
  int index_y;
  int index_theta;
  double cost;

  bool operator>(const SimpleNode& right) const
  {
    return cost > right.cost;
  }

  SimpleNode();
  SimpleNode(int x, int y, int theta, double gc, double hc);
};

inline double calcDistance(double x1, double y1, double x2, double y2)
{
  return std::hypot(x2 - x1, y2 - y1);
}

inline double modifyTheta(double theta)
{
  if (theta < 0.0)
    return theta + 2.0 * M_PI;
  if (theta >= 2.0 * M_PI)
    return theta - 2.0 * M_PI;

  return theta;
}

inline geometry_msgs::msg::Pose transformPose(const geometry_msgs::msg::Pose& pose, const tf2::Transform& tf)
{
  // Convert ROS pose to TF pose
  tf2::Transform tf_pose = toTransform(pose);

  // Transform pose
  tf_pose = tf * tf_pose;

  // Convert TF pose to ROS pose
  geometry_msgs::msg::Pose ros_pose;
  ros_pose = toPose(tf_pose);

  return ros_pose;
}

inline WaveFrontNode getWaveFrontNode(int x, int y, double cost)
{
  WaveFrontNode node(x, y, cost);

  return node;
}

inline geometry_msgs::msg::Point calcRelativeCoordinate(geometry_msgs::msg::Pose pose, tf2::Vector3 point)
{
  tf2::Transform transform = toTransform(pose);
  transform = transform.inverse();

  point = transform * point;
  geometry_msgs::msg::Point point_msg;
  point_msg.x = point.x();
  point_msg.y = point.y();
  point_msg.z = point.z();

  return point_msg;
}

inline double calcDiffOfRadian(double a, double b)
{
  double diff = std::fmod(std::fabs(a - b), 2.0 * M_PI);
  if (diff < M_PI)
    return diff;
  else
    return 2.0 * M_PI - diff;
}

inline geometry_msgs::msg::Pose xytToPoseMsg(double x, double y, double theta)
{
  geometry_msgs::msg::Pose p;
  p.position.x = x;
  p.position.y = y;
  p.orientation.z = std::sin(theta / 2);
  p.orientation.w = std::cos(theta / 2);

  return p;
}

#endif
