// daga_path_planner.cpp - see daga_path_planner.h. This plugin does NOT plan.
#include <daga_guided_follower/daga_path_planner.h>

#include <cmath>
#include <limits>

#include <pluginlib/class_list_macros.h>
#include <std_msgs/Header.h>
#include <tf2/LinearMath/Quaternion.h>

PLUGINLIB_EXPORT_CLASS(daga_guided_follower::DagaPathPlanner, nav_core::BaseGlobalPlanner)

namespace daga_guided_follower
{
DagaPathPlanner::DagaPathPlanner()
  : initialized_(false), goal_match_tolerance_(1.0), ambiguity_m_(0.3), have_path_(false), have_goal_(false),
    last_index_(0)
{
}

DagaPathPlanner::DagaPathPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros)
  : initialized_(false), goal_match_tolerance_(1.0), ambiguity_m_(0.3), have_path_(false), have_goal_(false),
    last_index_(0)
{
  initialize(name, costmap_ros);
}

void DagaPathPlanner::initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros)
{
  if (initialized_)
  {
    ROS_WARN("[daga_path_planner] already initialized");
    return;
  }
  ros::NodeHandle pnh("~/" + name);
  std::string plan_topic, goal_topic;
  pnh.param<std::string>("plan_topic", plan_topic, "/guided_nav/plan");
  pnh.param<std::string>("goal_topic", goal_topic, "/guided_nav/goal");
  pnh.param("goal_match_tolerance_m", goal_match_tolerance_, 1.0);
  pnh.param("ambiguity_m", ambiguity_m_, 0.3);
  global_frame_ = costmap_ros ? costmap_ros->getGlobalFrameID() : std::string("map");

  ack_pub_ = pnh.advertise<std_msgs::Header>("plan_ack", 1, true);
  plan_pub_ = pnh.advertise<nav_msgs::Path>("plan", 1, true);
  path_sub_ = pnh.subscribe<nav_msgs::Path>(plan_topic, 2, &DagaPathPlanner::pathCallback, this);
  goal_sub_ = pnh.subscribe<geometry_msgs::PoseStamped>(goal_topic, 2, &DagaPathPlanner::goalCallback, this);
  initialized_ = true;
  ROS_INFO("[daga_path_planner] ready: hands the DAGA route from %s to the local planner (no planning here), frame %s",
           plan_topic.c_str(), global_frame_.c_str());
}

void DagaPathPlanner::goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
  if (msg->header.frame_id != global_frame_)
  {
    ROS_ERROR("[daga_path_planner] DAGA goal is in frame '%s' but the global costmap frame is '%s': ignored",
              msg->header.frame_id.c_str(), global_frame_.c_str());
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  goal_ = msg->pose.position;
  have_goal_ = true;
}

void DagaPathPlanner::pathCallback(const nav_msgs::Path::ConstPtr& msg)
{
  std_msgs::Header ack;
  ack.stamp = msg->header.stamp;
  if (msg->poses.empty())
  {
    ack.frame_id = "REJECTED_EMPTY";
  }
  else if (msg->header.frame_id != global_frame_)
  {
    ack.frame_id = "REJECTED_FRAME_" + msg->header.frame_id;
    ROS_ERROR("[daga_path_planner] route is in frame '%s' but the global costmap frame is '%s': rejected",
              msg->header.frame_id.c_str(), global_frame_.c_str());
  }
  else
  {
    std::lock_guard<std::mutex> lock(mutex_);
    path_ = *msg;
    // orientation along the path (the last pose keeps the direction of the last segment)
    const size_t n = path_.poses.size();
    double yaw = 0.0;
    for (size_t i = 0; i < n; ++i)
    {
      if (i + 1 < n)
      {
        const double dx = path_.poses[i + 1].pose.position.x - path_.poses[i].pose.position.x;
        const double dy = path_.poses[i + 1].pose.position.y - path_.poses[i].pose.position.y;
        if (std::hypot(dx, dy) > 1e-6)
          yaw = std::atan2(dy, dx);
      }
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, yaw);
      path_.poses[i].pose.orientation.x = q.x();
      path_.poses[i].pose.orientation.y = q.y();
      path_.poses[i].pose.orientation.z = q.z();
      path_.poses[i].pose.orientation.w = q.w();
      path_.poses[i].pose.position.z = 0.0;
    }
    have_path_ = true;
    last_index_ = 0;
    ack.frame_id = "OK_N_" + std::to_string(n);
  }
  ack_pub_.publish(ack);
}

bool DagaPathPlanner::makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,
                               std::vector<geometry_msgs::PoseStamped>& plan)
{
  plan.clear();
  if (!initialized_)
  {
    ROS_ERROR("[daga_path_planner] makePlan called before initialize");
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_path_ || path_.poses.empty())
  {
    ROS_WARN_THROTTLE(5.0, "[daga_path_planner] no DAGA route received yet");
    return false;
  }
  // The received path is the DAGA route from the rover up to the supervisor's DWA target, so
  // the goal is compared with the END OF THE DAGA ROUTE that the supervisor latches on goal_topic.
  if (!have_goal_)
  {
    ROS_WARN_THROTTLE(5.0, "[daga_path_planner] end of the DAGA route not received yet (goal_topic)");
    return false;
  }
  const double goal_err = std::hypot(goal.pose.position.x - goal_.x, goal.pose.position.y - goal_.y);
  if (goal_err > goal_match_tolerance_)
  {
    ROS_WARN_THROTTLE(5.0, "[daga_path_planner] goal is %.2f m from the end of the DAGA route: rejected "
                           "(only DAGA routes are driven)", goal_err);
    return false;
  }

  // closest path point to the rover; if the route comes back near itself, the earliest
  // candidate that is not behind the previous answer wins (no jump ahead / back)
  const size_t n = path_.poses.size();
  double best = std::numeric_limits<double>::max();
  size_t best_i = 0;
  std::vector<double> dist(n);
  for (size_t i = 0; i < n; ++i)
  {
    dist[i] = std::hypot(path_.poses[i].pose.position.x - start.pose.position.x,
                         path_.poses[i].pose.position.y - start.pose.position.y);
    if (dist[i] < best)
    {
      best = dist[i];
      best_i = i;
    }
  }
  size_t i0 = best_i;
  for (size_t i = static_cast<size_t>(std::max(0, last_index_)); i < n; ++i)
  {
    if (dist[i] <= best + ambiguity_m_)
    {
      i0 = i;
      while (i0 + 1 < n && dist[i0 + 1] <= dist[i0])
        ++i0;   // slide to the local minimum
      break;
    }
  }
  last_index_ = static_cast<int>(i0);

  const ros::Time now = ros::Time::now();
  plan.reserve(n - i0);
  for (size_t i = i0; i < n; ++i)
  {
    geometry_msgs::PoseStamped p = path_.poses[i];
    p.header.frame_id = global_frame_;
    p.header.stamp = now;
    plan.push_back(p);
  }
  nav_msgs::Path out;
  out.header.frame_id = global_frame_;
  out.header.stamp = now;
  out.poses = plan;
  plan_pub_.publish(out);
  return !plan.empty();
}
}  // namespace daga_guided_follower
