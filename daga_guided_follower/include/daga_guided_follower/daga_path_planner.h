// daga_path_planner.h - move_base "global planner" plugin that PLANS NOTHING.
//
// DAGA (MATLAB) is the only global planner of this project. move_base needs a
// nav_core::BaseGlobalPlanner plugin, so this one only hands the DAGA route (published by
// guided_nav_supervisor.py as nav_msgs/Path on ~plan_topic) to the local planner (DWA):
//   * no search, no costmap query, no smoothing: the returned plan is the received path,
//     cut so that it starts at the path point closest to the rover;
//   * since version 0.3.0 the received path is the DAGA route from the rover up to the
//     supervisor's DWA target (it is refreshed while the rover drives; move_base asks this
//     plugin again at planner_frequency). The end of the whole DAGA route comes latched on
//     ~goal_topic;
//   * a goal that is not the end of the DAGA route is rejected (nothing else can be driven);
//   * every received path is acknowledged on ~plan_ack (std_msgs/Header with the path's
//     stamp) so the supervisor sends the move_base goal only when this plugin holds the
//     path that belongs to it.
#ifndef DAGA_GUIDED_FOLLOWER_DAGA_PATH_PLANNER_H
#define DAGA_GUIDED_FOLLOWER_DAGA_PATH_PLANNER_H

#include <mutex>
#include <string>
#include <vector>

#include <costmap_2d/costmap_2d_ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_core/base_global_planner.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>

namespace daga_guided_follower
{
class DagaPathPlanner : public nav_core::BaseGlobalPlanner
{
public:
  DagaPathPlanner();
  DagaPathPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros);

  void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros) override;
  bool makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,
                std::vector<geometry_msgs::PoseStamped>& plan) override;

private:
  void pathCallback(const nav_msgs::Path::ConstPtr& msg);
  void goalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);

  bool initialized_;
  std::string global_frame_;
  double goal_match_tolerance_;   // m: goal must be this close to the end of the DAGA route
  double ambiguity_m_;            // m: path points this close to the best distance count as candidates

  std::mutex mutex_;
  nav_msgs::Path path_;           // latest part of the DAGA route (dense)
  bool have_path_;
  geometry_msgs::Point goal_;     // end of the whole DAGA route
  bool have_goal_;
  int last_index_;                // index returned by the previous makePlan on this path

  ros::Subscriber path_sub_;
  ros::Subscriber goal_sub_;
  ros::Publisher ack_pub_;
  ros::Publisher plan_pub_;
};
}  // namespace daga_guided_follower

#endif
