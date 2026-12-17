// TEST TOOL ONLY (not built by catkin, never launched).
// Stand-alone check: can pluginlib find and construct the DagaPathPlanner class?
// No ros::init, no master, no node: only the class loader is exercised.
//
//   source ~/catkin_ws/devel/setup.bash
//   g++ -std=c++14 -o /tmp/load_plugin test/load_plugin.cpp $(pkg-config --cflags --libs roscpp pluginlib nav_core)
//   /tmp/load_plugin        # expected: "createInstance OK ptr=non-null listed=1"
#include <iostream>
#include <nav_core/base_global_planner.h>
#include <pluginlib/class_loader.hpp>

int main()
{
  try
  {
    pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> loader("nav_core", "nav_core::BaseGlobalPlanner");
    bool listed = false;
    for (const std::string& c : loader.getDeclaredClasses())
    {
      if (c.find("daga") != std::string::npos || c.find("Daga") != std::string::npos)
      {
        std::cout << "declared: " << c << " lib=" << loader.getClassLibraryPath(c) << std::endl;
        listed = true;
      }
    }
    boost::shared_ptr<nav_core::BaseGlobalPlanner> p = loader.createInstance("daga_guided_follower/DagaPathPlanner");
    std::cout << "createInstance OK ptr=" << (p ? "non-null" : "null") << " listed=" << listed << std::endl;
    return (p && listed) ? 0 : 2;
  }
  catch (const std::exception& e)
  {
    std::cout << "PLUGIN LOAD FAILED: " << e.what() << std::endl;
    return 1;
  }
}
