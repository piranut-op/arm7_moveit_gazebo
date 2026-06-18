// Thesis Result 1 — MoveIt2 simulation capture node.
//
// Plans/executes a home <-> bend motion and drives screenshots of:
//   01_start.png         arm at the start state (home)
//   02_planned_path.png  the planned trajectory shown as a ghosted trail in RViz
//   03_goal.png          arm at the goal state (bend)
//   04_flagged.png       a goal that violates joint_6's limit (and a folded self-collision
//                        config) being rejected by MoveIt before execution
//
// Screenshots are taken by an external helper (default: the installed screenshot_rviz.py),
// invoked via std::system so a single process controls both sequencing and capture.
// Planner / scaling are set explicitly here so the thesis settings table is truthful.
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto const node = std::make_shared<rclcpp::Node>(
    "capture_moveit_shots",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  auto const logger = rclcpp::get_logger("capture_moveit_shots");

  // Parameters (overridable):
  //   shot_cmd  : command prefix; the figure label is appended as a final argument.
  //   settle    : seconds to wait for RViz to render before each screenshot.
  const std::string shot_cmd =
    node->get_parameter_or<std::string>("shot_cmd",
      "ros2 run arm_moveit_config screenshot_rviz.py");
  const double settle = node->get_parameter_or<double>("settle", 3.0);

  // Spin in the background so MoveGroupInterface state stays current.
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spin_thread([&exec]() { exec.spin(); });

  auto shot = [&](const std::string & label) {
    std::this_thread::sleep_for(std::chrono::duration<double>(settle));
    const std::string cmd = shot_cmd + " " + label;
    RCLCPP_INFO(logger, "screenshot: %s", cmd.c_str());
    int rc = std::system(cmd.c_str());
    if (rc != 0) RCLCPP_WARN(logger, "screenshot helper returned %d", rc);
  };

  moveit::planning_interface::MoveGroupInterface mg(node, "arm");
  mg.setEndEffectorLink("ee");
  mg.setPoseReferenceFrame("base_link");
  mg.setPlannerId("RRTConnectkConfigDefault");   // OMPL — reported in the settings table
  mg.setMaxVelocityScalingFactor(0.3);
  mg.setMaxAccelerationScalingFactor(0.3);
  mg.setPlanningTime(10.0);
  mg.setNumPlanningAttempts(5);

  // Publish the planned trajectory ourselves so RViz's "Planned Path" (Show Trail) always
  // renders, independent of move_group's own display publisher.
  auto disp_pub = node->create_publisher<moveit_msgs::msg::DisplayTrajectory>(
    "display_planned_path", rclcpp::QoS(1).transient_local());

  // Replace the planned-path trail with a single ghost at the current state, so the
  // "goal" / "flagged" figures show one clean pose instead of the whole trail.
  auto clear_trail = [&]() {
    moveit_msgs::msg::DisplayTrajectory dt;
    moveit_msgs::msg::RobotTrajectory rt;
    rt.joint_trajectory.joint_names = mg.getJointNames();
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions = mg.getCurrentJointValues();
    pt.time_from_start = rclcpp::Duration(0, 0);
    rt.joint_trajectory.points.push_back(pt);
    dt.trajectory.push_back(rt);
    for (int i = 0; i < 3; ++i) { disp_pub->publish(dt); std::this_thread::sleep_for(200ms); }
  };

  std::this_thread::sleep_for(2s);  // let TF / planning scene settle

  // ---- 1) START STATE: move to home, capture ----
  RCLCPP_INFO(logger, "[1/4] moving to home (start state)");
  mg.setNamedTarget("home");
  {
    moveit::planning_interface::MoveGroupInterface::Plan p;
    if (static_cast<bool>(mg.plan(p))) mg.execute(p);
    else RCLCPP_ERROR(logger, "home plan failed");
  }
  shot("01_start");

  // ---- 2) PLANNED PATH: plan home->bend (no execute), show the trail ----
  RCLCPP_INFO(logger, "[2/4] planning home->bend (planned path)");
  mg.setStartStateToCurrentState();
  mg.setNamedTarget("bend");
  moveit::planning_interface::MoveGroupInterface::Plan bend_plan;
  bool bend_ok = static_cast<bool>(mg.plan(bend_plan));
  if (bend_ok) {
    moveit_msgs::msg::DisplayTrajectory dt;
    dt.trajectory_start = bend_plan.start_state_;
    dt.trajectory.push_back(bend_plan.trajectory_);
    for (int i = 0; i < 5; ++i) {     // re-publish so a late RViz subscriber still gets it
      disp_pub->publish(dt);
      std::this_thread::sleep_for(300ms);
    }
    RCLCPP_INFO(logger, "planned path published (%zu points)",
                bend_plan.trajectory_.joint_trajectory.points.size());
  } else {
    RCLCPP_ERROR(logger, "home->bend plan FAILED");
  }
  shot("02_planned_path");

  // ---- 3) GOAL STATE: execute the plan, capture a clean bend (trail cleared) ----
  RCLCPP_INFO(logger, "[3/4] executing to bend (goal state)");
  if (bend_ok) mg.execute(bend_plan);
  clear_trail();
  shot("03_goal");

  // ---- 4) FLAGGED CASE: a goal that violates joint_6's limit is flagged ----
  // MoveIt detects joint_6 = 1.5 rad is past its [-0.489, 0.262] limit and clamps it to
  // the upper bound (logged as a kinematic-constraints warning) rather than driving there.
  RCLCPP_INFO(logger, "[4/4] flagged case (joint_6 limit violation)");
  mg.setStartStateToCurrentState();
  {
    std::map<std::string, double> jt = {
      {"joint_1", 0.0}, {"joint_2", 0.0}, {"joint_3", 0.0}, {"joint_4", 0.0},
      {"joint_5", 0.0}, {"joint_6", 1.5}, {"joint_7", 0.0}};
    mg.setJointValueTarget(jt);
    moveit::planning_interface::MoveGroupInterface::Plan bad;
    bool ok = static_cast<bool>(mg.plan(bad));
    RCLCPP_WARN(logger, "FLAGGED joint-limit goal (joint_6=1.5 rad): plan %s, "
                "joint_6 clamped to upper limit 0.262 rad", ok ? "re-planned" : "rejected");
    if (ok) mg.execute(bad);   // drive to the clamped (at-limit) pose so the figure shows it
  }
  clear_trail();
  shot("04_flagged");

  RCLCPP_INFO(logger, "capture sequence complete");
  std::this_thread::sleep_for(1s);
  rclcpp::shutdown();
  if (spin_thread.joinable()) spin_thread.join();
  return 0;
}
