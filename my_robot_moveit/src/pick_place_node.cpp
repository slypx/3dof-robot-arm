#include <ros/ros.h>
#include <std_srvs/SetBool.h>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <moveit_msgs/CollisionObject.h>
#include <moveit_msgs/AttachedCollisionObject.h>
#include <moveit_msgs/PlanningScene.h>
#include <moveit_msgs/GetPlanningScene.h>

#include <geometry_msgs/Pose.h>
#include <shape_msgs/SolidPrimitive.h>

#include <map>
#include <string>
#include <vector>
#include <cmath>

/* --------------------------------------------------------------------------
 * Math for a symmetric two-finger prismatic gripper
 *
 * link5 moves along +Y when joint5 decreases (limit [-L, 0] m)
 * link6 moves along -Y when joint6 increases (limit [0, +L] m)
 *
 * Tip-to-tip gap when fully open: G_open = L + L = 2L
 * Desired object width: a (m)  => half-width a/2
 * Required travel per finger to touch: delta_touch = L - a/2
 * We command a small overtravel (preload)   : delta_over = 0.002 m (2 mm)
 * Final target:
 *   joint5 = -(delta_touch + delta_over)
 *   joint6 = +(delta_touch + delta_over)
 *
 * With your URDF limits L = 0.04433 m, a = 0.04 m:
 *   delta_touch = 0.04433 - 0.02 = 0.02433 m
 *   target = 0.02433 + 0.002 = 0.02633 m => j5=-0.02633, j6=+0.02633
 *
 * We clamp to joint limits to be safe.
 * -------------------------------------------------------------------------- */
 
static void setMoveItTolerances(moveit::planning_interface::MoveGroupInterface& group)
{
  group.setGoalJointTolerance(0.02);       // ~1.1 deg or 2 cm for pris
  group.setGoalPositionTolerance(0.01);    // 10 mm
  group.setGoalOrientationTolerance(0.02); // ~1.1 deg
}

static void setAllowedCollisionFor(ros::ServiceClient& get_scene_cli,
                                   ros::Publisher& scene_pub,
                                   const std::string& object_id,
                                   const std::vector<std::string>& links,
                                   bool allow)
{
  moveit_msgs::GetPlanningScene srv;
  srv.request.components.components =
      moveit_msgs::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
  if (!get_scene_cli.call(srv))
  {
    ROS_WARN("GetPlanningScene service call failed; cannot change ACM.");
    return;
  }

  moveit_msgs::PlanningScene scene_diff;
  scene_diff.is_diff = true;
  scene_diff.allowed_collision_matrix = srv.response.scene.allowed_collision_matrix;

  auto& acm = scene_diff.allowed_collision_matrix;

  auto ensure_entry = [&](const std::string& name) -> int {
    for (size_t i = 0; i < acm.entry_names.size(); ++i)
      if (acm.entry_names[i] == name) return static_cast<int>(i);
    acm.entry_names.push_back(name);
    moveit_msgs::AllowedCollisionEntry entry;
    entry.enabled.resize(acm.entry_names.size(), false);
    acm.entry_values.push_back(entry);
    for (auto& row : acm.entry_values)
      if (row.enabled.size() < acm.entry_names.size())
        row.enabled.resize(acm.entry_names.size(), false);
    return static_cast<int>(acm.entry_names.size() - 1);
  };

  const int obj_idx = ensure_entry(object_id);
  for (const auto& link : links)
  {
    const int link_idx = ensure_entry(link);
    acm.entry_values[obj_idx].enabled[link_idx] = allow;
    acm.entry_values[link_idx].enabled[obj_idx] = allow;
  }

  scene_pub.publish(scene_diff);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "pick_place_node");
  ros::NodeHandle nh;
  ros::AsyncSpinner spinner(1);
  spinner.start();

  // MoveIt execution slack


  // Try enabling Gazebo grasp plugin (non-fatal)
  {
    ros::ServiceClient en = nh.serviceClient<std_srvs::SetBool>("/gazebo_grasp_plugin_ros/enable", true);
    if (en.waitForExistence(ros::Duration(1.0))) {
      std_srvs::SetBool srv; srv.request.data = true;
      if (en.call(srv))
        ROS_INFO_STREAM("gazebo_grasp_plugin_ros enable: " << (srv.response.success ? "OK" : "FAIL") << " - " << srv.response.message);
    }
  }

  moveit::planning_interface::MoveGroupInterface arm("arm");
  moveit::planning_interface::MoveGroupInterface gripper("gripper");
  setMoveItTolerances(arm);
  setMoveItTolerances(gripper);
  arm.setPlanningTime(3.0);
  gripper.setPlanningTime(2.0);

  // Slower/safer
  arm.setMaxVelocityScalingFactor(0.2);
  arm.setMaxAccelerationScalingFactor(0.2);
  gripper.setMaxVelocityScalingFactor(0.3);
  gripper.setMaxAccelerationScalingFactor(0.3);
  arm.setNumPlanningAttempts(10);
  arm.allowReplanning(true);

  auto planAndExec = [&](moveit::planning_interface::MoveGroupInterface& g, const char* tag) -> bool {
    for (int tries = 0; tries < 3; ++tries) {
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      g.setStartStateToCurrentState();
      if (g.plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS) {
        auto rc = g.execute(plan);
        g.stop();
        ros::Duration(0.05).sleep();
        if (rc == moveit::planning_interface::MoveItErrorCode::SUCCESS) return true;
        ROS_WARN("Execute failed (%s, try %d).", tag, tries+1);
      } else {
        ROS_WARN("Plan failed (%s, try %d).", tag, tries+1);
      }
      ros::Duration(0.05).sleep();
    }
    ROS_ERROR("Plan/execute failed: %s", tag);
    return false;
  };

  moveit::planning_interface::PlanningSceneInterface planning_scene;

  ros::ServiceClient get_scene_cli =
      nh.serviceClient<moveit_msgs::GetPlanningScene>("get_planning_scene");
  ros::Publisher scene_pub =
      nh.advertise<moveit_msgs::PlanningScene>("planning_scene", 1, true);

  ros::Duration(0.5).sleep();

  // Scene geometry (meters)
  const double cube_height = 0.10;            // 10 cm
  const double object_size = 0.04;            // 4 cm cube
  const double object_height = object_size;
  const double object_half = object_size * 0.5;

  std::vector<moveit_msgs::CollisionObject> objects(3);

  // Cube A
  objects[0].id = "cube_a";
  objects[0].header.frame_id = "base_link";
  shape_msgs::SolidPrimitive cube;
  cube.type = shape_msgs::SolidPrimitive::BOX;
  cube.dimensions = {0.10, 0.10, cube_height};
  geometry_msgs::Pose cube_a_pose;
  cube_a_pose.position.x = 0.30;
  cube_a_pose.position.y = 0.00;
  cube_a_pose.position.z = cube_height * 0.5;            // 0.05
  cube_a_pose.orientation.w = 1.0;
  objects[0].primitives.push_back(cube);
  objects[0].primitive_poses.push_back(cube_a_pose);
  objects[0].operation = objects[0].ADD;

  // Cube B
  objects[1] = objects[0];
  objects[1].id = "cube_b";
  objects[1].primitive_poses[0].position.x = 0.00;
  objects[1].primitive_poses[0].position.y = -0.30;

  // Red object on cube A (+5 mm clearance)
  objects[2].id = "object";
  objects[2].header.frame_id = "base_link";
  shape_msgs::SolidPrimitive obj;
  obj.type = shape_msgs::SolidPrimitive::BOX;
  obj.dimensions = {object_size, object_size, object_height};
  geometry_msgs::Pose obj_pose;
  obj_pose.position.x = 0.30;
  obj_pose.position.y = 0.00;
  obj_pose.position.z = cube_height + object_half + 0.005; // 0.125
  obj_pose.orientation.w = 1.0;
  objects[2].primitives.push_back(obj);
  objects[2].primitive_poses.push_back(obj_pose);
  objects[2].operation = objects[2].ADD;

  planning_scene.applyCollisionObjects(objects);
  ros::Duration(0.5).sleep();

  const std::vector<std::string> fingertips = {"link5","link6","gripper"};
  setAllowedCollisionFor(get_scene_cli, scene_pub, "cube_a", fingertips, true);
  setAllowedCollisionFor(get_scene_cli, scene_pub, "cube_b", fingertips, true);
  setAllowedCollisionFor(get_scene_cli, scene_pub, "object",  fingertips, true);

  // === MATH: compute gripper close target for 4 cm cube ===
  const double L = 0.04433;            // half-stroke (m) from URDF limits
  const double a = object_size;        // object width (m)
  const double delta_touch = L - 0.5*a;        // per-finger to touch
  const double delta_over  = 0.002;            // 2 mm preload
  const double target_travel = std::max(0.0, delta_touch + delta_over); // safety
  // Clamp to limits (avoid exceeding)
  const double j5_target = -std::min(target_travel, L);
  const double j6_target =  std::min(target_travel, L);
  ROS_INFO_STREAM("Computed gripper close targets (m): j5="<< j5_target << " j6="<< j6_target
                  << " (touch="<< delta_touch << ", over="<< delta_over << ")");

  auto openGripper = [&](moveit::planning_interface::MoveGroupInterface& g){
    std::map<std::string,double> vals{{"joint5",0.0},{"joint6",0.0}};
    g.setJointValueTarget(vals);
    planAndExec(g, "openGripper");
  };
  auto closeGripper = [&](moveit::planning_interface::MoveGroupInterface& g){
    // Temporarily tighten goal tolerance so we *really* reach the pinch
    const double prev = g.getGoalJointTolerance();
    g.setGoalJointTolerance(0.002); // 2 mm
    std::map<std::string,double> vals{{"joint5",j5_target},{"joint6",j6_target}};
    g.setJointValueTarget(vals);
    planAndExec(g, "closeGripper");
    g.setGoalJointTolerance(prev);
  };

  // --- Scene 1: Pre-grasp ---
  std::map<std::string,double> pregrasp = {
    {"base_yaw", 0.0},
    {"joint2",  -0.25},
    {"joint3",   1.665},
    {"joint4",   1.5707}
  };
  arm.setJointValueTarget(pregrasp);
  planAndExec(arm, "pregrasp");
  openGripper(gripper);

  // --- Scene 2: Lower to pick ---
  std::map<std::string,double> pick_pose = pregrasp;
  pick_pose["joint2"] = -0.325;
  arm.setJointValueTarget(pick_pose);
  planAndExec(arm, "pick_approach");

  ros::Duration(0.15).sleep();
  closeGripper(gripper);

  // Micro-press to seat the grasp, then return
  std::map<std::string,double> press = pick_pose;  press["joint2"] -= 0.01;
  arm.setJointValueTarget(press);
  planAndExec(arm, "press");
  arm.setJointValueTarget(pick_pose);
  planAndExec(arm, "return_from_press");
  ros::Duration(0.15).sleep();

  // Attach the object (for planning)
  moveit_msgs::AttachedCollisionObject attach;
  attach.link_name = "link6";
  attach.object = objects[2];
  attach.touch_links = {"link5","link6","gripper"};
  attach.object.operation = attach.object.ADD;
  planning_scene.applyAttachedCollisionObject(attach);
  ros::Duration(0.2).sleep();

  // --- Scene 3: Lift ---
  std::map<std::string,double> lift_pose = {
    {"base_yaw", 0.0},
    {"joint2",  -0.783},
    {"joint3",   1.665},
    {"joint4",   1.5707}
  };
  arm.setJointValueTarget(lift_pose);
  planAndExec(arm, "lift");

  // --- Scene 4: Rotate ---
  std::map<std::string,double> rotate_pose = {
    {"base_yaw", -1.571},
    {"joint2",   -0.783},
    {"joint3",    1.665},
    {"joint4",    1.5707}
  };
  arm.setJointValueTarget(rotate_pose);
  planAndExec(arm, "rotate");

  // --- Scene 5: Place ---
  std::map<std::string,double> place_pose = {
    {"base_yaw", -1.571},
    {"joint2",   -0.325},
    {"joint3",    1.665},
    {"joint4",    1.5707}
  };
  arm.setJointValueTarget(place_pose);
  planAndExec(arm, "place");

  // --- Scene 6: Release ---
  arm.detachObject("object");
  ros::Duration(0.2).sleep();
  openGripper(gripper);

  // Update world with placed object
  moveit_msgs::CollisionObject placed;
  placed.id = "object";
  placed.header.frame_id = "base_link";
  placed.primitives.push_back(obj);
  geometry_msgs::Pose placed_pose;
  placed_pose.position.x = 0.0;
  placed_pose.position.y = -0.3;
  placed_pose.position.z = cube_height + object_half + 0.005; // 0.125
  placed_pose.orientation.w = 1.0;
  placed.primitive_poses.push_back(placed_pose);
  placed.operation = placed.ADD;
  planning_scene.applyCollisionObjects({placed});

  
  // === PART 2: Return 4 cm cube 'object' to its original spawn pose ===

  // We are currently at the place location with the gripper open.
  // 1) Approach and grasp the object again at the placed location.
  // Reuse the 'place_pose' joint target to be right above the object.
  arm.setJointValueTarget(place_pose);
  planAndExec(arm, "re-approach_placed");

  // Close gripper to grasp
  closeGripper(gripper);
  ros::Duration(0.15).sleep();

  // Remove world instance of 'object' and attach to gripper for planning
  {
    moveit_msgs::CollisionObject remove_obj;
    remove_obj.id = "object";
    remove_obj.header.frame_id = "base_link";
    remove_obj.operation = remove_obj.REMOVE;
    planning_scene.applyCollisionObjects({remove_obj});
    ros::Duration(0.1).sleep();

    moveit_msgs::AttachedCollisionObject attach2;
    attach2.link_name = "link6";
    // Use the same primitive definition 'obj' from above
    attach2.object.id = "object";
    attach2.object.header.frame_id = "base_link";
    attach2.object.primitives.push_back(obj);
    geometry_msgs::Pose grasped_pose = placed_pose; // current grasp location
    attach2.object.primitive_poses.push_back(grasped_pose);
    attach2.touch_links = {"link5","link6","gripper"};
    attach2.object.operation = attach2.object.ADD;
    planning_scene.applyAttachedCollisionObject(attach2);
    ros::Duration(0.2).sleep();
  }

  // 2) Lift, rotate back to face the original location, and move above cube A
  std::map<std::string,double> lift_back = {
    {"base_yaw", -1.571},
    {"joint2",   -0.783},
    {"joint3",    1.665},
    {"joint4",    1.5707}
  };
  arm.setJointValueTarget(lift_back);
  planAndExec(arm, "lift_back");

  std::map<std::string,double> rotate_back = {
    {"base_yaw", 0.0},
    {"joint2",   -0.783},
    {"joint3",    1.665},
    {"joint4",    1.5707}
  };
  arm.setJointValueTarget(rotate_back);
  planAndExec(arm, "rotate_back");

  // Move to the pick height above cube A (reuse original pick posture)
  std::map<std::string,double> preplace_spawn = {
    {"base_yaw", 0.0},
    {"joint2",  -0.325},
    {"joint3",   1.665},
    {"joint4",   1.5707}
  };
  arm.setJointValueTarget(preplace_spawn);
  planAndExec(arm, "move_over_spawn");

  // 3) Release back on top of cube A at original pose
  arm.detachObject("object");
  ros::Duration(0.15).sleep();
  openGripper(gripper);

  // Re-add the object to the world at its original pose (obj_pose from above)
  {
    moveit_msgs::CollisionObject back;
    back.id = "object";
    back.header.frame_id = "base_link";
    back.primitives.push_back(obj);
    back.primitive_poses.push_back(obj_pose);
    back.operation = back.ADD;
    planning_scene.applyCollisionObjects({back});
  }
  ros::Duration(0.2).sleep();

  ROS_INFO("Part2: Returned 4cm object to original spawn.");
ROS_INFO("Pick&Place done (math-tuned gripper).");
  ros::shutdown();
  return 0;
}
