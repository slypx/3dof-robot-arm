#!/usr/bin/env python3
import rospy
from moveit_commander import roscpp_initialize, roscpp_shutdown
from moveit_msgs.srv import GetPlanningScene, GetPlanningSceneRequest

def main():
    roscpp_initialize([])
    rospy.init_node("check_camera_acm", anonymous=True)

    rospy.wait_for_service("/get_planning_scene")
    get_scene = rospy.ServiceProxy("/get_planning_scene", GetPlanningScene)

    req = GetPlanningSceneRequest()
    req.components.components = req.components.ALLOWED_COLLISION_MATRIX
    scene = get_scene(req).scene

    acm = scene.allowed_collision_matrix
    test_links = ["link5", "link6", "gripper", "cube_a", "object", 
                  "base_link", "link1", "link2", "link3", "link4"]

    print("\n=== Checking collisions for camera_link ===")
    if "camera_link" not in acm.entry_names:
        print("camera_link NOT found in ACM (check your SRDF/YAML edits!)")
    else:
        cam_idx = acm.entry_names.index("camera_link")
        for i, link in enumerate(acm.entry_names):
            if link in test_links:
                allowed = acm.entry_values[cam_idx].enabled[i]
                print(f"camera_link vs {link}: {'ALLOWED' if allowed else 'BLOCKED'}")

    print("==========================================\n")
    roscpp_shutdown()

if __name__ == "__main__":
    main()

