#!/usr/bin/env python3
import sys, termios, tty, select, time
import rospy, actionlib
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal, JointTolerance
from std_srvs.srv import Trigger

ARM  = ["base_yaw","joint2","joint3","joint4"]
GRIP = ["joint5","joint6"]

# joint limits (rad)
LIMITS = {
    "base_yaw":(-3.14159,  3.14159),
    "joint2":  (-3.14,     3.14),
    "joint3":  (-2.618,    2.618),
    "joint4":  (-1.571,    1.571),
    "joint5":  (-0.04433,  0.0),
    "joint6":  (0.0,       0.04433),
}
HOME = {"base_yaw":0.0,"joint2":0.0,"joint3":0.0,"joint4":0.0,"joint5":-0.02,"joint6":+0.02}

HELP = """Keyboard teleop (UPPERCASE = hold SHIFT)
 Arm:  A/D  S/W  Q/E  F/R     Grip:  J/U  K/I
 Home: h    Reset: z           Faster/slower: + / -
 Duration: [ / ]               Cancel: !
 Quit: X or Ctrl-C
"""

# ---------- console keyboard ----------
class Kb:
    def __init__(self): self.old = termios.tcgetattr(sys.stdin)
    def __enter__(self): tty.setcbreak(sys.stdin.fileno()); return self
    def __exit__(self, *a): termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old)
    def getch(self, timeout=0.01):  # faster poll
        dr,_,_ = select.select([sys.stdin], [], [], timeout)
        return sys.stdin.read(1) if dr else None

def clamp(n, v):
    lo, hi = LIMITS[n]; return max(lo, min(hi, v))

# ---------- teleop with action clients ----------
class Teleop:
    def __init__(self):
        self.js = {}
        self.arm_step  = 10.0 * 3.14159/180.0   # 10 deg
        self.grip_step = 0.02
        self.duration_s = 0.12                  # ~120 ms per step

        rospy.Subscriber("/joint_states", JointState, self._js_cb, queue_size=1)

        self.arm_ac  = actionlib.SimpleActionClient("/arm_controller/follow_joint_trajectory",
                                                   FollowJointTrajectoryAction)
        self.grip_ac = actionlib.SimpleActionClient("/gripper_controller/follow_joint_trajectory",
                                                   FollowJointTrajectoryAction)
        rospy.loginfo("Waiting for controllers...")
        self.arm_ac.wait_for_server()
        self.grip_ac.wait_for_server()
        rospy.loginfo("Controllers ready.")

        try:
            rospy.wait_for_service("/scene/reset", 0.5)
            self.reset_srv = rospy.ServiceProxy("/scene/reset", Trigger, persistent=True)
        except rospy.ROSException:
            self.reset_srv = None

    def _js_cb(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.js[n] = p

    def _goal(self, names, target):
        jt = JointTrajectory()
        jt.joint_names = names
        pt = JointTrajectoryPoint()
        pt.positions = [target[n] for n in names]
        pt.time_from_start.nsecs = int(max(0.05, self.duration_s) * 1e9)
        jt.points = [pt]
        g = FollowJointTrajectoryGoal()
        g.trajectory = jt
        g.goal_time_tolerance = rospy.Duration(0.3)
        # add tolerances so tiny moves don't abort
        for j in names:
            g.goal_tolerance.append(JointTolerance(name=j, position=0.05))
        return g

    def send_increment(self, name, sgn):
        # Cancel any running goals immediately
        self.arm_ac.cancel_all_goals()
        self.grip_ac.cancel_all_goals()

        step = self.grip_step if name in ("joint5","joint6") else self.arm_step
        t = dict(self.js)
        t[name] = clamp(name, t.get(name, 0.0) + sgn*step)

        g_arm  = self._goal(ARM,  t)
        g_grip = self._goal(GRIP, t)

        self.arm_ac.send_goal(g_arm)
        self.grip_ac.send_goal(g_grip)

    def go_home(self):
        self.arm_ac.cancel_all_goals()
        self.grip_ac.cancel_all_goals()
        t = dict(self.js); t.update(HOME)
        self.arm_ac.send_goal(self._goal(ARM, t))
        self.grip_ac.send_goal(self._goal(GRIP, t))

    def cancel(self):
        self.arm_ac.cancel_all_goals()
        self.grip_ac.cancel_all_goals()

    def reset_scene(self):
        if self.reset_srv:
            try: rospy.loginfo("Scene reset: %s", self.reset_srv().message)
            except Exception as e: rospy.logwarn("Reset failed: %s", e)
        else:
            rospy.logwarn("Reset service /scene/reset not available")

def main():
    rospy.init_node("teleop_keyboard_fast")
    tele = Teleop()
    print(HELP)

    mapping = {
        'A':("base_yaw",-1),'D':("base_yaw",+1),
        'S':("joint2",-1),   'W':("joint2",+1),
        'Q':("joint3",-1),   'E':("joint3",+1),
        'F':("joint4",-1),   'R':("joint4",+1),
        'J':("joint5",-1),   'U':("joint5",+1),
        'K':("joint6",-1),   'I':("joint6",+1),
    }

    with Kb() as kb:
        while not rospy.is_shutdown():
            c = kb.getch(0.01)
            if not c: continue
            if c in ('x','X'): break
            if c == '!': tele.cancel()
            elif c == 'h': tele.go_home()
            elif c in ('z','Z'): tele.reset_scene()
            elif c == '+':
                tele.arm_step  = min(0.35, tele.arm_step*1.5)
                tele.grip_step = min(0.05, tele.grip_step*1.5)
                rospy.loginfo("step: arm=%.1f deg, grip=%.3f rad",
                              tele.arm_step*180/3.14159, tele.grip_step)
            elif c == '-':
                tele.arm_step  = max(0.0087, tele.arm_step/1.5)
                tele.grip_step = max(0.001, tele.grip_step/1.5)
                rospy.loginfo("step: arm=%.1f deg, grip=%.3f rad",
                              tele.arm_step*180/3.14159, tele.grip_step)
            elif c == '[':
                tele.duration_s = max(0.05, tele.duration_s*0.8)
                rospy.loginfo("duration: %.0f ms", tele.duration_s*1000)
            elif c == ']':
                tele.duration_s = min(0.8, tele.duration_s/0.8)
                rospy.loginfo("duration: %.0f ms", tele.duration_s*1000)
            elif c in mapping:
                j, s = mapping[c]
                tele.send_increment(j, s)

if __name__ == "__main__":
    try: main()
    except rospy.ROSInterruptException: pass

