#!/usr/bin/env python
import rospy
import smach
import smach_ros
import subprocess
import time
from std_msgs.msg import Bool

def map_grasp_to_place(grasp_index):
    return {2: 2, 1: 0, 0: 1}.get(grasp_index, -1)

class RunCommand(smach.State):
    def __init__(self, name, cmd, wait_time=2.0):
        smach.State.__init__(self, outcomes=['succeeded', 'failed'])
        self.cmd = cmd
        self.wait_time = wait_time
        self.name = name

    def execute(self, userdata):
        rospy.loginfo(f"[{self.name}] Executing: {self.cmd}")
        try:
            subprocess.Popen(self.cmd, shell=True)
            time.sleep(self.wait_time)
            return 'succeeded'
        except Exception as e:
            rospy.logerr(f"[{self.name}] Failed: {e}")
            return 'failed'

class GraspOrPlace(smach.State):
    def __init__(self, mode, index):
        smach.State.__init__(self, outcomes=['succeeded', 'failed'])
        self.mode = mode
        self.index = index

    def execute(self, userdata):
        if self.mode == "grasp":
            cmd = f"rosrun tiago_move grip_with_index _marker_index:={self.index}"
        elif self.mode == "place":
            cmd = f"rosrun tiago_move tiago_place_node _marker_index:={self.index}"
        else:
            rospy.logerr("Invalid mode for GraspOrPlace")
            return 'failed'

        rospy.loginfo(f"[{self.mode.upper()}] Executing: {cmd}")
        try:
            result = subprocess.call(cmd, shell=True)
            if result != 0 and self.mode == "grasp":
                rospy.logwarn(f"[{self.mode.upper()}] Grasp failed.")
            return 'succeeded' if result == 0 else 'failed'
        except Exception as e:
            rospy.logerr(f"[{self.mode.upper()}] Failed: {e}")
            return 'failed'

class WaitForTargetReady(smach.State):
    def __init__(self, timeout=15.0):
        smach.State.__init__(self, outcomes=['succeeded', 'timeout'])
        self.ready = False
        self.timeout = timeout

    def detected_cb(self, msg):
        if msg.data:
            rospy.loginfo("[YOLO] Target detected and ready!")
            self.ready = True

    def execute(self, userdata):
        self.ready = False
        rospy.Subscriber("/detected_target_ready", Bool, self.detected_cb)
        start_time = rospy.Time.now()

        rospy.loginfo("[YOLO] Waiting for /detected_target_ready...")

        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if self.ready:
                return 'succeeded'
            if (rospy.Time.now() - start_time).to_sec() > self.timeout:
                rospy.logwarn("[YOLO] Timeout waiting for detection.")
                return 'timeout'
            rate.sleep()

def create_grasp_sequence(grasp_index):
    sm = smach.StateMachine(outcomes=['succeeded', 'failed'])
    with sm:
        smach.StateMachine.add('OPEN_OCTOMAP',
            RunCommand("OPEN_OCTOMAP", "roslaunch tiago_moveit_config move_group.launch camera:=true", 5),
            transitions={'succeeded': 'START_FILTERING', 'failed': 'failed'})

        smach.StateMachine.add('START_FILTERING',
            RunCommand("START_FILTERING", "rosrun topic_tools throttle messages /xtion/depth_registered/points 1 /throttle_filtering_points/filtered_points", 2),
            transitions={'succeeded': 'HEAD_SCAN', 'failed': 'failed'})

        smach.StateMachine.add('HEAD_SCAN',
            RunCommand("HEAD_SCAN", "rosparam load $(rospack find tiago_moveit_tutorial)/config/tiago_octomap_motions.yaml && rosrun play_motion run_motion head_look_around", 20),
            transitions={'succeeded': 'DETECT_RED', 'failed': 'failed'})
        
        smach.StateMachine.add('DETECT_RED',
            RunCommand("DETECT_RED", "rosrun red_marker_detector red_marker_detector_table.py", 20),
            transitions={'succeeded': 'HEAD_SWEEP', 'failed': 'failed'})
        
        smach.StateMachine.add('HEAD_SWEEP',
            RunCommand("HEAD_SWEEP", "rosrun controllers_tutorials run_traj_control_A", 15),
            transitions={'succeeded': 'START_YOLO', 'failed': 'failed'})

        smach.StateMachine.add('START_YOLO',
            RunCommand("START_YOLO", "roslaunch yolo_detection_filter detection_filter.launch", 3),
            transitions={'succeeded': 'WAIT_FOR_DETECTION', 'failed': 'failed'})

        smach.StateMachine.add('WAIT_FOR_DETECTION',
            WaitForTargetReady(timeout=15.0),
            transitions={'succeeded': 'GRASP', 'timeout': 'failed'})

        smach.StateMachine.add('GRASP',
            GraspOrPlace("grasp", grasp_index),
            transitions={'succeeded': 'succeeded', 'failed': 'failed'})
    return sm

def create_place_sequence(place_index):
    sm = smach.StateMachine(outcomes=['succeeded', 'failed'])
    with sm:
        smach.StateMachine.add('OPEN_OCTOMAP',
            RunCommand("OPEN_OCTOMAP", "roslaunch tiago_moveit_config move_group.launch camera:=true", 5),
            transitions={'succeeded': 'START_FILTERING', 'failed': 'failed'})

        smach.StateMachine.add('START_FILTERING',
            RunCommand("START_FILTERING", "rosrun topic_tools throttle messages /xtion/depth_registered/points 1 /throttle_filtering_points/filtered_points", 2),
            transitions={'succeeded': 'HEAD_SCAN', 'failed': 'failed'})

        smach.StateMachine.add('HEAD_SCAN',
            RunCommand("HEAD_SCAN", "rosparam load $(rospack find tiago_moveit_tutorial)/config/tiago_octomap_motions.yaml && rosrun play_motion run_motion head_look_around", 20),
            transitions={'succeeded': 'DETECT_RED', 'failed': 'failed'})
        
        smach.StateMachine.add('DETECT_RED',
            RunCommand("DETECT_RED", "rosrun red_marker_detector red_marker_detector_cabinet.py", 10),
            transitions={'succeeded': 'HEAD_SWEEP', 'failed': 'failed'})

        smach.StateMachine.add('HEAD_SWEEP',
            RunCommand("HEAD_SWEEP", "rosrun controllers_tutorials run_traj_control_B", 15),
            transitions={'succeeded': 'PLACE', 'failed': 'failed'})

        smach.StateMachine.add('PLACE',
            GraspOrPlace("place", place_index),
            transitions={'succeeded': 'succeeded', 'failed': 'failed'})
    return sm

def create_round_state_machine(round_index):
    sm = smach.StateMachine(outcomes=['succeeded', 'skipped', 'failed'])
    place_index = map_grasp_to_place(round_index)

    with sm:
        smach.StateMachine.add('RAISE_HEAD_A',
            RunCommand("RAISE_HEAD", "rosrun controllers_tutorials raise_head", 2),
            transitions={'succeeded': 'NAVIGATE_TO_A', 'failed': 'skipped'})

        smach.StateMachine.add('NAVIGATE_TO_A',
            RunCommand("NAV_TO_A", "roslaunch tiago_move tiago_move_A.launch", 45),
            transitions={'succeeded': 'GRASP_SEQUENCE', 'failed': 'skipped'})

        smach.StateMachine.add('GRASP_SEQUENCE',
            create_grasp_sequence(round_index),
            transitions={'succeeded': 'RAISE_HEAD_B', 'failed': 'skipped'})

        smach.StateMachine.add('RAISE_HEAD_B',
            RunCommand("RAISE_HEAD", "rosrun controllers_tutorials raise_head", 2),
            transitions={'succeeded': 'NAVIGATE_TO_B', 'failed': 'skipped'})

        smach.StateMachine.add('NAVIGATE_TO_B',
            RunCommand("NAV_TO_B", "roslaunch tiago_move tiago_move_B.launch", 45),
            transitions={'succeeded': 'PLACE_SEQUENCE', 'failed': 'skipped'})

        smach.StateMachine.add('PLACE_SEQUENCE',
            create_place_sequence(place_index),
            transitions={'succeeded': 'succeeded', 'failed': 'skipped'})
    return sm

class RoundManager(smach.State):
    def __init__(self, max_rounds=3):
        smach.State.__init__(self, outcomes=['continue', 'done'], output_keys=['current_round'])
        self.round = 0
        self.max_rounds = max_rounds

    def execute(self, userdata):
        if self.round < self.max_rounds:
            userdata.current_round = self.round
            rospy.loginfo(f"[ROUND_MANAGER] Starting round {self.round}")
            self.round += 1
            return 'continue'
        else:
            rospy.loginfo("[ROUND_MANAGER] All rounds completed.")
            return 'done'

class DoRound(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['succeeded', 'skipped', 'failed'], input_keys=['current_round'])

    def execute(self, userdata):
        round_sm = create_round_state_machine(userdata.current_round)
        outcome = round_sm.execute()
        return outcome

def main():
    rospy.init_node('tiago_smach_main')
    sm_top = smach.StateMachine(outcomes=['DONE'])

    with sm_top:
        smach.StateMachine.add('ROUND_MANAGER',
            RoundManager(max_rounds=3),
            transitions={'continue': 'DO_ROUND', 'done': 'DONE'})

        smach.StateMachine.add('DO_ROUND',
            DoRound(),
            transitions={'succeeded': 'ROUND_MANAGER',
                         'skipped': 'ROUND_MANAGER',
                         'failed': 'ROUND_MANAGER'})

    sis = smach_ros.IntrospectionServer('tiago_smach_server', sm_top, '/TIAGO_SMACH')
    sis.start()
    sm_top.execute()
    rospy.spin()
    sis.stop()

if __name__ == '__main__':
    main()
