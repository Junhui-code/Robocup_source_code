#!/usr/bin/env python3
import subprocess
import time

def main():
    command = [
        "rostopic", "pub", "/move_group/goal", "moveit_msgs/MoveGroupActionGoal",
        '{"header": {"seq": 0, "stamp": {"secs": 0, "nsecs": 0}, "frame_id": "base_link1"}, '
        '"goal_id": {"stamp": {"secs": 0, "nsecs": 0}, "id": ""}, '
        '"goal": {'
            '"request": {'
                '"group_name": "gluon_arm", '
                '"goal_constraints": ['
                    '{'
                        '"joint_constraints": ['
                            '{"joint_name": "axis_joint_1", "position": -1.58825, "tolerance_above": 0.01, "tolerance_below": 0.01, "weight": 1.0}, '
                            '{"joint_name": "axis_joint_2", "position": 1.43117, "tolerance_above": 0.01, "tolerance_below": 0.01, "weight": 1.0}, '
                            '{"joint_name": "axis_joint_3", "position": 2.19911, "tolerance_above": 0.01, "tolerance_below": 0.01, "weight": 1.0}, '
                            '{"joint_name": "axis_joint_4", "position": -0.0349066, "tolerance_above": 0.01, "tolerance_below": 0.01, "weight": 1.0}, '
                            '{"joint_name": "axis_joint_5", "position": 1.58825, "tolerance_above": 0.01, "tolerance_below": 0.01, "weight": 1.0}, '
                            '{"joint_name": "axis_joint_6", "position": 0.0349066, "tolerance_above": 0.01, "tolerance_below": 0.01, "weight": 1.0}'
                        ']'
                    '}'
                ']'
            '}, '
            '"planning_options": {'
                '"plan_only": false, '
                '"look_around": false, '
                '"look_around_attempts": 0, '
                '"max_safe_execution_cost": 0.0, '
                '"replan": false, '
                '"replan_attempts": 0, '
                '"replan_delay": 0.0'
            '}'
        '}}'
    ]

    # Execute the rostopic pub command
    subprocess.run(command, check=True)

     # Add a delay to allow the message to be processed (adjust as needed)
    # time.sleep(0.1)  # Example delay of 2 seconds

    # # Now kill the rostopic process gracefully
    # subprocess.run(["pkill", "-INT", "rostopic"])

if __name__ == "__main__":
    main()
