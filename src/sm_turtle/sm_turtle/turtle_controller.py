#!/usr/bin/env python3
import time
import rclpy
import yasmin
from yasmin import Blackboard, State, StateMachine, Concurrence
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from yasmin_ros import set_ros_loggers, PublisherState, MonitorState
from yasmin_viewer import YasminViewerPub
from yasmin_ros.basic_outcomes import SUCCEED
from yasmin_factory import YasminFactory
from ament_index_python import get_package_share_directory
import numpy as np
import os

class Points_Generator_State(State):
    def __init__(self) -> None:
        super().__init__(outcomes = ["went_wrong","generated" ])
    def execute(self, blackboard: Blackboard)-> str:
        POINTS_COUNT = 3
        BORDER_RESTRICTION = 11.4
        try:
            points = np.random.rand(POINTS_COUNT, 2) * BORDER_RESTRICTION
        except:
            yasmin.YASMIN_LOG_INFO(f"Some problem, probably, point count must be integer")
            return "went_wrong"
        blackboard["points_for_target"] = points
        yasmin.YASMIN_LOG_INFO(f"Points generated {points}")
        time.sleep(5)
        return "generated"
    
class Point_Changer_State(State):
    def __init__(self) -> None:
        super().__init__(outcomes = ["no_more_points","point_chosen" ])
    def execute(self, blackboard: Blackboard)-> str:
        points_for_target= blackboard["points_for_target"]
        if len(points_for_target) < 1:
            yasmin.YASMIN_LOG_INFO(f"There is no points")
            return "no_more_points"
        last_element = points_for_target[-1].copy()  
        blackboard["target_position"] =  last_element
        blackboard["points_for_target"] = points_for_target[:-1]
        yasmin.YASMIN_LOG_INFO(f"New target position: {last_element}, new points_massive: {points_for_target[:-1]}")
        time.sleep(5)
        return "point_chosen"


class Go_To_The_Point_State(PublisherState):

    def __init__(self) -> None:
        super().__init__(Twist, "/turtle1/cmd_vel", self.Go_to_the_Point )
# /turtlesim1


    def Go_to_the_Point(self, blackboard: Blackboard) -> Twist:
        SPEED  = 0.3

        yasmin.YASMIN_LOG_INFO(f"Going to the point...")
        try:
            target_point = blackboard["target_position"] 
            current_position = blackboard["current_position"]
        except:
            yasmin.YASMIN_LOG_INFO(f"There is no target point or current position in blackboard")
            return Twist()
        distance_vector = target_point - current_position 
        result = SPEED*(distance_vector)/np.linalg.norm(distance_vector) 

        result_twist = Twist()
        result_twist.linear.x  =result[0]
        result_twist.linear.y  =result[1]
        time.sleep(1)
        return result_twist
    


class Am_I_Achived_The_Point_State(MonitorState):
    def __init__(self) -> None:
            super().__init__(
                Pose, 
                "/turtle1/pose", 
# /turtlesim1
                ["point_achived", "keep_going","error"], 
                self.monitor_handler,
                msg_queue=10,
                timeout=5  
            )
    def monitor_handler(self, blackboard: Blackboard, msg: Pose) -> str:
        
        RADIUS = 0.3
        yasmin.YASMIN_LOG_INFO(f"Monitor is working... x: {msg.x}, y: {msg.y}")
        current_position=np.array([msg.x, msg.y])#массивчик в формате x и y
        blackboard["current_position"] = current_position  
        try:
            target_position = blackboard["target_position"]
        except:
            yasmin.YASMIN_LOG_INFO("Oops... there is no target position")
            return "error"
        distance = np.linalg.norm(current_position - target_position)
        if distance < RADIUS:
            yasmin.YASMIN_LOG_INFO("Point achived")
            return "point_achived"
        else: 
            yasmin.YASMIN_LOG_INFO(f"Point not achived, distance: {distance}")
            return "keep_going"

class Monitor_Energy_Expenses_State(MonitorState):
    def __init__(self) -> None:
            super().__init__(
                Twist, 
                "/turtle1/cmd_vel", 
                ["energy_updated","energy_check_error"], 
                self.monitor_handler,
                msg_queue=10,
                timeout=5  
            )
    def monitor_handler(self, blackboard: Blackboard, msg: Pose) -> str:
        MOTOR_ENERGY_SPENT_PROPORTION = 0.1
        PASSIVE_ENERGY_SPENT = 0.1
        yasmin.YASMIN_LOG_INFO(f"Enegry monitor is working...")
        motor_spents=MOTOR_ENERGY_SPENT_PROPORTION*np.linalg.norm(np.array([msg.linear.x,msg.linear.y]))#Траты от моторов т.е движения
        try:
            energy = blackboard["robot_energy"]
        except:
            yasmin.YASMIN_LOG_INFO("There is no robot_energy in the blackboard")
            return "energy_check_error"
        energy= energy - PASSIVE_ENERGY_SPENT - motor_spents 
        blackboard["robot_energy"] = energy if energy >0 else 0  
        energy_bordered = blackboard["robot_energy"]
        yasmin.YASMIN_LOG_INFO(f"Energy checked, value is: {energy_bordered}%")
        return "energy_updated"
 
class On_Energy_Behavior_Changer(State):
    def __init__(self) -> None:
        super().__init__(outcomes = ["Energy_is_enough","There_no_energy", "Energy_behavior_error" ])
    def execute(self, blackboard: Blackboard)-> str:
        ENERGY_THRESHOLD = 20
        try:
            energy = blackboard["robot_energy"]
        except:
            yasmin.YASMIN_LOG_INFO("Some problems with robot energy in the blackborad")
            return "Energy_behavior_error"
        if energy >= ENERGY_THRESHOLD:
            yasmin.YASMIN_LOG_INFO("Enough energy - lets go to the next point")
            return "Energy_is_enough"
        else:
            blackboard["target_position"] = np.array([5.7,5.7])
            yasmin.YASMIN_LOG_INFO("There is no energy, let's go the start point")
            return "There_no_energy"

class On_Charging_Point(State):
    def __init__(self) -> None:
        super().__init__(outcomes = ["Still_charged","Full_battery", "Energy_charging_error" ])

    def execute(self, blackboard: Blackboard)-> str:
        try:
            energy = blackboard["robot_energy"]  
        except:
            yasmin.YASMIN_LOG_INFO("Problem with chargin")
            return "Energy_charging_error"
        if energy +1 >=100:
            blackboard["robot_energy"] = 100
            yasmin.YASMIN_LOG_INFO("Battary is fully charged")
            return "Full_battery"
        else:
            blackboard["robot_energy"] = energy +1 
            yasmin.YASMIN_LOG_INFO(f"Robot charging {energy +1}%")
            time.sleep(0.2)
            return "Still_charged"





def main() -> None:
    rclpy.init()
    set_ros_loggers()
    blackboard = Blackboard()
    yasmin.YASMIN_LOG_INFO("Starting the state machine")
    # sm = StateMachine(outcomes=["EXIT"], handle_sigint=True)
    factory = YasminFactory()
    sm = factory.create_sm_from_file(
        os.path.join(
            get_package_share_directory("sm_turtle"), "state_machines_config", "example_factory.xml"
        )
    )

    YasminViewerPub(sm, "YASMIN_View")

    # concurrence_state = Concurrence(
    #     states={
    #         "GO_TO_THE_POINT_STATE": Go_To_The_Point_State(),
    #         "CHECK_TURTLE_POSITION_STATE": Am_I_Achived_The_Point_State(),
    #     },
    #     default_outcome="defaulted",
    #     outcome_map={
    #         "WORKING_outcome": {
    #             "CHECK_TURTLE_POSITION_STATE": "keep_going",
    #             "GO_TO_THE_POINT_STATE": SUCCEED,
    #         }, 
    #         "EXIT_outcome": {
    #             "CHECK_TURTLE_POSITION_STATE": "point_achived",
    #             "GO_TO_THE_POINT_STATE": SUCCEED,
    #         }, 
    #         "ERROR_EXIT_outcome": {
    #             "CHECK_TURTLE_POSITION_STATE": "error",
    #             "GO_TO_THE_POINT_STATE": SUCCEED,
    #         }, 
    #     }
    # )
    # sm.add_state(
    #     "POINTS_GENERATOR",
    #     Points_Generator_State(),
    #     transitions={
    #         "generated": "POINT_CHANGER",
    #         "went_wrong": "EXIT"
    #     },
    # )
    # sm.add_state(
    #     "POINT_CHANGER",
    #     Point_Changer_State(),
    #     transitions={
    #         "point_chosen": "CONCURRENCE",
    #         "no_more_points": "POINTS_GENERATOR"
    #     },
    # )
    # sm.add_state(
    #     "CONCURRENCE",
    #     concurrence_state,
    #     transitions={
    #         "WORKING_outcome": "CONCURRENCE",
    #         "EXIT_outcome": "POINT_CHANGER",
    #         "ERROR_EXIT_outcome": "EXIT",
    #     },
    # )

    try:
        outcome = sm(blackboard)
        yasmin.YASMIN_LOG_INFO(outcome)
    except Exception as e:
        yasmin.YASMIN_LOG_WARN(e)

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
