#!/usr/bin/env python3
import rospy
import numpy as np
import os
from rospkg import RosPack  
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped, Point
from tf.transformations import euler_from_quaternion
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray



class TurtleBotQExecute:
    
    def __init__(self):
        """Initialize the Q-learning policy executor"""

        rospy.init_node('turtlebot3_qlearning_execute')


        self.actions = [0, 1, 2, 3, 4] 
        self.cell_size = 0.45           
        self.max_steps = 500
        

        rp = RosPack()
        package_path = rp.get_path('turtlebot3_qlearning')
        self.q_table_path = os.path.join(package_path, 'results', 'q_table.npy')


        self.grid_size = None
        self.Q_table = None
        self.goal_state_grid = (7, 16)
        self.obstacle_grid = None
        self.map_data = None
        self.map_resolution = None
        self.map_origin = None
        self.costmap_obstacle_threshold = 55


        self.current_position = None
        self.yaw = 0.0
        self.yaw_dict = {
            0: np.pi / 2,
            1: -np.pi / 2, 
            2: 0,      
            3: np.pi,   
        }
        self.delta_dict = {
            0: (0, 1),
            1: (0, -1),
            2: (1, 0),
            3: (-1, 0),
            4: (0, 0)
        }
        self.linear_speed = 0.15
        self.angular_speed = 0.25


        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self.pose_callback)
        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.grid_marker_pub = rospy.Publisher('/q_learning_grid', MarkerArray, queue_size=1, latch=True)



        map_msg = rospy.wait_for_message('/move_base/global_costmap/costmap', OccupancyGrid, timeout=20)
        self.map_callback(map_msg)

        self.Q_table = np.load(self.q_table_path)
        rospy.loginfo(f"Loaded Q-table from {self.q_table_path}")

        self.publish_grid_markers()

    def map_callback(self, msg):
        """Processes the costmap to define the training grid."""

        full_map_data = np.array(msg.data).reshape((msg.info.height, msg.info.width))

  
        known_cells = np.where(full_map_data != -1)
        min_y, max_y = np.min(known_cells[0]), np.max(known_cells[0])
        min_x, max_x = np.min(known_cells[1]), np.max(known_cells[1])
        rospy.loginfo(f"Loading the know cells, the values for min y, max y and x are {min_y}, {max_y}, {min_x}, {max_x} ")
        
        self.map_data = full_map_data[min_y:max_y+1, min_x:max_x+1]
        
        original_origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        self.map_resolution = msg.info.resolution
        
        self.map_origin = (
            original_origin[0] + min_x * self.map_resolution,
            original_origin[1] + min_y * self.map_resolution
        )
        
        cropped_height_m = self.map_data.shape[0] * self.map_resolution
        cropped_width_m = self.map_data.shape[1] * self.map_resolution
        grid_width = round(cropped_width_m / self.cell_size)
        grid_height = round(cropped_height_m / self.cell_size)
        self.grid_size = (grid_width, grid_height)
        

        self.Q_table = np.zeros((self.grid_size[0], self.grid_size[1], len(self.actions)))
        

        self.create_obstacle_grid()

    def grid_to_world(self, grid_cell):
        """Converts a grid cell coordinate (gx, gy) to world coordinates (wx, wy)."""

        gx, gy = grid_cell
        wx = self.map_origin[0] + (gx + 0.5) * self.cell_size
        wy = self.map_origin[1] + (gy + 0.5) * self.cell_size
        return (wx, wy)

    def create_obstacle_grid(self):
        """Creates a boolean grid of obstacles based on the costmap."""

        self.obstacle_grid = np.zeros(self.grid_size, dtype=bool)

        for gx in range(self.grid_size[0]):
            for gy in range(self.grid_size[1]):
                wx, wy = self.grid_to_world((gx, gy))
                relative_x = wx - self.map_origin[0]
                relative_y = wy - self.map_origin[1]
                map_x = int(relative_x / self.map_resolution)
                map_y = int(relative_y / self.map_resolution)
                cost = self.map_data[map_y, map_x]
                if cost > self.costmap_obstacle_threshold or cost == -1:
                    self.obstacle_grid[gx, gy] = True

    def publish_grid_markers(self):
        cell_marker = Marker(type=Marker.CUBE_LIST, action=Marker.ADD)
        cell_marker.header.frame_id = "map"
        cell_marker.scale.x = self.cell_size
        cell_marker.scale.y = self.cell_size
        cell_marker.scale.z = 0.01

        red = ColorRGBA(r=1, g=0, b=0, a=0.1)
        green = ColorRGBA(r=0, g=1, b=0, a=0.1)
        blue = ColorRGBA(r=0, g=0, b=1, a=0.1)

        for r in range(self.grid_size[0]):
            for c in range(self.grid_size[1]):
                wx, wy = self.grid_to_world((r, c))
            
                cell_marker.points.append(Point(x=wx, y=wy, z=0))
                
                if self.obstacle_grid[r, c]:
                    cell_marker.colors.append(red)
                elif (r, c) == self.goal_state_grid:
                    cell_marker.colors.append(blue)
                else:
                    cell_marker.colors.append(green)

        marker_array = MarkerArray()
        marker_array.markers.append(cell_marker)
        self.grid_marker_pub.publish(marker_array)

    def pose_callback(self, msg):
        """Updates the robot's current position and orientation from AMCL."""

        self.current_position = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        (_, _, self.yaw) = euler_from_quaternion([q.x, q.y, q.z, q.w])

    def world_to_grid(self):
        """Converts the robot's world pose to a grid state."""

        wx, wy = self.current_position
        relative_x = wx - self.map_origin[0]
        relative_y = wy - self.map_origin[1]
        gx = int(relative_x / self.cell_size)
        gy = int(relative_y / self.cell_size)
        
        return (gx, gy)

    def is_obstacle(self, state):
        """Checks if a given grid state is an obstacle."""
        
        gx, gy = state
        return self.obstacle_grid[gx, gy]

    def choose_action(self, state):
        """Selects the best action from the Q-table"""

        gx, gy = state
        return np.argmax(self.Q_table[gx, gy, :])

    def turn_angle(self, angle, target_yaw):
        """Turns the robot by a given angle"""

        direction = 1.0 if angle >= 0 else -1.0
        duration = abs(angle) / self.angular_speed
        cmd = Twist()
        cmd.angular.z = direction * self.angular_speed

        rate = rospy.Rate(100)
        start_time = rospy.Time.now().to_sec()
        while not rospy.is_shutdown():
            elapsed = rospy.Time.now().to_sec() - start_time
            if elapsed >= duration and abs(target_yaw)-np.radians(10) <= abs(self.yaw) <= abs(target_yaw)+np.radians(10):
                self.stop()
                break
            self.cmd_pub.publish(cmd)
            rate.sleep()
    
    def move_to_next_cell(self, current_state, action):
        """
        Moves the robot to the center of the target grid cell.
        """

        if action == 4:
            self.stop()
            return current_state
        
        delta = self.delta_dict.get(action)
        target_state = (current_state[0] + delta[0], current_state[1] + delta[1])
        target_wx, target_wy = self.grid_to_world(target_state)
        
        target_yaw = self.yaw_dict[action]
        diff_angle = ((target_yaw - self.yaw + np.pi) % (2*np.pi)) - np.pi 
        self.turn_angle(diff_angle, target_yaw)

        distance_tolerance = 0.15

        cmd = Twist()
        rate = rospy.Rate(100)

        while not rospy.is_shutdown():
                        
            current_wx, current_wy = self.current_position

            distance = np.sqrt((target_wx - current_wx)**2 + (target_wy - current_wy)**2)
            
            if distance <= distance_tolerance:
                self.stop()
                rospy.loginfo(f"Arrived at center of {target_state}.")
                return target_state

            target_yaw = np.arctan2(target_wy - current_wy, target_wx - current_wx)
            error_yaw = ((target_yaw - self.yaw + np.pi) % (2*np.pi)) - np.pi   

            if abs(np.degrees(error_yaw)) >= 15:
                self.turn_angle(error_yaw, target_yaw)
            
            cmd = Twist()
            cmd.linear.x = self.linear_speed
            self.cmd_pub.publish(cmd)

            rate.sleep()

        self.stop()
        return current_state

    def stop(self): 
        """Stops the robot."""
        self.cmd_pub.publish(Twist())
    
    def execute_policy(self):

        rospy.loginfo("\nExecuting Best Policy")

        input("Please move the robot to the desired initial location and press Enter to execute the policy\n")
        
        state = self.world_to_grid()

        rospy.loginfo(f"Starting policy execution from: {state}")

        if self.is_obstacle(state):
            rospy.logerr(f"Cannot start from an obstacle state {state}.")
            return
        if state == self.goal_state_grid:
            rospy.loginfo("Already at the goal! Nothing to do.")
            return
        
        for _ in range(self.max_steps):

            action = self.choose_action(state)

            new_state = self.move_to_next_cell(state, action)
            
            state = new_state
            
            if self.is_obstacle(state):
                rospy.logerr(f"Policy led into an obstacle at {state}. Execution failed.")
                break
            if state == self.goal_state_grid:
                rospy.loginfo(f"Policy reached goal.")
                break

if __name__ == "__main__":
    
    try:
        agent = TurtleBotQExecute()
        rospy.sleep(0.5)
        agent.execute_policy()
    except rospy.ROSInterruptException:
        pass
    