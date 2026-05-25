#!/usr/bin/env python3
import rospy
import numpy as np
import random
import os
from rospkg import RosPack     
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


class TurtleBotQTrain:
    
    def __init__(self):
        """Initialize the Q-learning training environment"""

        rospy.init_node('turtlebot3_qlearning_train')

        self.alpha = 0.5
        self.gamma = 0.95
        self.epsilon = 1.0
        self.epsilon_decay = 0.999
        self.min_epsilon = 0.01
        self.num_episodes = 5000
        self.max_steps = 5000
        
        rp = RosPack()
        package_path = rp.get_path('turtlebot3_qlearning')
        self.q_table_path = os.path.join(package_path, 'results', 'q_table.npy')
        self.q_table_history_path = os.path.join(package_path, 'results', 'q_table_history')
        self.obstacle_grid_path = os.path.join(package_path, 'results', 'obstacle_grid')
        
        # Actions: 0: North, 1: South, 2: East, 3: West, 4: Stop
        # North is the direction defined by the positive y axis, and East by the positive x axis
        self.actions = [0, 1, 2, 3, 4] 

        self.cell_size = 0.45
        self.goal_state_grid = (7, 16) # Goal in grid coordinates

        # These will be set by the map_callback
        self.grid_size = None
        self.Q_table = None
        self.Q_table_history = None
        self.obstacle_grid = None
        self.map_data = None
        self.map_resolution = None
        self.map_origin = None
        self.costmap_obstacle_threshold = 55

        self.grid_marker_pub = rospy.Publisher('/q_learning_grid', MarkerArray, queue_size=1, latch=True)

        map_msg = rospy.wait_for_message('/move_base/global_costmap/costmap', OccupancyGrid, timeout=20)
        self.map_callback(map_msg)

        self.publish_grid_markers()

    def map_callback(self, msg):
        """Processes the costmap to define the training grid."""

        full_map_data = np.array(msg.data).reshape((msg.info.height, msg.info.width))

        # Crop the map to the known area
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
        
        # Declare Q-table as an all-zero matrix with the size of the grid map
        self.Q_table = np.full((self.grid_size[0], self.grid_size[1], len(self.actions)), np.nan)
        self.Q_table_history = np.full((self.grid_size[0], self.grid_size[1], len(self.actions), self.num_episodes), np.nan)

        # Create the obstacle grid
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
        """Publish grid markers for RViz visualization"""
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

    def is_obstacle(self, state):
        """Checks if a given grid state is an obstacle."""

        gx, gy = state
        return self.obstacle_grid[gx, gy]
    
    def compute_reward(self, current_state, next_state):
        """Calculates the reward."""

        if self.is_obstacle(next_state):
            return -100
        elif next_state == self.goal_state_grid:
            return 200
        else:
            dist_curr = np.linalg.norm(np.array(current_state) - np.array(self.goal_state_grid))
            dist_next = np.linalg.norm(np.array(next_state) - np.array(self.goal_state_grid))
            return (dist_curr - dist_next) * 10

    def update_q(self, state, action, reward, next_state):
        """Updating the Q-table"""
        gx, gy = state
        n_gx, n_gy = next_state
        
        if np.isnan(self.Q_table[gx, gy, action]):
            self.Q_table[gx, gy, action] = 0.0
        
        if np.all(np.isnan(self.Q_table[n_gx, n_gy, :])):
            next_max = 0.0
        else:
            next_max = np.nanmax(self.Q_table[n_gx, n_gy, :])
        
        target = reward + self.gamma * next_max

        self.Q_table[gx, gy, action] += self.alpha * (target - self.Q_table[gx, gy, action])

    def get_next_simulated_state(self, state, action):
        """Simulates the next state based on an action, without robot movement."""

        gx, gy = state
        
        if action == 0: gy += 1       
        elif action == 1: gy -= 1     
        elif action == 2: gx += 1     
        elif action == 3: gx -= 1     

        return (gx, gy) 

    def choose_action(self, state):
        """Selects an action using epsilon-greedy strategy."""

        if random.uniform(0, 1) < self.epsilon:
            return random.choice(self.actions)
        else:
            gx, gy = state
            if np.all(np.isnan(self.Q_table[gx, gy, :])):
                self.Q_table[gx, gy, :] = 0.0
            return np.nanargmax(self.Q_table[gx, gy, :])

    def run_simulated_episode(self, episode):
        """Runs one full episode of simulated training."""

        # Start from a random state
        while True:
            state = (random.randint(0, self.grid_size[0] - 1),
                     random.randint(0, self.grid_size[1] - 1))
            if not self.is_obstacle(state): break
        
        for _ in range(self.max_steps):
            action = self.choose_action(state)
            
            if action == 4:
                next_state = state
            else:
                next_state = self.get_next_simulated_state(state, action)
            
            reward = self.compute_reward(state, next_state)
            self.update_q(state, action, reward, next_state)
            state = next_state
            
            # End episode if we hit a wall or reach the goal
            if self.is_obstacle(state) or state == self.goal_state_grid:
                break
        
        self.epsilon = max(self.min_epsilon, self.epsilon * self.epsilon_decay)
        self.Q_table_history[:, :, :, episode] = self.Q_table

    def train_offline(self):
        """Main training loop that runs multiple simulated episodes."""

        rospy.loginfo("Starting Q-learning training...")

        for ep in range(self.num_episodes):
            self.run_simulated_episode(ep)
        
        np.save(self.q_table_path, self.Q_table)
        np.save(self.q_table_history_path, self.Q_table_history)
        np.save(self.obstacle_grid_path, self.obstacle_grid)

        rospy.loginfo("Training finished.")

if __name__ == "__main__":
    try:
        agent = TurtleBotQTrain()
        agent.train_offline()
    except rospy.ROSInterruptException:
        pass
    