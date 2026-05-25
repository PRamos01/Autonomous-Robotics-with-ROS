import matplotlib.pyplot as plt
import seaborn as sns
import numpy as np
import os
from rospkg import RosPack


def main():
        
    rp = RosPack()
    package_path = rp.get_path('turtlebot3_qlearning')
    q_table_path = os.path.join(package_path, 'results', 'q_table_history.npy')
    obstacle_grid_path = os.path.join(package_path, 'results', 'obstacle_grid.npy')
    Q_table_history = np.load(q_table_path)
    obstacle_grid = np.load(obstacle_grid_path)

    # We will do this for a certain episode
    grid_size_x, grid_size_y, _, num_episodes = Q_table_history.shape

    final_episode_to_consider = 500


    valid_q_table = Q_table_history[:, :,:, final_episode_to_consider-1]
    max_q_values = np.empty((grid_size_x, grid_size_y))

    for x in range(grid_size_x):
        for y in range(grid_size_y):
            if not obstacle_grid[x,y]:
                max_q_values[x,y] = np.nanmax(valid_q_table[x, y,:])
            else :
                max_q_values[x, y] = np.nanmax(valid_q_table[x, y,:])
    
    
    # Actions: 0: North, 1: South, 2: East, 3: West, 4: Stop
    # North is the direction defined by the positive y axis, and East by the positive x axis
    action_symbols = ['>', '<', 'v', '^', 'S']
    
    text = np.empty((grid_size_x, grid_size_y), dtype=object)
    for x in range(grid_size_x):
        for y in range(grid_size_y):
            if (x, y) == (7, 16):
                text[x, y] = 'G'
            elif obstacle_grid[x, y]:
                text[x,y] = ''
            else:
                if np.all(np.isnan(valid_q_table[x, y, :])):
                    text[x, y] = ''  # unvisited
                else:
                    best_action = int(np.nanargmax(valid_q_table[x, y, :]))
                    text[x, y] = action_symbols[best_action]
            

    text = np.where(text == None, '', text)
    print(text)
    sns.heatmap(max_q_values, annot=text, fmt='', cmap="RdYlGn")
    plt.show()

if __name__ == "__main__":
    main()
