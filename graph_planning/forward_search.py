import numpy as np
import matplotlib.pyplot as plt
from math import sqrt
from collections import deque
import yaml

def get_neighbours(coords: tuple, bounds: tuple, node_dict: dict) -> list:
    
    """
    The 8 neighbours of node i,j are as follows:
    Appropriately check if each of the neighbour coordinates are within bounds
    and if they are then look up the associated id in the node_dict and create a tuple
    as (id, cost) and append to the list. Cost for diagonal nodes is sqrt(2) and for 
    horizontal/vertical nodes is 1

    i-1,j-1|i-1,j|i-1,j+1
    i,j-1  | i,j |i,j+1
    i+1,j-1|i+1,j|i+1,j+1    
    """
    i = coords[0]
    j = coords[1]
    neighbors = []

    directions = [(-1, -1), (-1, 0), (-1, 1),
                  ( 0, -1),          ( 0, 1),
                  ( 1, -1), ( 1, 0), ( 1, 1)]

    for direction in directions:
        row_offset = direction[0]
        col_offset = direction[1]
        neighbor_row = i + row_offset
        neighbor_col = j + col_offset

        if 0 <= neighbor_row < bounds[0] and 0 <= neighbor_col < bounds[1]:
            if (neighbor_row, neighbor_col) in node_dict:
                if abs(row_offset) + abs(col_offset) == 2:
                    cost = sqrt(2)
                else:
                    cost = 1
                neighbors.append((node_dict[(neighbor_row, neighbor_col)], cost))

    return neighbors


if __name__ == "__main__":

    map = np.load(f"grid.npy")

    map_dims = map.shape
    print(map)
    print(f"map dimensions: {map.shape}")    

    with open("params.yaml", "r") as f:
        params = yaml.safe_load(f)

    method = params["method"]
    start = params["start"]
    goal = params["goal"]

    print(f"method:{method}")
    print(f"start:{start}")
    print(f"goal:{goal}")

    node_dict = {}
    """
    Step 1: Creating a node look up table by id
        Create dict that assigns to each coordinate pair an unique id only if that coordinate pair is not an obstacle.
        You can check that by querying the map for the value at those coordinates
        The structure of your dict should be 
        {(i,j):n, (k,l):n,....} where i,j,k,l are the coordinates and n is any integer
    """
    total_rows = map.shape[0]
    total_cols = map.shape[1]
    node_counter = 0

    for row in range(total_rows):
        for col in range(total_cols):
            if map[row, col] == 0:
                node_dict[(row, col)] = node_counter
                node_counter += 1

    G = {}
    """
    Step 2: Create a Graph as an adjacency list (the actual data structure is a python dict (not a list))
        2.1 Iterate through the node dict
        2.2 For each node in the node dict get its neighbours as python list
        3.3 Add this node to your graph where the key is its id and the value is list with the following structure
            [parent, cost, visited, neighbour_list]. Initialize parent to None, cost to np.inf and visted to false
            example: 
            +---+---+
            | 0 | 1 |
            +---+---+
            | 2 | 3 |
            +---+---+
            G[0] = [None, np.inf, False, [(1, 1),(2, 1),(3, 1.414)]]
        3.4 Save your graph G as graph.yaml
    """
    for position, node_id in node_dict.items():
        neighbor_list = get_neighbours(position, map_dims, node_dict)
        G[node_id] = [None, float('inf'), False, neighbor_list]

    with open("graph.yaml", "w") as file:
        converted_graph = {}
        for node_id in G:
            neighbor_entries = []
            for neighbor in G[node_id][3]:
                neighbor_entries.append([int(neighbor[0]), float(neighbor[1])])
            converted_graph[int(node_id)] = [G[node_id][0], float(G[node_id][1]), G[node_id][2], neighbor_entries]
        yaml.safe_dump(converted_graph, file)

    final_path = []
    """
    Step 3: Implement the forward search
        3.1 Implement the general forward search algorithm.
        3.2 Load the graph.yaml file
        3.3 Use the python deque (imported for you) as the priority queue. 
            Depending on the method specifed in the yaml file (bfs/dfs) appropriately select how to 
            pop from the queue
        3.4 If a path is found add it to the final_path list and print the final path (in the correct order)

        Note: The start and goal are specified as coordinates but your Graphs has ids.
              So, make sure that you convert those to ids before implementing your algorithms
    """
    with open("graph.yaml", "r") as f:
        G = yaml.safe_load(f)

    G = {int(k): v for k, v in G.items()}

    start_id = node_dict[tuple(start)]
    goal_id = node_dict[tuple(goal)]

    if method == "bfs":
        container = deque()
        container.append(start_id)
    else:
        container = deque()
        container.append(start_id)

    G[start_id][1] = 0

    while True:
        if not container:
            break

        if method == "bfs":
            current_node = container.popleft()
        else:
            current_node = container.pop()

        G[current_node][2] = True

        if current_node == goal_id:
            break

        for neighbor_info in G[current_node][3]:
            neighbor_id = neighbor_info[0]
            travel_cost = neighbor_info[1]

            if not G[neighbor_id][2]:
                new_cost = G[current_node][1] + travel_cost
                if new_cost < G[neighbor_id][1]:
                    G[neighbor_id][0] = current_node
                    G[neighbor_id][1] = new_cost
                    container.append(neighbor_id)

    current = goal_id
    while current is not None:
        final_path.append(current)
        current = G[current][0]

    final_path.reverse()
    print("final path:", final_path)