# Import any libraries required
import random


# The main path planning function. Additional functions, classes, 
# variables, libraries, etc. can be added to the file, but this
# function must always be defined with these arguments and must 
# return an array ('list') of coordinates (col,row).
#DO NOT EDIT THIS FUNCTION DECLARATION
def do_a_star(grid, start, end, display_message):
    #EDIT ANYTHING BELOW HERE
    
    # Get the size of the grid
    COL = len(grid)
    ROW = len(grid[0])

    display_message(f"Starting A* pathfinding from {start} to {end}")
    display_message(f"Grid size: {COL} x {ROW}")
    
    # Validate start and end positions
    if not is_valid_cell(start, COL, ROW, grid):
        display_message(f"ERROR: Start position {start} is invalid (outside grid or obstacle)")
        return []
    if not is_valid_cell(end, COL, ROW, grid):
        display_message(f"ERROR: End position {end} is invalid (outside grid or obstacle)")
        return []
    if start == end:
        display_message("WARNING: Start and end positions are the same")
        return [start]

    # Define possible movements: up, down, left, right
    DIRECTIONS = [
        (0, 1), 
        (1, 0), 
        (0, -1),
        (-1, 0)
    ]
    
    # nodes to be evaluated
    open_set = []
    # nodes have been expanded
    closed_set = {}
    # g(n): actual cost from start node s to node n
    g_score = {start: 0}
    # h(n): heuristic estimate of cost from n to goal
    # f(n) = g(n) + h(n)
    f_score = {start: heuristic(start, end)}
   
    # Initialize OPEN set with start node
    open_set.append([f_score[start], start[0], start[1]])
    # pointer structure for path reconstruction
    came_from = {}
    
    # Main A* loop
    while open_set:
        # Select node n from OPEN with smallest f(n)
        lowest_f_index = 0
        for i in range(1, len(open_set)):
            if open_set[i][0] < open_set[lowest_f_index][0]:
                lowest_f_index = i
        
        # Remove n from OPEN and add to CLOSED
        current_f, current_col, current_row = open_set.pop(lowest_f_index)
        current = (current_col, current_row)
        closed_set[current] = True
        
        # Goal test
        if current == end:
            display_message(f"Path cost: {g_score[current]}")
            path = reconstruct_path(came_from, current, start)
            break
        
        # expand node n
        current_g = g_score[current]
        for dx, dy in DIRECTIONS:
            # Calculate neighbor coordinates
            neighbor = (current[0] + dx, current[1] + dy)
            
            if not is_valid_cell(neighbor, COL, ROW, grid):
                continue
            if neighbor in closed_set:
                continue
            
            # Check if neighbor in OPEN
            neighbor_in_open = False
            neighbor_index = -1
            for i, node in enumerate(open_set):
                if (node[1], node[2]) == neighbor:
                    neighbor_in_open = True
                    neighbor_index = i
                    break
            
            # Compare whether it is a better path
            tentative_g = current_g + 1
            if neighbor not in g_score or tentative_g < g_score[neighbor]:
                # Update path, costs
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f_score[neighbor] = tentative_g + heuristic(neighbor, end)
                
                # Add or update in OPEN
                if neighbor_in_open:
                    open_set[neighbor_index][0] = f_score[neighbor]
                else:
                    open_set.append([f_score[neighbor], neighbor[0], neighbor[1]])
    
    if not path:
        display_message("ERROR: No path found")
    # Send the path points back to the gui to be displayed
    #FUNCTION MUST ALWAYS RETURN A LIST OF (col,row) COORDINATES
    return path


def heuristic(cell, goal):
    """
    Caculate Euclidean distance
    """
    dx_squared = (cell[0] - goal[0]) ** 2
    dy_squared = (cell[1] - goal[1]) ** 2

    return (dx_squared + dy_squared) ** 0.5


def is_valid_cell(cell, cols, rows, grid):
    """
    Check if a cell is valid for pathfinding.
    
    A cell is valid if:
    1. Within grid boundaries
    2. Not an obstacle (grid value == 1)
    """
    col, row = cell
    # Check boundaries
    if col < 0 or col >= cols or row < 0 or row >= rows:
        return False
    # Check if obstacle (grid[col][row] == 0)
    if grid[col][row] == 0:
        return False
    
    return True

def reconstruct_path(came_from, current, start):
    """
    Reconstruct the optimal path from start to goal.
    
    As described in Section I-C (Hart et al., 1968):
    "chain back from t to s through the pointers"
    
    Args:
        came_from: pointer structure mapping each node to its predecessor
        current: goal node t
        start: start node s
    
    Returns:
        Ordered list of coordinates from start to goal
    """
    path = []
    
    # Chain back from goal to start
    while current != start:
        path.append(current)
        current = came_from[current]

    path.append(start)
    path.reverse()

    return path

#end of file