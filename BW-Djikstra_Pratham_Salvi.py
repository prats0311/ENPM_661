import numpy as np
import cv2
import heapq
import time
from collections import deque


W = 180
H = 50 
CLEARANCE = 2 # clearance


def obstacles(x, y):
    # Map Boundaries (180x50) with 2mm clearance 
    if x < CLEARANCE or x > (180 - CLEARANCE) or y < CLEARANCE or y > (50 - CLEARANCE):
        return True

    # Digit '1' (Vertical Bar)
    if (20 - CLEARANCE <= x <= 25 + CLEARANCE) and (10 - CLEARANCE <= y <= 40 + CLEARANCE):
        return True

    # Digit '6' (Box with a hole)
    # Outer boundary
    if (40 - CLEARANCE <= x <= 60 + CLEARANCE) and (10 - CLEARANCE <= y <= 40 + CLEARANCE):
        # Subtract the "holes" to make it a '6'
        # Upper right notch
        if not ((45 <= x <= 60) and (25 <= y <= 35)):
            # Inner hole of the 6
            if not ((45 <= x <= 55) and (15 <= y <= 20)):
                return True

    # Digit '2' (S-shape bars)
    # Top, Middle, Bottom horizontal bars + Vertical connectors
    if (75 - CLEARANCE <= x <= 95 + CLEARANCE):
        if (35 - CLEARANCE <= y <= 40 + CLEARANCE): return True # Top
        if (23 - CLEARANCE <= y <= 28 + CLEARANCE): return True # Mid
        if (10 - CLEARANCE <= y <= 15 + CLEARANCE): return True # Bottom
        if (90 - CLEARANCE <= x <= 95 + CLEARANCE) and (25 <= y <= 40): return True # Right connect
        if (75 - CLEARANCE <= x <= 80 + CLEARANCE) and (10 <= y <= 25): return True # Left connect

    # Digit '4' (The chair shape)
    if (110 - CLEARANCE <= x <= 130 + CLEARANCE):
        if (20 - CLEARANCE <= y <= 25 + CLEARANCE): return True # Horizontal bar
        if (120 - CLEARANCE <= x <= 125 + CLEARANCE) and (10 - CLEARANCE <= y <= 40 + CLEARANCE): return True # Vertical main
        if (110 - CLEARANCE <= x <= 115 + CLEARANCE) and (25 - CLEARANCE <= y <= 40 + CLEARANCE): return True # Vertical support
        
    return False


def get_actions(current_node, is_dijkstra=True):
    x, y = current_node
    # (dx, dy, cost)
    actions = [
        (0, 1, 1.0),    # Up
        (0, -1, 1.0),   # Down
        (1, 0, 1.0),    # Right
        (-1, 0, 1.0),   # Left
        (1, 1, 1.4 if is_dijkstra else 1.0),   # Up-Right
        (-1, 1, 1.4 if is_dijkstra else 1.0),  # Up-Left
        (1, -1, 1.4 if is_dijkstra else 1.0),  # Down-Right
        (-1, -1, 1.4 if is_dijkstra else 1.0)  # Down-Left
    ]
    
    valid_neighbors = []
    for dx, dy, cost in actions:
        nx , ny = (x + dx, y + dy)
        
        valid_neighbors.append(((nx , ny), cost))
        
    return valid_neighbors


# BW dijkstra

def backward_dijkstra(start_node, goal_node):
    # OpenList as a priority queue for Dijkstra 
    open_list = []
    # heapq stores (priority/cost, current_node)
    heapq.heappush(open_list, (0, goal_node)) 
    
    visited = {} # Stores {node: parent} 
    cost_to_come = {goal_node: 0} 
    exploration_order = []

    start_time = time.time()

    while open_list:
        current_cost, current_node = heapq.heappop(open_list)
        exploration_order.append(current_node)

        # Check if we reached the initial node (Backward search)
        if current_node == start_node:
            print(f"Path Found! Runtime: {time.time() - start_time:.4f}s")
            return backtrack(visited, start_node, goal_node), exploration_order

        for neighbor, step_cost in get_actions(current_node):
            new_cost = current_cost + step_cost
            if neighbor not in cost_to_come or new_cost < cost_to_come[neighbor]:
                cost_to_come[neighbor] = new_cost
                visited[neighbor] = current_node
                heapq.heappush(open_list, (new_cost, neighbor))
                
    return None, exploration_order

def backtrack(visited, start, goal):
    # Start to Goal path reconstruction 
    path = []
    curr = start
    while curr != goal:
        path.append(curr)
        curr = visited[curr]
    path.append(goal)
    return path
    


def visualize(canvas, exploration, path):
    
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    
    out = cv2.VideoWriter('animation.mp4', fourcc, 60.0, (180, 50)) 
    
    # 1. Animate Exploration 
    for node in exploration:
        # Flip Y for OpenCV: H - 1 - y
    
        row_idx = H - 1 - node[1]
        col_idx = node[0]

        # Add a check or use np.clip to stay within [0, 49] and [0, 179]
        row_idx = max(0, min(H - 1, row_idx))
        col_idx = max(0, min(W - 1, col_idx))

        canvas[row_idx, col_idx] = [0, 255, 0]
        cv2.imshow("Pathfinding Animation", canvas)
        out.write(canvas)
        if cv2.waitKey(1) & 0xFF == ord('q'): 
            break
        
    # 2. Animate Optimal Path 
    for node in path:
        canvas[50 - 1 - node[1], node[0]] = [0, 0, 255] # Red for optimal path
        cv2.imshow("Pathfinding Animation", canvas)
        out.write(canvas)
        cv2.waitKey(10) # Slow down slightly to show the path clearly
    
    print("Animation saved as animation_BFS.mp4")
    out.release()
    cv2.waitKey(0) # Keep window open until a key is pressed
    cv2.destroyAllWindows()
    
def main():
   
    # sx = 5  # used for video
    # sy = 25
    # gx = 170
    # gy = 45
    
    sx = int(input("Enter Start sX: "))
    sy = int(input("Enter Start sY: "))
    gx = int(input("Enter Goal gX: "))
    gy = int(input("Enter Goal gY: "))
    
    start = (sx, sy)
    goal = (gx, gy)

    # 2. Check feasibility 
    if obstacles(sx, sy) or obstacles(gx, gy):
        print("Invalid coordinates! Nodes are in obstacle space or out of bounds.")
        return

    # 3. Run the Algorithm (BFS or Dijkstra)
    path, exploration = backward_dijkstra(start, goal) # Change to backward_dijkstra for the other file
    
    if path is None:
        print("No solution found.")
        return

    # 4. Visualization 
    # Initialize canvas with height=50 and width=180 
    canvas = np.zeros((H, W, 3), dtype=np.uint8)
    
    for y in range(H):
        for x in range(W):
            if obstacles(x, y):
                # Using OpenCV coordinate system (flip y) 
                canvas[H - 1 - y, x] = [255, 0, 0] # Blue obstacles

    # Now call a function to handle the animation and video saving
    visualize(canvas, exploration, path)
    
    
if __name__ == "__main__":
    main()