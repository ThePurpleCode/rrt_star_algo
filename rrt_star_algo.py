import cv2
import numpy as np
import random
import math
import os

class Node:
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.cost = 0.0
        self.parent = None

def distance(node1, node2):
    return math.hypot(node1.x - node2.x, node1.y - node2.y)

def steer(from_node, to_node, step_size):
    dist = distance(from_node, to_node)
    if dist < step_size:
        return to_node
    theta = math.atan2(to_node.y - from_node.y, to_node.x - from_node.x)
    return Node(int(from_node.x + step_size * math.cos(theta)),
               int(from_node.y + step_size * math.sin(theta)))

def free_path(img, start, end, mine_col=0):
    x1, y1 = int(start.x), int(start.y)
    x2, y2 = int(end.x), int(end.y)
    
    h, w = img.shape[:2]
    if not (0 <= x1 < w and 0 <= y1 < h and 0 <= x2 < w and 0 <= y2 < h):
        return False
    
    dx = abs(x2 - x1)
    dy = -abs(y2 - y1)
    if x1<x2:
        sx = 1
    else:
        sx = -1

    if y1<y2:
        sy = 1
    else:
        sy = -1    
         
    err = dx + dy
    
    while True:
        if img[y1, x1] == mine_col:
            return False
        if x1 == x2 and y1 == y2:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x1 += sx
        if e2 <= dx:
            err += dx
            y1 += sy
    return True

def rrt_star(img, start, goal, max_iter=5000, step_size=20, radius=50):
    nodes = [start]
    height, width = img.shape[:2]
    
    for i in range(max_iter):
        if random.random() < 0.1:
            rand_node = Node(goal.x, goal.y)
        else:
            rand_node = Node(random.randint(0, width-1), random.randint(0, height-1))
            
        nearest_node = min(nodes, key=lambda node: distance(node, rand_node))
        new_node = steer(nearest_node, rand_node, step_size)
        
        if 0 <= new_node.x < width and 0 <= new_node.y < height:
            if free_path(img, nearest_node, new_node):
                near_nodes = [n for n in nodes if distance(n, new_node) <= radius]
                min_cost_node = nearest_node
                min_cost = nearest_node.cost + distance(nearest_node, new_node)
                
                for node in near_nodes:
                    if node.cost + distance(node, new_node) < min_cost:
                        if free_path(img, node, new_node):
                            min_cost = node.cost + distance(node, new_node)
                            min_cost_node = node
                
                new_node.parent = min_cost_node
                new_node.cost = min_cost
                nodes.append(new_node)
                
                for node in near_nodes:
                    if new_node.cost + distance(new_node, node) < node.cost:
                        if free_path(img, new_node, node):
                            node.parent = new_node
                            node.cost = new_node.cost + distance(new_node, node)

                if distance(new_node, goal) < step_size:
                    if free_path(img, new_node, goal):
                        goal.parent = new_node
                        goal.cost = new_node.cost + distance(new_node, goal)
                        return goal, nodes
        

def detect_dots(img_color):
    hsv = cv2.cvtColor(img_color, cv2.COLOR_BGR2HSV) 
    
    lower_red1 = np.array([0, 100, 100])
    upper_red1 = np.array([10, 255, 255])
    mask_red1 = cv2.inRange(hsv, lower_red1, upper_red1)
    
    lower_red2 = np.array([170, 100, 100])
    upper_red2 = np.array([180, 255, 255])
    mask_red2 = cv2.inRange(hsv, lower_red2, upper_red2)
    
    mask_red = cv2.bitwise_or(mask_red1, mask_red2)

    lower_green = np.array([35, 100, 100])
    upper_green = np.array([85, 255, 255])
    mask_green = cv2.inRange(hsv, lower_green, upper_green)
    
    y_red, x_red = np.where(mask_red > 0)
    y_green, x_green = np.where(mask_green > 0)
    
    if len(x_red) > 0 and len(y_red) > 0:
        start_x, start_y = int(np.mean(x_red)), int(np.mean(y_red))

    if len(x_green) > 0 and len(y_green) > 0:
        goal_x, goal_y = int(np.mean(x_green)), int(np.mean(y_green))   

    debug_img = img_color.copy()
    cv2.circle(debug_img, (start_x, start_y), 10, (0, 0, 255), 2)
    cv2.circle(debug_img, (goal_x, goal_y), 10, (0, 255, 0), 2)
    cv2.waitKey(500)
    
    return start_x, start_y, goal_x, goal_y

def nearest_free(img, x, y):
    h, w = img.shape[:2]
    max_dist = 50  
    
    if 0 <= x < w and 0 <= y < h and img[y, x] != 0:
        return x, y
    
    for d in range(1, max_dist):
        for dx in range(-d, d+1):
            for dy in range(-d, d+1):
                if abs(dx) + abs(dy) == d:  
                    nx, ny = x + dx, y + dy
                    if 0 <= nx < w and 0 <= ny < h and img[ny, nx] != 0:
                        return nx, ny
    
    print("Warning: Could not find free space near the point!")
    return min(x, w-1), min(y, h-1)

def draw_path(img, path_node, start, goal):
    vis_img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    
    for node in path_node[1]:
        if node.parent:
            cv2.line(vis_img, (int(node.x), int(node.y)), 
                    (int(node.parent.x), int(node.parent.y)), 
                    (200, 200, 200), 1)
    
    path = []
    current = path_node[0]
    while current:
        path.append((int(current.x), int(current.y)))
        current = current.parent
    
    for i in range(1, len(path)):
        cv2.line(vis_img, path[i-1], path[i], (0, 0, 255), 2) 
    
    cv2.circle(vis_img, (start.x, start.y), 5, (0, 0, 255), -1)  
    cv2.circle(vis_img, (goal.x, goal.y), 5, (0, 255, 0), -1)    
    
    cv2.imshow("RRT* Path", vis_img)
    cv2.waitKey(0)
    cv2.destroyAllWindows()
    
    return vis_img

if __name__ == "__main__":
    map_path = r"path of image"  
    
    if not os.path.exists(map_path):
        print(f"Error: File not found at {map_path}")
        exit()
    
    img_color = cv2.imread(map_path)
    if img_color is None:
        print(f"Error: Could not open or read image: {map_path}")
        exit()
    
    img_gray = cv2.imread(map_path, 0)

    start_x, start_y, goal_x, goal_y = detect_dots(img_color)

    gray_h, gray_w = img_gray.shape[:2]
    if start_x < 0 or start_x >= gray_w or start_y < 0 or start_y >= gray_h or img_gray[start_y, start_x] == 0:
        print("Warning: Start point is on obstacle or out of bounds!")
        start_x, start_y = nearest_free(img_gray, start_x, start_y)
        print(f"Adjusted start to: ({start_x}, {start_y})")
    
    if goal_x < 0 or goal_x >= gray_w or goal_y < 0 or goal_y >= gray_h or img_gray[goal_y, goal_x] == 0:
        print("Warning: Goal point is on obstacle or out of bounds!")
        goal_x, goal_y = nearest_free(img_gray, goal_x, goal_y)
        print(f"Adjusted goal to: ({goal_x}, {goal_y})")

    start = Node(start_x, start_y)
    goal = Node(goal_x, goal_y)

    final_node, nodes = rrt_star(img_gray, start, goal)

    result = draw_path(img_gray, (final_node, nodes), start, goal)

    result_path = "rrt_star_result.png"
    cv2.imwrite(result_path, result)
    print(f"Path planning result saved to: {result_path}")
