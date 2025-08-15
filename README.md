**RRT* Path Planning with OpenCV Integration:**
RRT* (Rapidly-exploring Random Tree Star) path planning in Python with OpenCV-based start/goal detection.
The program processes a 2D map, detects red (start) and green (goal) markers, plans a collision-free route avoiding obstacles, and optimizes it using RRT* rewiring for near-optimality. Outputs include a rendered search tree and the final path overlay on the map.

**Features:**
Automated start & goal detection in HSV color space using OpenCV.
RRT* planner with rewiring for improved path cost (near-optimality).
Efficient collision checking along edges using Bresenham’s line algorithm.
Automatically snaps start/goal to nearest free pixel if placed on obstacles.
Visualizes the search tree and final path; saves output image.

**Collision Checking — Bresenham’s Line Algorithm:**
Edge collision checking uses an integer-based Bresenham line traversal to efficiently enumerate all pixels on the straight segment between two nodes. If any pixel along the line has the obstacle color (mine_col, typically 0), the edge is considered blocked.

**How it works:**
Detect start/goal in HSV (red/green).
Sample random nodes (with goal bias).
Find nearest node and steer towards sample (bounded by step_size).
Use Bresenham-based free_path to check collisions.
Choose parent among near nodes for minimum cost; add node.
Rewire neighbors if cheaper via the new node.
Terminate when a node reaches the goal collision-free.
Visualize tree + final path and save output.
