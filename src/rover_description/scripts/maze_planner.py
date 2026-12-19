#!/usr/bin/env python3
"""Maze planner: Monkey 1's first "brain". Lesson 2: occupancy grid + A*.

  maze (walls)  -->  [occupancy grid]  -->  [inflate by robot size]  -->  [A* search]  -->  path
                       /map (RViz)            grey zone in RViz          orange dots      red line

Publishes (all in frame "map", so RViz needs no Gazebo):
  /map       nav_msgs/OccupancyGrid  the maze as cells: 0 free, 60 too close to a wall, 100 wall
  /plan      nav_msgs/Path           the route A* found
  /explored  visualization_msgs/Marker  every cell A* had to look at
Listens:
  /goal_pose     RViz "2D Goal Pose" button   -> plan to the clicked spot
  /initialpose   RViz "2D Pose Estimate"      -> move the start
"""
import heapq
import math
import time

# ===== YOUR DESIGN DECISIONS (Lesson 2) =====
# 1. Grid size: metres per cell. The maze squares are 0.8 m, so pick one that divides 0.8: 0.05, 0.1, 0.2 or 0.4
RESOLUTION = 0.1          # 0.8 m corridor, 0.32 keep-out each side -> 0.16 m free strip; 0.1 cells fit, 0.2 don't
# 2. Robot size: radius of the circle Monkey 1 sweeps when it spins on the spot (around the wheel axle)
ROBOT_RADIUS = 0.27       # front body corner from the axle: sqrt(0.22^2 + 0.15^2) = 0.266
SAFETY_MARGIN = 0.05      # 5 cm extra gap
# 3. How may the robot step from cell to cell? 4 directions (False) or 8 with diagonals (True)
ALLOW_DIAGONAL = True     # 8 directions: shorter, smoother paths
DIAGONAL_COST = 1.414     # diagonal of a 1x1 cell = sqrt(2)


def heuristic(cell, goal):
    """A*'s guess of the remaining cost from `cell` to `goal`, counted in cells.

    cell and goal are (column, row) pairs, e.g. cell = (3, 7).
    Rule: the guess must never be MORE than the true remaining cost.
    """
    return math.hypot(cell[0] - goal[0], cell[1] - goal[1])   # straight-line distance (Pythagoras)


# ===== The maze (same text as make_maze.py) =====
MAZE = """\
###########
#S..#.....#
###.#.###.#
#...#...#.#
#.#####.#.#
#.#.....#.#
#.#.#####.#
#...#...#.#
#.###.#.#.#
#.....#..B#
###########""".splitlines()
SQUARE = 0.8                        # metres per maze square
ORIGIN_X, ORIGIN_Y = -1.2, -7.6     # world position of the maze's bottom-left corner
SIZE = len(MAZE) * SQUARE           # 8.8 m each way
START_XY = (0.0, 0.0)               # where the robot spawns (S)
BANANA_XY = (6.4, -6.4)             # where the banana is (B)

FREE, INFLATED, WALL = 0, 60, 100


def is_wall_square(r, c):
    return not (0 <= r < len(MAZE) and 0 <= c < len(MAZE[0])) or MAZE[r][c] == '#'


def distance_to_walls(x, y):
    """Distance (m) from point x,y to the nearest wall surface. 0 if inside a wall."""
    c = math.floor((x - ORIGIN_X) / SQUARE)
    r = math.floor((ORIGIN_Y + SIZE - y) / SQUARE)
    if is_wall_square(r, c):
        return 0.0
    best = SQUARE
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            if is_wall_square(r + dr, c + dc):
                x0 = ORIGIN_X + (c + dc) * SQUARE            # wall square's left edge
                y1 = ORIGIN_Y + SIZE - (r + dr) * SQUARE     # wall square's top edge
                dx = max(x0 - x, 0.0, x - (x0 + SQUARE))
                dy = max((y1 - SQUARE) - y, 0.0, y - y1)
                best = min(best, math.hypot(dx, dy))
    return best


def build_grid():
    """Chop the maze into cells. grid[row][col], row 0 at the BOTTOM (ROS convention)."""
    n = round(SIZE / RESOLUTION)
    keep_out = ROBOT_RADIUS + SAFETY_MARGIN
    grid = []
    for row in range(n):
        line = []
        for col in range(n):
            x, y = cell_to_xy((col, row))
            d = distance_to_walls(x, y)
            line.append(WALL if d == 0.0 else INFLATED if d < keep_out else FREE)
        grid.append(line)
    return grid


def xy_to_cell(x, y):
    return (math.floor((x - ORIGIN_X) / RESOLUTION), math.floor((y - ORIGIN_Y) / RESOLUTION))


def cell_to_xy(cell):
    return (ORIGIN_X + (cell[0] + 0.5) * RESOLUTION, ORIGIN_Y + (cell[1] + 0.5) * RESOLUTION)


def neighbours(cell):
    """The cells one step away, with what that step costs."""
    col, row = cell
    steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)]
    if ALLOW_DIAGONAL:
        steps += [(1, 1, DIAGONAL_COST), (1, -1, DIAGONAL_COST),
                  (-1, 1, DIAGONAL_COST), (-1, -1, DIAGONAL_COST)]
    for dc, dr, cost in steps:
        yield (col + dc, row + dr), cost


def a_star(grid, start, goal):
    """Returns (path as a list of cells or None, set of explored cells)."""
    n = len(grid)
    free = lambda c: 0 <= c[0] < n and 0 <= c[1] < n and grid[c[1]][c[0]] == FREE
    if not free(start) or not free(goal):
        return None, set()
    g = {start: 0.0}                  # best known cost from start to each cell
    came_from = {}                    # breadcrumb: which cell we reached it from
    todo = [(heuristic(start, goal), start)]   # cells to look at, cheapest f = g + h first
    explored = set()
    while todo:
        _, cell = heapq.heappop(todo)
        if cell in explored:
            continue
        explored.add(cell)
        if cell == goal:              # arrived: follow the breadcrumbs back to the start
            path = [cell]
            while cell in came_from:
                cell = came_from[cell]
                path.append(cell)
            return path[::-1], explored
        for nxt, step_cost in neighbours(cell):
            if not free(nxt):
                continue
            new_g = g[cell] + step_cost
            if new_g < g.get(nxt, math.inf):          # found a cheaper way to nxt
                g[nxt] = new_g
                came_from[nxt] = cell
                heapq.heappush(todo, (new_g + heuristic(nxt, goal), nxt))
    return None, explored             # ran out of cells: no way through


def path_length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:])) * RESOLUTION


# ===== ROS 2 node: publishes the results so RViz can draw them =====
def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from nav_msgs.msg import OccupancyGrid, Path
    from geometry_msgs.msg import PoseStamped, Point
    from visualization_msgs.msg import Marker

    class MazePlanner(Node):
        def __init__(self):
            super().__init__('maze_planner')
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
            self.plan_pub = self.create_publisher(Path, '/plan', latched)
            self.dots_pub = self.create_publisher(Marker, '/explored', latched)
            self.ends_pub = self.create_publisher(Marker, '/start_goal', latched)
            self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
            from geometry_msgs.msg import PoseWithCovarianceStamped
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_start, 10)
            t = time.time()
            self.grid = build_grid()
            n = len(self.grid)
            self.get_logger().info(
                f'grid {n} x {n} cells of {RESOLUTION} m ({n * n} cells, built in {time.time() - t:.1f} s), '
                f'keep-out {ROBOT_RADIUS + SAFETY_MARGIN:.2f} m from walls')
            self.publish_map()
            self.start, self.goal = START_XY, BANANA_XY
            self.plan()

        def stamp(self, msg):
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            return msg

        def publish_map(self):
            m = self.stamp(OccupancyGrid())
            n = len(self.grid)
            m.info.resolution = RESOLUTION
            m.info.width = m.info.height = n
            m.info.origin.position.x, m.info.origin.position.y = ORIGIN_X, ORIGIN_Y
            m.data = [v for row in self.grid for v in row]
            self.map_pub.publish(m)

        def on_goal(self, msg):
            self.goal = (msg.pose.position.x, msg.pose.position.y)
            self.plan()

        def on_start(self, msg):
            self.start = (msg.pose.pose.position.x, msg.pose.pose.position.y)
            self.plan()

        def plan(self):
            s, goal = xy_to_cell(*self.start), xy_to_cell(*self.goal)
            t = time.time()
            path, explored = a_star(self.grid, s, goal)
            ms = (time.time() - t) * 1000
            log = self.get_logger()
            if path is None:
                log.warn(f'NO PATH from {self.start} to {self.goal}: start/goal blocked or no gap is wide '
                         f'enough (explored {len(explored)} cells)')
            else:
                log.info(f'path {path_length(path):.2f} m, {len(path)} cells | A* explored '
                         f'{len(explored)} of {len(self.grid) ** 2} cells in {ms:.0f} ms')
            p = self.stamp(Path())
            for cell in path or []:
                pose = PoseStamped()
                pose.header = p.header
                pose.pose.position.x, pose.pose.position.y = cell_to_xy(cell)
                pose.pose.orientation.w = 1.0
                p.poses.append(pose)
            self.plan_pub.publish(p)
            self.publish_points(self.dots_pub, explored, RESOLUTION * 0.5, (1.0, 0.55, 0.1, 0.6))
            self.publish_points(self.ends_pub, [s, goal], 0.2, (1.0, 0.85, 0.1, 1.0))

        def publish_points(self, pub, cells, size, rgba):
            mk = self.stamp(Marker())
            mk.type, mk.action = Marker.POINTS, Marker.ADD
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = size
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = rgba
            for cell in cells:
                x, y = cell_to_xy(cell)
                mk.points.append(Point(x=x, y=y, z=0.02))
            pub.publish(mk)

    if RESOLUTION <= 0:
        print('Fill in your design decisions at the top of maze_planner.py first (RESOLUTION is still 0).')
        return
    rclpy.init()
    try:
        rclpy.spin(MazePlanner())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass                              # Ctrl+C: stop quietly


if __name__ == '__main__':
    main()
