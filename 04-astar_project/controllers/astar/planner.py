"""
Grid map + A* path planner (no Webots needed - you can run this file on its own).

    python planner.py      -> prints the map with the planned path

The map must match the world file: the same walls, in the same places.
"""
import heapq
import math

# ---------------- the known map ----------------
ARENA = 1.0        # arena goes from -1 to +1 m in x and y
CELL = 0.05        # each grid square is 5 cm
INFLATE = 0.06     # keep this far from walls (robot radius 3.7 cm + safety)

# every wall as (centre x, centre y, width, height) in metres
OBSTACLES = [
    (0.00, 0.00, 0.06, 0.60),    # U trap: back wall
    (-0.15, 0.30, 0.30, 0.06),   # U trap: top arm
    (-0.15, -0.30, 0.30, 0.06),  # U trap: bottom arm
    (0.45, -0.55, 0.06, 0.90),   # wall from the bottom
    (0.40, 0.60, 0.60, 0.06),    # wall across the top right
]

START = (-0.80, 0.00)
GOAL = (0.80, 0.00)

N = int(round(2 * ARENA / CELL))    # 40 x 40 squares


# ---------------- metres <-> grid squares ----------------
def to_cell(x, y):
    """World position (m) -> grid square (row, col)."""
    col = int((x + ARENA) / CELL + 1e-9)   # tiny nudge avoids rounding 3.9999 down to 3
    row = int((y + ARENA) / CELL + 1e-9)
    return min(max(row, 0), N - 1), min(max(col, 0), N - 1)


def to_world(row, col):
    """Grid square -> world position (m) of its centre."""
    return -ARENA + (col + 0.5) * CELL, -ARENA + (row + 0.5) * CELL


# ---------------- build the occupancy grid ----------------
def build_grid():
    """0 = free, 1 = wall, 2 = too close to a wall (inflated)."""
    grid = [[0] * N for _ in range(N)]
    for row in range(N):
        for col in range(N):
            x, y = to_world(row, col)

            # the arena's outer walls
            if abs(x) > ARENA - INFLATE or abs(y) > ARENA - INFLATE:
                grid[row][col] = 2

            for cx, cy, w, h in OBSTACLES:
                dx = abs(x - cx) - w / 2     # how far outside the wall (x)
                dy = abs(y - cy) - h / 2     # how far outside the wall (y)
                if dx <= 0 and dy <= 0:
                    grid[row][col] = 1       # inside the wall
                elif math.hypot(max(dx, 0), max(dy, 0)) < INFLATE and grid[row][col] == 0:
                    grid[row][col] = 2       # too close to it
    return grid


# ---------------- A* search ----------------
MOVES = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]


def astar(grid, start, goal):
    """Shortest path of grid squares from start to goal, or None."""
    def h(cell):                         # guess: straight-line distance
        return math.hypot(cell[0] - goal[0], cell[1] - goal[1])

    open_list = [(h(start), 0.0, start)]  # (f = g + h, g, cell)
    came_from = {}
    g_cost = {start: 0.0}                 # real cost from start
    done = set()

    while open_list:
        f, g, cell = heapq.heappop(open_list)    # most promising square
        if cell == goal:
            path = [cell]                        # walk back to the start
            while cell in came_from:
                cell = came_from[cell]
                path.append(cell)
            return path[::-1]
        if cell in done:
            continue
        done.add(cell)

        r, c = cell
        for dr, dc, cost in MOVES:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < N and 0 <= nc < N) or grid[nr][nc] != 0:
                continue
            # no squeezing diagonally between two blocked squares
            if dr and dc and (grid[r + dr][c] != 0 or grid[r][c + dc] != 0):
                continue
            new_g = g + cost
            if new_g < g_cost.get((nr, nc), float("inf")):
                g_cost[(nr, nc)] = new_g
                came_from[(nr, nc)] = cell
                heapq.heappush(open_list, (new_g + h((nr, nc)), new_g, (nr, nc)))
    return None


def simplify(path):
    """Keep only the squares where the path changes direction."""
    if len(path) < 3:
        return path
    keep = [path[0]]
    for prev, cur, nxt in zip(path, path[1:], path[2:]):
        if (cur[0] - prev[0], cur[1] - prev[1]) != (nxt[0] - cur[0], nxt[1] - cur[1]):
            keep.append(cur)
    keep.append(path[-1])
    return keep


def print_map(grid, path, start, goal):
    """# = wall, + = too close, . = free, * = path, S/G = start/goal."""
    on_path = set(path or [])
    for row in range(N - 1, -1, -1):             # top row = biggest y
        line = ""
        for col in range(N):
            cell = (row, col)
            if cell == start:
                line += "S"
            elif cell == goal:
                line += "G"
            elif cell in on_path:
                line += "*"
            else:
                line += "#+."[[1, 2, 0].index(grid[row][col])]
        print(line)


def plan(start_xy=START, goal_xy=GOAL, show=True):
    """Full pipeline: map -> A* -> waypoints in metres."""
    grid = build_grid()
    start, goal = to_cell(*start_xy), to_cell(*goal_xy)
    path = astar(grid, start, goal)
    if show:
        print_map(grid, path, start, goal)
    if path is None:
        return None
    waypoints = [to_world(r, c) for r, c in simplify(path)]
    waypoints[-1] = goal_xy                      # finish exactly on the goal
    if show:
        print(f"A*: {len(path)} squares, {len(waypoints)} waypoints")
    return waypoints


if __name__ == "__main__":
    plan()
