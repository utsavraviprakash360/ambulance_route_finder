import sys
sys.stdout.reconfigure(encoding='utf-8')

import heapq

# ─────────────────────────────────────────
# AMBULANCE ROUTE FINDER USING A* SEARCH
# Intelligent Agent Project (IAI)
# ─────────────────────────────────────────

# GRID LEGEND
# 0 = Open Road
# 1 = Obstacle / Building

GRID = [
    [0, 0, 1, 0, 0, 0, 0],
    [0, 1, 1, 0, 1, 1, 0],
    [0, 0, 0, 0, 1, 0, 0],
    [1, 1, 0, 1, 0, 0, 1],
    [0, 0, 0, 0, 0, 1, 0],
    [0, 1, 1, 1, 0, 1, 0],
    [0, 0, 0, 0, 0, 0, 0],
]

# Start and Goal
START = (0, 0)   # Ambulance
GOAL = (6, 6)    # Hospital

ROWS = len(GRID)
COLS = len(GRID[0])


# ─────────────────────────────────────────
# HEURISTIC FUNCTION
# Manhattan Distance
# h(n) = |x1-x2| + |y1-y2|
# ─────────────────────────────────────────
def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


# ─────────────────────────────────────────
# A* SEARCH ALGORITHM
# ─────────────────────────────────────────
def astar(grid, start, goal):

    open_set = []

    # (f_score, g_score, node)
    heapq.heappush(
        open_set,
        (heuristic(start, goal), 0, start)
    )

    came_from = {}
    g_score = {start: 0}

    visited = []
    visited_set = set()

    while open_set:

        f, g, current = heapq.heappop(open_set)

        if current in visited_set:
            continue

        visited_set.add(current)
        visited.append(current)

        # Goal Check
        if current == goal:

            path = []
            node = goal

            while node in came_from:
                path.append(node)
                node = came_from[node]

            path.append(start)
            path.reverse()

            return path, visited

        r, c = current

        # Possible movements
        directions = [
            (-1, 0),   # Up
            (1, 0),    # Down
            (0, -1),   # Left
            (0, 1)     # Right
        ]

        for dr, dc in directions:

            nr = r + dr
            nc = c + dc

            neighbor = (nr, nc)

            # Valid cell check
            if (
                0 <= nr < ROWS and
                0 <= nc < COLS and
                grid[nr][nc] == 0
            ):

                tentative_g = g + 1

                if tentative_g < g_score.get(neighbor, float('inf')):

                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g

                    f_new = tentative_g + heuristic(neighbor, goal)

                    heapq.heappush(
                        open_set,
                        (f_new, tentative_g, neighbor)
                    )

    return None, visited


# ─────────────────────────────────────────
# DISPLAY GRID
# ─────────────────────────────────────────
def display_grid(grid, path=None, visited=None):

    path_set = set(path) if path else set()
    visited_set = set(visited) if visited else set()

    symbols = {
        'start': '🚑',
        'goal': '🏥',
        'path': '🟨',
        'visited': '🟦',
        'block': '🟥',
        'empty': '⬜'
    }

    print("\n   CITY GRID (A* Ambulance Route Finder)\n")

    for r in range(ROWS):

        row_str = ""

        for c in range(COLS):

            pos = (r, c)

            if pos == START:
                row_str += symbols['start']

            elif pos == GOAL:
                row_str += symbols['goal']

            elif pos in path_set:
                row_str += symbols['path']

            elif pos in visited_set and pos not in path_set:
                row_str += symbols['visited']

            elif grid[r][c] == 1:
                row_str += symbols['block']

            else:
                row_str += symbols['empty']

        print("   " + row_str)

    print("\n   LEGEND")
    print("   🚑 = Ambulance Start")
    print("   🏥 = Hospital Goal")
    print("   🟨 = Optimal Path")
    print("   🟦 = Explored Nodes")
    print("   🟥 = Obstacle / Building")
    print("   ⬜ = Open Road")


# ─────────────────────────────────────────
# PERFORMANCE ANALYSIS
# ─────────────────────────────────────────
def analyze(path, visited):

    print("\n   PERFORMANCE ANALYSIS")
    print("   " + "-" * 40)

    if path:

        print("   ✅ Path Found       : YES")
        print(f"   📏 Path Length      : {len(path)}")
        print(f"   🔍 Nodes Explored   : {len(visited)}")

        efficiency = (len(path) / len(visited)) * 100

        print(f"   💡 Efficiency       : {efficiency:.2f}%")

        print("\n   📍 PATH COORDINATES")

        for i, step in enumerate(path):

            if step == START:
                label = "START"

            elif step == GOAL:
                label = "GOAL"

            else:
                label = f"STEP {i}"

            print(f"   {label:8} → Row {step[0]}, Col {step[1]}")

    else:
        print("   ❌ No path found! Hospital unreachable.")

    print()


# ─────────────────────────────────────────
# MAIN PROGRAM
# ─────────────────────────────────────────
if __name__ == "__main__":

    print("=" * 55)
    print("      🚑 AMBULANCE ROUTE FINDER — A* AGENT")
    print("=" * 55)

    print(f"\n   Start : Row {START[0]}, Col {START[1]}")
    print(f"   Goal  : Row {GOAL[0]}, Col {GOAL[1]}")
    print(f"   Grid  : {ROWS} × {COLS}")

    # Run A* Algorithm
    path, visited = astar(GRID, START, GOAL)

    # Display Grid
    display_grid(GRID, path, visited)

    # Performance Analysis
    analyze(path, visited)