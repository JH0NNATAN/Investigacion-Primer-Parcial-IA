import time
from collections import deque
import heapq
import random

# MAPA (0 = libre, 1 = obstáculo)
grid = [
    [0,0,0,0,0,0],
    [1,1,0,1,0,0],
    [0,0,0,1,0,0],
    [0,1,0,0,0,0],
    [0,0,0,1,0,0],
    [0,0,0,0,0,0]
]

ROWS = len(grid)
COLS = len(grid[0])

start = (0,0)
goal = (5,5)

# vecinos
def get_neighbors(node):
    x,y = node
    moves = [(1,0),(-1,0),(0,1),(0,-1)]
    result = []
    for dx,dy in moves:
        nx,ny = x+dx,y+dy
        if 0 <= nx < ROWS and 0 <= ny < COLS and grid[nx][ny] == 0:
            result.append((nx,ny))
    return result

# reconstruir camino
def reconstruct(came_from, current):
    path = []
    while current in came_from:
        path.append(current)
        current = came_from[current]
    path.append(start)
    return path[::-1]

# ---------------- BFS ----------------
def bfs():
    queue = deque([start])
    came_from = {}
    visited = set([start])

    while queue:
        node = queue.popleft()

        if node == goal:
            return reconstruct(came_from, node)

        for n in get_neighbors(node):
            if n not in visited:
                visited.add(n)
                came_from[n] = node
                queue.append(n)
    return None

# ---------------- DFS ----------------
def dfs():
    stack = [start]
    came_from = {}
    visited = set([start])

    while stack:
        node = stack.pop()

        if node == goal:
            return reconstruct(came_from, node)

        for n in get_neighbors(node):
            if n not in visited:
                visited.add(n)
                came_from[n] = node
                stack.append(n)
    return None

# ---------------- A* ----------------
def heuristic(a,b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])

def astar():
    open_list = []
    heapq.heappush(open_list,(0,start))

    came_from = {}
    g = {start:0}

    while open_list:
        _, current = heapq.heappop(open_list)

        if current == goal:
            return reconstruct(came_from, current)

        for n in get_neighbors(current):
            new_cost = g[current] + 1

            if n not in g or new_cost < g[n]:
                g[n] = new_cost
                priority = new_cost + heuristic(n, goal)
                heapq.heappush(open_list,(priority,n))
                came_from[n] = current
    return None

# ---------------- GENÉTICO ----------------
def genetic():
    best = None
    best_dist = float('inf')

    for _ in range(200):
        x,y = start
        path = [start]

        for _ in range(30):
            move = random.choice([(1,0),(-1,0),(0,1),(0,-1)])
            nx,ny = x+move[0], y+move[1]

            if 0 <= nx < ROWS and 0 <= ny < COLS and grid[nx][ny] == 0:
                x,y = nx,ny
                path.append((x,y))

            dist = heuristic((x,y), goal)

            if dist < best_dist:
                best_dist = dist
                best = path

            if (x,y) == goal:
                return path

    return best  # aproximado

# ---------------- MEDICIÓN ----------------
def test_algo(name, func):
    t0 = time.time()
    path = func()
    t1 = time.time()

    if path:
        return {
            "algoritmo": name,
            "tiempo": round(t1-t0, 6),
            "longitud": len(path),
            "encontró": True
        }
    else:
        return {
            "algoritmo": name,
            "tiempo": round(t1-t0, 6),
            "longitud": None,
            "encontró": False
        }

# ---------------- EJECUCIÓN ----------------
results = [
    test_algo("BFS", bfs),
    test_algo("DFS", dfs),
    test_algo("A*", astar),
    test_algo("Genético", genetic)
]

for r in results:
    print(r)