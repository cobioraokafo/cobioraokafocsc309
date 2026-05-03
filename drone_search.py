# ============================================
# ADVANCED DRONE DELIVERY NAVIGATION
# Search Algorithms: DFS, BFS, UCS, A*
# ============================================

from collections import deque
import heapq

# --------------------------------------------
# GRAPH DEFINITION
# --------------------------------------------
graph = {
    'A': {'B': 2, 'C': 5, 'D': 1},
    'B': {'A': 2, 'D': 2, 'E': 3},
    'C': {'A': 5, 'D': 2, 'F': 3},
    'D': {'A': 1, 'B': 2, 'C': 2, 'E': 1, 'F': 4},
    'E': {'B': 3, 'D': 1, 'G': 2},
    'F': {'C': 3, 'D': 4, 'G': 1},
    'G': {'E': 2, 'F': 1, 'H': 3},
    'H': {'G': 3}
}

# Heuristic values for A*
heuristic = {
    'A': 7, 'B': 6, 'C': 6, 'D': 4,
    'E': 2, 'F': 2, 'G': 1, 'H': 0
}

start = 'A'
goal = 'H'


# --------------------------------------------
# DEPTH-FIRST SEARCH (DFS)
# --------------------------------------------
def dfs(graph, start, goal):
    stack = [(start, [start])]
    visited = set()
    nodes_expanded = 0

    while stack:
        node, path = stack.pop()

        if node not in visited:
            visited.add(node)
            nodes_expanded += 1

            if node == goal:
                return path, nodes_expanded

            for neighbor in graph[node]:
                stack.append((neighbor, path + [neighbor]))

    return None, nodes_expanded


# --------------------------------------------
# BREADTH-FIRST SEARCH (BFS)
# --------------------------------------------
def bfs(graph, start, goal):
    queue = deque([(start, [start])])
    visited = set([start])
    nodes_expanded = 0

    while queue:
        node, path = queue.popleft()
        nodes_expanded += 1

        if node == goal:
            return path, nodes_expanded

        for neighbor in graph[node]:
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append((neighbor, path + [neighbor]))

    return None, nodes_expanded


# --------------------------------------------
# UNIFORM COST SEARCH (UCS)
# --------------------------------------------
def ucs(graph, start, goal):
    pq = [(0, start, [start])]  # (cost, node, path)
    visited = set()
    nodes_expanded = 0

    while pq:
        cost, node, path = heapq.heappop(pq)

        if node not in visited:
            visited.add(node)
            nodes_expanded += 1

            if node == goal:
                return path, cost, nodes_expanded

            for neighbor, weight in graph[node].items():
                heapq.heappush(pq, (cost + weight, neighbor, path + [neighbor]))

    return None, float('inf'), nodes_expanded


# --------------------------------------------
# A* SEARCH
# --------------------------------------------
def a_star(graph, heuristic, start, goal):
    pq = [(heuristic[start], 0, start, [start])]  # (f, g, node, path)
    visited = set()
    nodes_expanded = 0

    while pq:
        f, cost, node, path = heapq.heappop(pq)

        if node not in visited:
            visited.add(node)
            nodes_expanded += 1

            if node == goal:
                return path, cost, nodes_expanded

            for neighbor, weight in graph[node].items():
                g = cost + weight
                h = heuristic[neighbor]
                heapq.heappush(pq, (g + h, g, neighbor, path + [neighbor]))

    return None, float('inf'), nodes_expanded


# --------------------------------------------
# MAIN EXECUTION
# --------------------------------------------
print("\n========== SEARCH RESULTS ==========\n")

# DFS
dfs_path, dfs_nodes = dfs(graph, start, goal)
print("DFS Path:", dfs_path)
print("DFS Nodes Expanded:", dfs_nodes)

# BFS
bfs_path, bfs_nodes = bfs(graph, start, goal)
print("\nBFS Path:", bfs_path)
print("BFS Steps:", len(bfs_path) - 1)
print("BFS Nodes Expanded:", bfs_nodes)

# UCS
ucs_path, ucs_cost, ucs_nodes = ucs(graph, start, goal)
print("\nUCS Path:", ucs_path)
print("UCS Cost:", ucs_cost)
print("UCS Nodes Expanded:", ucs_nodes)

# A*
astar_path, astar_cost, astar_nodes = a_star(graph, heuristic, start, goal)
print("\nA* Path:", astar_path)
print("A* Cost:", astar_cost)
print("A* Nodes Expanded:", astar_nodes)

print("\n====================================\n")