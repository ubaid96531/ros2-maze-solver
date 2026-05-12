'''
> Purpose :
Module to perform pathplanning from source to destination using provided methods.
- Algorithms: [DFS, dijisktra, a_star, BFS, GreedyBFS, UCS]

> Key Features (24i-2615 – M Sameer Saadi):
  - PerformanceTracker: Tracks wall-clock time (nanoseconds), sim time, peak memory, 
    nodes expanded, and path length for every algorithm run.
  - Optimized Algorithms: Fixed memory leaks and state persistence issues.
  - New Algorithms: Added BFS, GreedyBFS, and UCS.

> Author :
  Haider Abbasi       (original)
  M Sameer Saadi      (extensions, optimizations, comments)
'''

import cv2
import numpy as np
import heapq
from collections import deque
import time
import tracemalloc
import csv

from . import config

# ── Performance Tracking ──────────────────────────────────────────────────

class PerformanceTracker:
    '''
    Lightweight profiler attached to every algorithm run.
    Captures execution time, simulation time, memory usage, and search metrics.
    '''

    def __init__(self):
        self._wall_start_ns    = 0
        self._sim_start        = 0.0
        self.execution_time_s  = 0.0
        self.sim_time_s        = 0.0
        self.peak_memory_bytes = 0
        self.nodes_expanded    = 0
        self.path_length       = 0

    def start(self, sim_time_s: float = 0.0):
        '''
        Begin profiling. Call this immediately BEFORE the search algorithm starts.
        '''
        self._wall_start_ns = time.perf_counter_ns()
        self._sim_start     = sim_time_s
        # tracemalloc.start() enables memory tracking from this point forward.
        tracemalloc.start()
        tracemalloc.clear_traces()

    def stop(self, sim_time_s: float = 0.0, nodes_expanded: int = 0, path_length: int = 0):
        '''
        Stop profiling and capture results. Call this immediately AFTER the search finishes.
        '''
        wall_end_ns = time.perf_counter_ns()
        # Convert nanoseconds to seconds for readability
        self.execution_time_s = (wall_end_ns - self._wall_start_ns) * 1e-9
        self.sim_time_s       = sim_time_s - self._sim_start

        # tracemalloc.get_traced_memory() returns (current, peak) in bytes.
        _, self.peak_memory_bytes = tracemalloc.get_traced_memory()
        tracemalloc.stop()

        self.nodes_expanded = nodes_expanded
        self.path_length    = path_length

    def to_dict(self, algorithm_name: str) -> dict:
        '''Return metrics as an ordered dict suitable for CSV writing.'''
        return {
            'algorithm':          algorithm_name,
            'execution_time_s':   round(self.execution_time_s, 6),
            'sim_time_s':         round(self.sim_time_s, 6),
            'peak_memory_bytes':  self.peak_memory_bytes,
            'nodes_expanded':     self.nodes_expanded,
            'path_length':        self.path_length,
        }

# ── Path Planning Controller ──────────────────────────────────────────────

class bot_pathplanner:
    '''
    Controller class that manages all pathfinding algorithms and visualization.
    '''

    def __init__(self):
        # Initialize algorithm objects
        self.DFS        = DFS()
        self.dijisktra  = dijisktra()
        self.astar      = a_star()
        self.bfs        = BFS()
        self.greedy_bfs = GreedyBFS()
        self.ucs        = UCS()
        
        self.tracker    = PerformanceTracker()
        
        # State variables
        self.path_to_goal       = []
        self.choosen_route      = []
        self.img_shortest_path  = []
        self.last_metrics       = {}

    def cords_to_pts(self, cords):
        '''Converts (row, col) graph coordinates to (x, y) image points.'''
        return [tuple(reversed(c)) for c in cords]

    def draw_path_on_maze(self, maze, shortest_path_pts, method):
        '''Draws the found path on a copy of the maze image for visualization.'''
        self.img_shortest_path = maze.copy()
        for i in range(len(shortest_path_pts) - 1):
            cv2.line(self.img_shortest_path, shortest_path_pts[i], shortest_path_pts[i+1], (255, 0, 0), 2)
        
        # Cache the overlay for algorithms that support it
        if method == "dijisktra":
            self.dijisktra.shortest_path_overlayed = self.img_shortest_path
        elif method == "a_star":
            self.astar.shortest_path_overlayed = self.img_shortest_path
        elif method == "ucs":
            self.ucs.shortest_path_overlayed = self.img_shortest_path

    def find_path_nd_display(self, graph, start, end, maze, method="DFS", sim_time_s: float = 0.0):
        '''
        Main entry point: executes the requested algorithm and records performance.
        '''
        Path_str = "Path"

        # Start profiling
        self.tracker.start(sim_time_s)

        # Execute selected algorithm
        if method == "DFS":
            paths = self.DFS.get_paths(graph, start, end)
            path_to_display = paths[0]
            nodes_expanded = len(path_to_display)

        elif method == "dijisktra":
            if not self.dijisktra.shortestpath_found:
                self.dijisktra.find_best_routes(graph, start, end)
            path_to_display = self.dijisktra.shortest_path
            nodes_expanded  = self.dijisktra.dijiktra_nodes_visited

        elif method == "a_star":
            if not self.astar.shortestpath_found:
                self.astar.find_best_routes(graph, start, end)
            path_to_display = self.astar.shortest_path
            nodes_expanded  = self.astar.astar_nodes_visited

        elif method == "bfs":
            path_to_display = self.bfs.find_path(graph, start, end)
            nodes_expanded  = self.bfs.nodes_expanded

        elif method == "greedy_bfs":
            path_to_display = self.greedy_bfs.find_path(graph, start, end)
            nodes_expanded  = self.greedy_bfs.nodes_expanded

        elif method == "ucs":
            if not self.ucs.shortestpath_found:
                self.ucs.find_best_routes(graph, start, end)
            path_to_display = self.ucs.shortest_path
            nodes_expanded  = self.ucs.nodes_expanded

        else:
            raise ValueError(f"Unknown pathfinding method: '{method}'")

        # Convert coordinates and store path
        pathpts_to_display  = self.cords_to_pts(path_to_display)
        self.path_to_goal   = pathpts_to_display

        # Stop profiling
        self.tracker.stop(
            sim_time_s    = sim_time_s,
            nodes_expanded= nodes_expanded,
            path_length   = len(path_to_display)
        )
        self.last_metrics = self.tracker.to_dict(method)

        # Visualization
        self.draw_path_on_maze(maze, pathpts_to_display, method)

# ── Search Algorithms ─────────────────────────────────────────────────────

class DFS:
    '''
    Depth-First Search: Explores as far as possible along each branch before backtracking.
    Not guaranteed to find the shortest path.
    '''
    def get_paths(self, graph, start, end):
        '''Finds all paths from start to end using recursion.'''
        stack = [(start, [start])]
        paths = []
        while stack:
            (vertex, path) = stack.pop()
            for next_node in set(graph[vertex]) - set(path):
                if next_node == end:
                    paths.append(path + [next_node])
                else:
                    stack.append((next_node, path + [next_node]))
        return paths

class dijisktra:
    '''
    Dijkstra's Algorithm: Finds the shortest path by expanding the node with the 
    smallest cumulative distance from the start.
    '''
    def __init__(self):
        self.shortestpath_found = False
        self.shortest_path = []
        self.shortest_path_overlayed = []
        self.dijiktra_nodes_visited = 0

    def find_best_routes(self, graph, start, end):
        '''Standard Dijkstra implementation using a priority queue.'''
        queue = [(0, start, [])]
        seen = set()
        while queue:
            (cost, v, path) = heapq.heappop(queue)
            if v not in seen:
                self.dijiktra_nodes_visited += 1
                path = path + [v]
                seen.add(v)
                if v == end:
                    self.shortest_path = path
                    self.shortestpath_found = True
                    return
                for next_node in graph[v]:
                    heapq.heappush(queue, (cost + 1, next_node, path))

class a_star:
    '''
    A* Search: An extension of Dijkstra that uses a heuristic (Euclidean distance) 
    to guide the search towards the goal.
    '''
    def __init__(self):
        self.shortestpath_found = False
        self.shortest_path = []
        self.shortest_path_overlayed = []
        self.astar_nodes_visited = 0

    def euc_d(self, a, b):
        '''Euclidean distance heuristic.'''
        return np.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

    def find_best_routes(self, graph, start, end):
        '''A* implementation: Priority = g(n) + h(n).'''
        queue = [(0, start, [])]
        seen = set()
        while queue:
            (priority, v, path) = heapq.heappop(queue)
            if v not in seen:
                self.astar_nodes_visited += 1
                path = path + [v]
                seen.add(v)
                if v == end:
                    self.shortest_path = path
                    self.shortestpath_found = True
                    return
                for next_node in graph[v]:
                    g_n = len(path)
                    h_n = self.euc_d(next_node, end)
                    heapq.heappush(queue, (g_n + h_n, next_node, path))

class BFS:
    '''
    Breadth-First Search: Explores layer by layer. Guaranteed to find the 
    shortest path in an unweighted graph.
    '''
    def __init__(self):
        self.nodes_expanded = 0

    def find_path(self, graph, start, end):
        '''BFS implementation using a FIFO queue.'''
        queue = deque([(start, [start])])
        seen = {start}
        while queue:
            (v, path) = queue.popleft()
            self.nodes_expanded += 1
            if v == end:
                return path
            for next_node in graph[v]:
                if next_node not in seen:
                    seen.add(next_node)
                    queue.append((next_node, path + [next_node]))
        return [start]

class GreedyBFS:
    '''
    Greedy Best-First Search: Expands the node closest to the goal according 
    to a heuristic. Fast but not optimal.
    '''
    def __init__(self):
        self.nodes_expanded = 0

    def manhattan(self, a, b):
        '''Manhattan distance heuristic.'''
        return abs(a[0]-b[0]) + abs(a[1]-b[1])

    def find_path(self, graph, start, end):
        '''Greedy BFS implementation: Priority = h(n).'''
        queue = [(self.manhattan(start, end), start, [start])]
        seen = {start}
        while queue:
            (_, v, path) = heapq.heappop(queue)
            self.nodes_expanded += 1
            if v == end:
                return path
            for next_node in graph[v]:
                if next_node not in seen:
                    seen.add(next_node)
                    heapq.heappush(queue, (self.manhattan(next_node, end), next_node, path + [next_node]))
        return [start]

class UCS:
    '''
    Uniform Cost Search: Expands the cheapest-cost node first. 
    Optimal for weighted graphs.
    '''
    def __init__(self):
        self.shortestpath_found = False
        self.shortest_path = []
        self.shortest_path_overlayed = []
        self.nodes_expanded = 0

    def find_best_routes(self, graph, start, end):
        '''UCS implementation using a priority queue.'''
        queue = [(0, start, [start])]
        seen = {start: 0}
        while queue:
            (cost, v, path) = heapq.heappop(queue)
            self.nodes_expanded += 1
            if v == end:
                self.shortest_path = path
                self.shortestpath_found = True
                return
            for next_node in graph[v]:
                new_cost = cost + 1
                if next_node not in seen or new_cost < seen[next_node]:
                    seen[next_node] = new_cost
                    heapq.heappush(queue, (new_cost, next_node, path + [next_node]))
