#!/usr/bin/env python3
"""
Global Pathfinding: A* Algorithm on 2D Occupancy Grid
"""

import heapq
import numpy as np

class AStarPlanner:
    def __init__(self, grid):
        # 0 = Free Space, 100 = Obstacle, -1 = Unknown
        self.grid = grid
        self.rows = len(grid)
        self.cols = len(grid[0])

    def heuristic(self, a, b):
        """
        Manhattan Distance Heuristic: Perfect for grid-based robotic movement.
        Calculates the absolute difference between X and Y coordinates.
        """
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def get_neighbors(self, node):
        directions = [(0, 1), (1, 0), (0, -1), (-1, 0)]
        neighbors = []
        for d in directions:
            neighbor = (node[0] + d[0], node[1] + d[1])
            if 0 <= neighbor[0] < self.rows and 0 <= neighbor[1] < self.cols:
                # Strictly evaluate if space is free (0)
                if self.grid[neighbor[0]][neighbor[1]] == 0:
                    neighbors.append(neighbor)
        return neighbors

    def plan_path(self, start, goal):
        open_set = []
        heapq.heappush(open_set, (0, start))
        
        came_from = {}
        
        # g(n): Cost from start node to current node
        g_score = {start: 0}
        
        # f(n) = g(n) + h(n): Total priority cost
        f_score = {start: self.heuristic(start, goal)}

        while open_set:
            _, current = heapq.heappop(open_set)

            if current == goal:
                return self.reconstruct_path(came_from, current)

            for neighbor in self.get_neighbors(current):
                tentative_g_score = g_score[current] + 1 # Assumes movement cost of 1 per grid cell

                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))

        print("[ERROR] Path not found. Goal is enclosed by obstacles.")
        return None

    def reconstruct_path(self, came_from, current):
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path

if __name__ == '__main__':
    print("=== Initializing A* Trajectory Planner ===")
    # Simulated 2D Occupancy Grid Array 
    # (0 = Free, 100 = Wall/Inflation Margin)
    simulated_map = [
        [0,   0,   0,   0, 100,   0],
        [0, 100, 100,   0, 100,   0],
        [0,   0, 100,   0,   0,   0],
        [100, 0,   0,   0, 100,   0],
        [0,   0, 100, 100, 100,   0],
        [0,   0,   0,   0,   0,   0]
    ]
    
    planner = AStarPlanner(simulated_map)
    optimal_path = planner.plan_path(start=(0, 0), goal=(5, 5))
    
    print(f"Optimal A* Path Generated:\n{optimal_path}")
