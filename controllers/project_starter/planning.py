"""Grid planning interfaces for the CMPE 185 project."""

from __future__ import annotations

from math import hypot, inf, sqrt
from collections import defaultdict
from occupancy_grid import OccupancyGrid


import heapq



def reconstruct_path(came_from: dict, current: tuple[int, int]) -> list[tuple[int, int]]:
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path
    
def heuristic(n, g):

    x,y = g
    x1, y1 = n
    dx = abs(x-x1)
    dy = abs(y-y1)
    
    return max(dx, dy) + (sqrt(2) - 1) * min(dx, dy)
    
moves =[
  (-1,0,1),
  (1,0,1),
  (-1,-1,sqrt(2)), 
  (0,-1,1), 
  (1,-1,sqrt(2)),
  (0,1,1),
  (-1,1,sqrt(2)),
  (1,1,sqrt(2))
 ]


def astar(
    occupancy_grid,
    start: tuple[int, int],
    goal: tuple[int, int],
) -> list[tuple[int, int]]:

    if occupancy_grid.occupied(start[0], start[1]) or occupancy_grid.occupied(goal[0], goal[1]):
        return []
        
    open_queue = [(0, start)]   
    came_from = {}
    g_score = defaultdict(lambda: inf)
    g_score[start] = 0
    
    while open_queue:
        f, current = heapq.heappop(open_queue)
        if current == goal:
            return reconstruct_path(came_from, current)
            
        r1,c1 = current
            
        for r,c,m in moves:
            neighbor = (r+r1,c+c1)
            
            r2,c2 = neighbor
            
            if occupancy_grid.occupied(r2, c2):
                continue
               
            
            if m == sqrt(2):
                if occupancy_grid.occupied(r2, c1) or occupancy_grid.occupied(r1, c2) :
                    continue
                
            tentative_g = g_score[current] + m
                
            if tentative_g < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                priority = tentative_g + heuristic(neighbor, goal)
                
                heapq.heappush(open_queue,(priority,neighbor))  
    return []  
    
    
def cellToPoint(cellpath: list[tuple[int, int]], occupancy_grid)-> list[tuple[float, float]]:
    
    points: list[tuple[float,float]] = []
    
    for row, col in cellpath:
        
        points.append(occupancy_grid.cell_to_world(row, col))
    
    return points
    
def pointToCell(points: list[tuple[float, float]], occupancy_grid)-> list[tuple[int, int]]:

    cell: list[tuple[int,int]] = []
    
    for x, y in points:
        
        cell.append(occupancy_grid.world_to_cell(x, y))
    
    return cell
        

def simplify_world_path(path: list[tuple[float, float]], minimum_spacing: float = 0.15) -> list[tuple[float, float]]:
    """Remove waypoints that are much closer than the controller needs."""
    if not path:
        return []
    simplified = [path[0]]
    for point in path[1:-1]:
        if hypot(point[0] - simplified[-1][0], point[1] - simplified[-1][1]) >= minimum_spacing:
            simplified.append(point)
    if len(path) > 1:
        simplified.append(path[-1])
    return simplified
    
  def pathPlan(occupancy_grid, start: tuple[float, float], goal: tuple[float, float])->list[tuple[float, float]]:
      
      cellToPoint(
    

