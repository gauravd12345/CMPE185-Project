import sys
sys.path.insert(0, "controllers/project_starter")
from pathlib import Path
from occupancy_grid import OccupancyGrid
from planning import astar


grid = OccupancyGrid.from_files(Path("maps/same.yaml"))
result = astar(grid, (1, 1), (1, 1))
expected = [(1, 1)]
if result == expected:
    print("success  start equals goal")
else:
    print("error  start equals goal  got", result, "expected", expected)


grid = OccupancyGrid.from_files(Path("maps/blocked.yaml"))
result = astar(grid, (0, 0), (3, 3))
expected = []
if result == expected:
    print("success  occupied start")
else:
    print("error  occupied start  got", result, "expected", expected)


grid = OccupancyGrid.from_files(Path("maps/nopath.yaml"))
result = astar(grid, (0, 0), (0, 3))
expected = []
if result == expected:
    print("success  no available path")
else:
    print("error  no available path  got", result, "expected", expected)


grid = OccupancyGrid.from_files(Path("maps/corner.yaml"))
result = astar(grid, (0, 0), (1, 1))
expected = [(0, 0), (1, 0), (1, 1)]
if result == expected:
    print("success  diagonal corner-cutting case")
else:
    print("error  diagonal corner-cutting case  got", result, "expected", expected)


grid = OccupancyGrid.from_files(Path("maps/short.yaml"))
result = astar(grid, (0, 0), (3, 3))
expected = [(0, 0), (1, 1), (2, 2), (3, 3)]
if result == expected:
    print("success  path length on a small grid with a known optimum")
else:
    print("error  path length on a small grid with a known optimum  got", result, "expected", expected)
