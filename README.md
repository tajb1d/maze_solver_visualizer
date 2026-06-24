# Maze Solver Visualizer

A Python program that shows how BFS, DFS, and A* search find a path through a maze. Uses Tkinter (no extra libraries needed).

## Run the program

Use **maze_solver_visualizer2.py**:

```bash
python3 maze_solver_visualizer2.py
```

- **maze_solver_visualizer2.py** - main file, run this one
- **maze_solver_visualizer.py** - same program with a macOS fix if the window does not show up

## Setup

- Python 3.8+
- On Mac, use `python3` from python.org or Homebrew, not `/usr/bin/python3`

## What it does

- 20x20 grid maze with random walls
- Start at top-left, goal at bottom-right
- Generate a new maze or clear the path and try another algorithm
- Run BFS, DFS, or A* with step-by-step animation
- Shows stats: path found, path length, cells explored, runtime

## Buttons

- **Generate Maze** - new random maze
- **Clear Path** - remove search colors, keep same walls
- **Run BFS** - Breadth-First Search (shortest path)
- **Run DFS** - Depth-First Search
- **Run A*** - A* Search

## Colors

- White = open path
- Black = wall
- Green = start
- Red = goal
- Light blue = explored
- Orange = current cell
- Yellow = final path
