"""
Maze Solver Visualizer Using Search Algorithms

A Tkinter application that visualizes BFS, DFS, and A* search on a grid maze.
Run with: python maze_solver_visualizer.py
"""

import os
import sys


def _bootstrap_python():
    """
    macOS /usr/bin/python3 uses a deprecated Tk that often shows no window.
    Re-launch automatically with a Python install that has a working Tk.
    """
    if sys.platform != "darwin":
        return

    if os.environ.get("MAZE_SOLVER_BOOTSTRAPPED") == "1":
        return

    exe = os.path.realpath(sys.executable)
    broken_paths = {
        "/usr/bin/python3",
        "/usr/bin/python",
        "/Library/Developer/CommandLineTools/usr/bin/python3",
    }

    if exe not in broken_paths and "CommandLineTools" not in exe:
        return

    candidates = [
        "/Library/Frameworks/Python.framework/Versions/3.13/bin/python3",
        "/Library/Frameworks/Python.framework/Versions/3.12/bin/python3",
        "/Library/Frameworks/Python.framework/Versions/3.11/bin/python3",
        "/opt/homebrew/bin/python3",
        "/usr/local/bin/python3",
    ]

    for candidate in candidates:
        if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            env = os.environ.copy()
            env["MAZE_SOLVER_BOOTSTRAPPED"] = "1"
            os.execve(candidate, [candidate, os.path.abspath(__file__), *sys.argv[1:]], env)

    print(
        "ERROR: macOS system Python cannot display this GUI (deprecated Tk).\n"
        "Install Python from https://www.python.org/downloads/ then run:\n"
        "  python3 maze_solver_visualizer.py\n"
        "Or double-click: run.command"
    )
    sys.exit(1)


_bootstrap_python()

import heapq
import random
import time
import tkinter as tk
from collections import deque
from tkinter import ttk


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

ROWS = 20
COLS = 20
CELL_SIZE = 28
WALL_PROBABILITY = 0.28
ANIMATION_DELAY_MS = 35

START = (0, 0)
GOAL = (ROWS - 1, COLS - 1)

# Cell colors
COLOR_OPEN = "white"
COLOR_WALL = "black"
COLOR_START = "green"
COLOR_GOAL = "red"
COLOR_VISITED = "light blue"
COLOR_PATH = "yellow"
COLOR_CURRENT = "orange"

# Cell types stored in the grid
TYPE_OPEN = 0
TYPE_WALL = 1
TYPE_START = 2
TYPE_GOAL = 3


# ---------------------------------------------------------------------------
# Helper functions
# ---------------------------------------------------------------------------

def manhattan_distance(row, col, goal_row, goal_col):
    """Return Manhattan distance between a cell and the goal."""
    return abs(row - goal_row) + abs(col - goal_col)


def is_valid_cell(row, col, rows, cols):
    """Return True if (row, col) is inside the grid boundaries."""
    return 0 <= row < rows and 0 <= col < cols


def measure_runtime(func, *args, **kwargs):
    """Run a function and return (result, elapsed_seconds)."""
    start = time.perf_counter()
    result = func(*args, **kwargs)
    elapsed = time.perf_counter() - start
    return result, elapsed


# ---------------------------------------------------------------------------
# Main application class
# ---------------------------------------------------------------------------

class MazeSolverApp:
    """Tkinter GUI for visualizing maze search algorithms."""

    def __init__(self, root):
        self.root = root
        self.root.title("Maze Solver Visualizer Using Search Algorithms")
        self.root.resizable(False, False)
        self.root.minsize(640, 700)

        # Maze state
        self.grid = []
        self.is_running = False
        self.animation_steps = []
        self.animation_index = 0
        self.current_algorithm = "None"
        self.run_history = []

        # Last run statistics
        self.path_found = False
        self.path_length = 0
        self.cells_explored = 0
        self.runtime = 0.0
        self.final_path = []
        self.parents = {}

        self.create_widgets()
        self.generate_maze()
        self._show_window()

    def _show_window(self):
        """Center the window on screen and bring it to the front."""
        self.root.update_idletasks()

        width = max(self.root.winfo_reqwidth(), 660)
        height = max(self.root.winfo_reqheight(), 700)
        screen_w = self.root.winfo_screenwidth()
        screen_h = self.root.winfo_screenheight()
        x = max((screen_w - width) // 2, 0)
        y = max((screen_h - height) // 2, 0)

        self.root.geometry(f"{width}x{height}+{x}+{y}")
        self.root.lift()
        self.root.focus_force()

    # ------------------------------------------------------------------
    # Widget creation
    # ------------------------------------------------------------------

    def create_widgets(self):
        """Build the GUI layout: canvas, buttons, stats, legend, history."""
        main_frame = ttk.Frame(self.root, padding=10)
        main_frame.grid(row=0, column=0, sticky="nsew")

        canvas_width = COLS * CELL_SIZE
        canvas_height = ROWS * CELL_SIZE

        self.canvas = tk.Canvas(
            main_frame,
            width=canvas_width,
            height=canvas_height,
            bg="gray",
            highlightthickness=1,
            highlightbackground="gray",
        )
        self.canvas.grid(row=0, column=0, columnspan=2, pady=(0, 10))

        # Control buttons
        button_frame = ttk.Frame(main_frame)
        button_frame.grid(row=1, column=0, sticky="nw")

        self.btn_generate = ttk.Button(
            button_frame, text="Generate Maze", command=self.generate_maze
        )
        self.btn_generate.grid(row=0, column=0, padx=4, pady=4)

        self.btn_clear = ttk.Button(
            button_frame,
            text="Clear Path",
            command=self.clear_path,
        )
        self.btn_clear.grid(row=0, column=1, padx=4, pady=4)

        self.btn_bfs = ttk.Button(button_frame, text="Run BFS", command=self.run_bfs)
        self.btn_bfs.grid(row=1, column=0, padx=4, pady=4)

        self.btn_dfs = ttk.Button(button_frame, text="Run DFS", command=self.run_dfs)
        self.btn_dfs.grid(row=1, column=1, padx=4, pady=4)

        self.btn_astar = ttk.Button(
            button_frame, text="Run A*", command=self.run_astar
        )
        self.btn_astar.grid(row=1, column=2, padx=4, pady=4)

        self.algorithm_buttons = [self.btn_bfs, self.btn_dfs, self.btn_astar]
        self.control_buttons = [
            self.btn_generate,
            self.btn_clear,
            *self.algorithm_buttons,
        ]

        # Statistics panel
        stats_frame = ttk.LabelFrame(main_frame, text="Statistics", padding=8)
        stats_frame.grid(row=1, column=1, sticky="ne", padx=(20, 0))

        self.stat_labels = {}
        stat_fields = [
            ("algorithm", "Algorithm:"),
            ("path_found", "Path found:"),
            ("path_length", "Path length:"),
            ("cells_explored", "Cells explored:"),
            ("runtime", "Runtime (s):"),
        ]
        for i, (key, label_text) in enumerate(stat_fields):
            ttk.Label(stats_frame, text=label_text).grid(
                row=i, column=0, sticky="w", pady=2
            )
            value_label = ttk.Label(stats_frame, text="-", width=18)
            value_label.grid(row=i, column=1, sticky="w", padx=(8, 0), pady=2)
            self.stat_labels[key] = value_label

        # Legend
        legend_frame = ttk.LabelFrame(main_frame, text="Legend", padding=8)
        legend_frame.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(10, 0))

        legend_items = [
            (COLOR_OPEN, "Open path"),
            (COLOR_WALL, "Wall"),
            (COLOR_START, "Start"),
            (COLOR_GOAL, "Goal"),
            (COLOR_VISITED, "Explored"),
            (COLOR_CURRENT, "Current cell"),
            (COLOR_PATH, "Final path"),
        ]
        for i, (color, text) in enumerate(legend_items):
            swatch = tk.Canvas(
                legend_frame, width=16, height=16, bg=color, highlightthickness=1
            )
            swatch.grid(row=0, column=i * 2, padx=(0, 4))
            ttk.Label(legend_frame, text=text).grid(row=0, column=i * 2 + 1, padx=(0, 12))

        # Run history for comparing algorithms on the same maze
        history_frame = ttk.LabelFrame(main_frame, text="Run History", padding=8)
        history_frame.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(10, 0))

        self.history_text = tk.Text(
            history_frame,
            height=6,
            width=80,
            state="disabled",
            font=("Courier", 10),
        )
        self.history_text.grid(row=0, column=0, sticky="ew")
        self._reset_history_display()

    def _reset_history_display(self):
        """Clear and show the history table header."""
        self.history_text.configure(state="normal")
        self.history_text.delete("1.0", tk.END)
        header = (
            f"{'Algorithm':<10} {'Found':<8} {'Path Len':<10} "
            f"{'Explored':<10} {'Time (s)':<10}\n"
        )
        self.history_text.insert("1.0", header)
        self.history_text.configure(state="disabled")

    # ------------------------------------------------------------------
    # Maze management
    # ------------------------------------------------------------------

    def generate_maze(self):
        """Create a new random maze with walls, start, and goal."""
        if self.is_running:
            return

        self.grid = [[TYPE_OPEN for _ in range(COLS)] for _ in range(ROWS)]

        for row in range(ROWS):
            for col in range(COLS):
                if (row, col) == START or (row, col) == GOAL:
                    continue
                if random.random() < WALL_PROBABILITY:
                    self.grid[row][col] = TYPE_WALL

        self.grid[START[0]][START[1]] = TYPE_START
        self.grid[GOAL[0]][GOAL[1]] = TYPE_GOAL

        self.run_history = []
        self._reset_history_display()
        self.clear_path()
        self.draw_grid()
        self.display_results(reset=True)

    def clear_path(self):
        """Clear exploration and path colors; keep the same maze walls."""
        if self.is_running:
            return

        for row in range(ROWS):
            for col in range(COLS):
                cell_type = self.grid[row][col]
                if cell_type not in (TYPE_WALL, TYPE_START, TYPE_GOAL):
                    self.grid[row][col] = TYPE_OPEN

        self.final_path = []
        self.parents = {}
        self.path_found = False
        self.path_length = 0
        self.cells_explored = 0
        self.animation_steps = []
        self.animation_index = 0
        self.draw_grid()
        self.display_results(reset=True)

    # ------------------------------------------------------------------
    # Drawing
    # ------------------------------------------------------------------

    def draw_grid(self):
        """Draw every cell on the canvas."""
        self.canvas.delete("all")
        for row in range(ROWS):
            for col in range(COLS):
                color = self._cell_type_to_color(self.grid[row][col])
                self.draw_cell(row, col, color)

    def draw_cell(self, row, col, color):
        """Draw a single cell as a colored square."""
        x1 = col * CELL_SIZE
        y1 = row * CELL_SIZE
        x2 = x1 + CELL_SIZE
        y2 = y1 + CELL_SIZE
        self.canvas.create_rectangle(x1, y1, x2, y2, fill=color, outline="gray")

    def _cell_type_to_color(self, cell_type):
        """Map a cell type constant to its display color."""
        mapping = {
            TYPE_OPEN: COLOR_OPEN,
            TYPE_WALL: COLOR_WALL,
            TYPE_START: COLOR_START,
            TYPE_GOAL: COLOR_GOAL,
        }
        return mapping.get(cell_type, COLOR_OPEN)

    # ------------------------------------------------------------------
    # Neighbor helpers
    # ------------------------------------------------------------------

    def get_neighbors(self, cell):
        """
        Return valid neighbors of a cell.
        Neighbors must be in bounds, not walls, and reachable in 4 directions.
        """
        row, col = cell
        directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]
        neighbors = []

        for dr, dc in directions:
            new_row, new_col = row + dr, col + dc
            if not is_valid_cell(new_row, new_col, ROWS, COLS):
                continue
            if self.grid[new_row][new_col] == TYPE_WALL:
                continue
            neighbors.append((new_row, new_col))

        return neighbors

    # ------------------------------------------------------------------
    # Search algorithms (compute steps without animation)
    # ------------------------------------------------------------------

    def _compute_bfs(self):
        """
        Breadth-First Search using a queue.
        Explores level by level and finds the shortest path (equal move costs).
        """
        queue = deque([START])
        visited = set()
        parents = {START: None}
        visit_order = []

        while queue:
            cell = queue.popleft()
            if cell in visited:
                continue

            visited.add(cell)
            visit_order.append(cell)

            if cell == GOAL:
                return visit_order, parents, True

            for neighbor in self.get_neighbors(cell):
                if neighbor not in visited and neighbor not in parents:
                    parents[neighbor] = cell
                    queue.append(neighbor)

        return visit_order, parents, False

    def _compute_dfs(self):
        """
        Depth-First Search using a stack (not recursion).
        Explores as far as possible before backtracking.
        """
        stack = [START]
        visited = set()
        parents = {START: None}
        visit_order = []

        while stack:
            cell = stack.pop()
            if cell in visited:
                continue

            visited.add(cell)
            visit_order.append(cell)

            if cell == GOAL:
                return visit_order, parents, True

            # Push neighbors in reverse so top-left directions are tried first
            neighbors = self.get_neighbors(cell)
            for neighbor in reversed(neighbors):
                if neighbor not in visited and neighbor not in parents:
                    parents[neighbor] = cell
                    stack.append(neighbor)

        return visit_order, parents, False

    def _compute_astar(self):
        """
        A* Search using a priority queue (heapq).
        Uses Manhattan distance as the heuristic; each move costs 1.
        """
        goal_row, goal_col = GOAL
        open_heap = []
        heapq.heappush(open_heap, (manhattan_distance(*START, goal_row, goal_col), START))

        g_score = {START: 0}
        parents = {START: None}
        closed = set()
        visit_order = []

        while open_heap:
            _, current = heapq.heappop(open_heap)

            if current in closed:
                continue

            closed.add(current)
            visit_order.append(current)

            if current == GOAL:
                return visit_order, parents, True

            current_g = g_score[current]

            for neighbor in self.get_neighbors(current):
                if neighbor in closed:
                    continue

                tentative_g = current_g + 1

                if tentative_g < g_score.get(neighbor, float("inf")):
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + manhattan_distance(
                        neighbor[0], neighbor[1], goal_row, goal_col
                    )
                    parents[neighbor] = current
                    heapq.heappush(open_heap, (f_score, neighbor))

        return visit_order, parents, False

    def reconstruct_path(self, parents):
        """Rebuild the path from start to goal using parent links."""
        if GOAL not in parents:
            return []

        path = []
        current = GOAL
        while current is not None:
            path.append(current)
            current = parents[current]

        path.reverse()
        return path

    # ------------------------------------------------------------------
    # Run controls
    # ------------------------------------------------------------------

    def _prepare_run(self, algorithm_name):
        """Clear previous exploration and disable buttons before a new run."""
        if self.is_running:
            return False

        self.clear_path()
        self.current_algorithm = algorithm_name
        self.is_running = True
        self._set_buttons_state("disabled")
        return True

    def run_bfs(self):
        """Run Breadth-First Search with animation."""
        if not self._prepare_run("BFS"):
            return
        self._start_algorithm(self._compute_bfs)

    def run_dfs(self):
        """Run Depth-First Search with animation."""
        if not self._prepare_run("DFS"):
            return
        self._start_algorithm(self._compute_dfs)

    def run_astar(self):
        """Run A* Search with animation."""
        if not self._prepare_run("A*"):
            return
        self._start_algorithm(self._compute_astar)

    def _start_algorithm(self, compute_func):
        """Execute the search algorithm, then begin step-by-step animation."""
        (visit_order, parents, found), runtime = measure_runtime(compute_func)

        self.parents = parents
        self.path_found = found
        self.cells_explored = len(visit_order)
        self.runtime = runtime
        self.final_path = self.reconstruct_path(parents) if found else []
        self.path_length = len(self.final_path) if found else 0

        # Build animation steps: each visited cell, then path cells at the end
        self.animation_steps = [("visit", cell) for cell in visit_order]
        if found:
            for cell in self.final_path:
                if cell != START and cell != GOAL:
                    self.animation_steps.append(("path", cell))

        self.animation_index = 0
        self.animate_search()

    # ------------------------------------------------------------------
    # Animation
    # ------------------------------------------------------------------

    def animate_search(self):
        """Animate one step of the search using Tkinter's after() method."""
        if self.animation_index >= len(self.animation_steps):
            self._finish_animation()
            return

        step_type, cell = self.animation_steps[self.animation_index]
        row, col = cell

        if step_type == "visit":
            if cell != START and cell != GOAL:
                self.draw_cell(row, col, COLOR_CURRENT)
                # Briefly show current cell, then mark as visited on next step
                self.root.after(
                    ANIMATION_DELAY_MS // 2,
                    lambda r=row, c=col: self.draw_cell(r, c, COLOR_VISITED),
                )
        elif step_type == "path":
            self.draw_cell(row, col, COLOR_PATH)

        self.animation_index += 1
        self.root.after(ANIMATION_DELAY_MS, self.animate_search)

    def _finish_animation(self):
        """Redraw final state and re-enable controls after animation ends."""
        # Ensure start and goal keep their colors
        self.draw_cell(START[0], START[1], COLOR_START)
        self.draw_cell(GOAL[0], GOAL[1], COLOR_GOAL)

        if self.path_found:
            for row, col in self.final_path:
                if (row, col) != START and (row, col) != GOAL:
                    self.draw_cell(row, col, COLOR_PATH)

        self.is_running = False
        self._set_buttons_state("normal")
        self.display_results()
        self._add_to_history()

    def _set_buttons_state(self, state):
        """Enable or disable all control buttons."""
        for button in self.control_buttons:
            button.configure(state=state)

    # ------------------------------------------------------------------
    # Results display
    # ------------------------------------------------------------------

    def display_results(self, reset=False):
        """Update the statistics labels with the latest run information."""
        if reset:
            self.stat_labels["algorithm"].configure(text="None")
            self.stat_labels["path_found"].configure(text="-")
            self.stat_labels["path_length"].configure(text="-")
            self.stat_labels["cells_explored"].configure(text="-")
            self.stat_labels["runtime"].configure(text="-")
            return

        found_text = "Yes" if self.path_found else "No"
        path_text = str(self.path_length) if self.path_found else "N/A"

        self.stat_labels["algorithm"].configure(text=self.current_algorithm)
        self.stat_labels["path_found"].configure(text=found_text)
        self.stat_labels["path_length"].configure(text=path_text)
        self.stat_labels["cells_explored"].configure(text=str(self.cells_explored))
        self.stat_labels["runtime"].configure(text=f"{self.runtime:.4f}")

    def _add_to_history(self):
        """Append the latest run to the history table for comparison."""
        found_text = "Yes" if self.path_found else "No"
        path_text = str(self.path_length) if self.path_found else "N/A"
        line = (
            f"{self.current_algorithm:<10} {found_text:<8} {path_text:<10} "
            f"{self.cells_explored:<10} {self.runtime:.4f}\n"
        )
        self.run_history.append(line)
        self.history_text.configure(state="normal")
        self.history_text.insert(tk.END, line)
        self.history_text.configure(state="disabled")
        self.history_text.see(tk.END)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main():
    try:
        root = tk.Tk()
        MazeSolverApp(root)
        print("Maze Solver Visualizer is open. Close the window to exit.")
        root.mainloop()
    except tk.TclError as error:
        print(f"Tkinter failed to start: {error}")
        print(
            "On macOS, avoid /usr/bin/python3. Try:\n"
            "  /Library/Frameworks/Python.framework/Versions/3.13/bin/python3 "
            "maze_solver_visualizer.py"
        )
        sys.exit(1)


if __name__ == "__main__":
    main()
