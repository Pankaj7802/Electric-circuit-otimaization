import tkinter as tk
from tkinter import messagebox, filedialog, ttk
import heapq, random, math, time

try:
    from PIL import Image, ImageGrab
    PIL_AVAILABLE = True
except Exception:
    PIL_AVAILABLE = False


# ---------------------- Dijkstra Algorithm ----------------------

def dijkstra_generator(grid, start, goal):
    """Generator-based Dijkstra that yields events for animation."""
    rows, cols = len(grid), len(grid[0])
    open_heap = []
    start_cost = grid[start[0]][start[1]]
    heapq.heappush(open_heap, (start_cost, start_cost, start))
    came_from, g_score = {}, {start: start_cost}
    closed, nodes_explored = set(), 0

    if start == goal:
        yield ('found', [start], nodes_explored)
        yield ('done', nodes_explored)
        return

    while open_heap:
        _, g, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        closed.add(current)
        nodes_explored += 1
        yield ('visit', current, nodes_explored)

        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            yield ('found', path, nodes_explored)
            yield ('done', nodes_explored)
            return

        r, c = current
        for dr, dc in ((1,0),(-1,0),(0,1),(0,-1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] != math.inf:
                tentative_g = g_score[current] + grid[nr][nc]
                neighbor = (nr, nc)
                if tentative_g < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    heapq.heappush(open_heap, (tentative_g, tentative_g, neighbor))
                    yield ('frontier', neighbor, nodes_explored)

    yield ('done', nodes_explored)


# ---------------------- GUI Application ----------------------

class CircuitGUI(tk.Tk):
    def __init__(self, rows=20, cols=25, cell_size=28):
        super().__init__()
        self.title("Electric Circuit Optimization — Dijkstra GUI")
        self.configure(bg="#f0f4f8")
        self.rows, self.cols, self.cell_size = rows, cols, cell_size
        self.canvas_width = cols * cell_size
        self.canvas_height = rows * cell_size

        self.grid_data = [[1.0 for _ in range(cols)] for _ in range(rows)]
        self.start = self.end = self.path = None
        self.nodes_explored = 0
        self._anim_gen = None
        self._anim_running = False
        self._show_weights = True

        self._rect_ids = [[None]*cols for _ in range(rows)]
        self._text_ids = [[None]*cols for _ in range(rows)]

        self._build_ui()
        self._create_canvas_cells()
        self.randomize_resistances()
        self._bind_shortcuts()

    def _build_ui(self):
        top_frame = tk.Frame(self, bg="#f0f4f8")
        top_frame.pack(side=tk.TOP, fill=tk.X, padx=10, pady=6)

        # Buttons Row
        btn_frame = tk.Frame(top_frame, bg="#f0f4f8")
        btn_frame.pack(side=tk.LEFT)
        tk.Button(btn_frame, text='Randomize (R)', command=self.randomize_resistances, width=15, bg="#3b82f6", fg="white").pack(side=tk.LEFT, padx=5)
        tk.Button(btn_frame, text='Reset (C)', command=self.reset_grid, width=10, bg="#2563eb", fg="white").pack(side=tk.LEFT, padx=5)
        tk.Button(btn_frame, text='Run Dijkstra (Space)', command=self.run_dijkstra, width=16, bg="#1d4ed8", fg="white").pack(side=tk.LEFT, padx=5)
        tk.Button(btn_frame, text='Stop', command=self.stop_dijkstra, width=8, bg="#ef4444", fg="white").pack(side=tk.LEFT, padx=5)
        tk.Button(btn_frame, text='Save Image', command=self.save_image, width=12, bg="#10b981", fg="white").pack(side=tk.LEFT, padx=5)

        # Checkbox for weights
        opt_frame = tk.Frame(top_frame, bg="#f0f4f8")
        opt_frame.pack(side=tk.RIGHT)
        self.show_weights_var = tk.BooleanVar(value=self._show_weights)
        tk.Checkbutton(opt_frame, text='Show Weights', variable=self.show_weights_var,
                       command=self.toggle_weights, bg="#f0f4f8").pack(side=tk.RIGHT)

        # Main layout frame
        main = tk.Frame(self, bg="#f0f4f8")
        main.pack(fill=tk.BOTH, expand=True, padx=10, pady=6)

        # Left Control Panel
        control_frame = tk.Frame(main, bg="#e2e8f0", relief=tk.GROOVE, bd=2)
        control_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 20), pady=10)

        tk.Label(control_frame, text='Click Mode:', bg="#e2e8f0", font=('Arial', 10, 'bold')).pack(anchor='w', padx=6, pady=(5,0))
        self.mode_var = tk.StringVar(value='obstacle')
        modes = [('Set Start (S)', 'start'), ('Set End (E)', 'end'), ('Toggle Obstacle (O)', 'obstacle')]
        for txt, val in modes:
            tk.Radiobutton(control_frame, text=txt, variable=self.mode_var, value=val,
                           bg="#e2e8f0", anchor='w').pack(anchor='w', padx=10)

        tk.Label(control_frame, text='Legend:', bg="#e2e8f0", font=('Arial', 10, 'bold')).pack(anchor='w', pady=(10, 0), padx=6)
        legend = [('white', 'Free (Wire)'), ('black', 'Obstacle'),
                  ('green', 'Start'), ('red', 'End'),
                  ('blue', 'Path'), ('#cceeff', 'Visited'), ('#fff3b0', 'Frontier')]
        for color, label in legend:
            frame = tk.Frame(control_frame, bg="#e2e8f0")
            frame.pack(anchor='w', pady=2)
            c = tk.Canvas(frame, width=18, height=12)
            c.create_rectangle(0, 0, 18, 12, fill=color, outline='gray')
            c.pack(side=tk.LEFT)
            tk.Label(frame, text=' ' + label, bg="#e2e8f0").pack(side=tk.LEFT)

        # Stats info
        self.info_var = tk.StringVar(value='Start: None  End: None  Resistance: -')
        tk.Label(control_frame, textvariable=self.info_var, wraplength=200, bg="#e2e8f0").pack(pady=6)
        self.explore_var = tk.StringVar(value='Nodes Explored: 0   Time: 0.000s')
        tk.Label(control_frame, textvariable=self.explore_var, bg="#e2e8f0").pack()

        # Right Grid Canvas (Shifted Right)
        canvas_frame = tk.Frame(main, bg="#f0f4f8")
        canvas_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(50, 20))  # ← shifted right with padding
        self.canvas = tk.Canvas(canvas_frame, width=self.canvas_width, height=self.canvas_height, bg='white', relief=tk.RIDGE, bd=2)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind('<Button-1>', self.on_canvas_click)

        # Status Bar
        self.status_var = tk.StringVar(value='Ready')
        tk.Label(self, textvariable=self.status_var, bg="#1e3a8a", fg="white", anchor='w').pack(side=tk.BOTTOM, fill=tk.X)

    def _create_canvas_cells(self):
        for r in range(self.rows):
            for c in range(self.cols):
                x1, y1 = c * self.cell_size, r * self.cell_size
                x2, y2 = x1 + self.cell_size, y1 + self.cell_size
                rect = self.canvas.create_rectangle(x1, y1, x2, y2, fill='white', outline='gray')
                txt = self.canvas.create_text(x1 + self.cell_size/2, y1 + self.cell_size/2, text='', font=("Arial", 7))
                self._rect_ids[r][c] = rect
                self._text_ids[r][c] = txt

    def _bind_shortcuts(self):
        self.bind('<r>', lambda e: self.randomize_resistances())
        self.bind('<R>', lambda e: self.randomize_resistances())
        self.bind('<c>', lambda e: self.reset_grid())
        self.bind('<C>', lambda e: self.reset_grid())
        self.bind('<s>', lambda e: self.mode_var.set('start'))
        self.bind('<S>', lambda e: self.mode_var.set('start'))
        self.bind('<e>', lambda e: self.mode_var.set('end'))
        self.bind('<E>', lambda e: self.mode_var.set('end'))
        self.bind('<o>', lambda e: self.mode_var.set('obstacle'))
        self.bind('<O>', lambda e: self.mode_var.set('obstacle'))
        self.bind('<space>', lambda e: self.run_dijkstra())

    # ---------------------- Core Functionalities ----------------------

    def on_canvas_click(self, event):
        c, r = int(event.x // self.cell_size), int(event.y // self.cell_size)
        if not (0 <= r < self.rows and 0 <= c < self.cols):
            return
        mode = self.mode_var.get()
        if mode == 'start':
            self.start = (r, c)
            if self.start == self.end: self.end = None
        elif mode == 'end':
            self.end = (r, c)
            if self.end == self.start: self.start = None
        else:
            self.grid_data[r][c] = math.inf if self.grid_data[r][c] != math.inf else round(random.uniform(1.0, 12.0), 1)
        self.path = None
        self.update_info()
        self.draw_grid()

    def draw_grid(self):
        for r in range(self.rows):
            for c in range(self.cols):
                val = self.grid_data[r][c]
                color = 'black' if val == math.inf else 'white'
                self.canvas.itemconfig(self._rect_ids[r][c], fill=color)
                self.canvas.itemconfig(self._text_ids[r][c], text=f"{val:.1f}" if self._show_weights and val != math.inf else "")
        if self.start: self.canvas.itemconfig(self._rect_ids[self.start[0]][self.start[1]], fill='green')
        if self.end: self.canvas.itemconfig(self._rect_ids[self.end[0]][self.end[1]], fill='red')
        if self.path:
            for node in self.path:
                if node not in (self.start, self.end):
                    self.canvas.itemconfig(self._rect_ids[node[0]][node[1]], fill='blue')

    def randomize_resistances(self):
        for r in range(self.rows):
            for c in range(self.cols):
                self.grid_data[r][c] = math.inf if random.random() < 0.08 else round(random.uniform(1.0, 12.0), 1)
        self.start = self.end = self.path = None
        self.update_info()
        self.draw_grid()
        self.status_var.set("Randomized resistances.")

    def reset_grid(self):
        for r in range(self.rows):
            for c in range(self.cols):
                self.grid_data[r][c] = 1.0
        self.start = self.end = self.path = None
        self.update_info()
        self.draw_grid()
        self.status_var.set("Grid reset.")

    def toggle_weights(self):
        self._show_weights = bool(self.show_weights_var.get())
        self.draw_grid()

    def update_info(self, total_res=None):
        s = f"Start: {self.start}  End: {self.end}  Resistance: "
        s += f"{total_res:.2f}" if total_res is not None else "-"
        self.info_var.set(s)

    # ---------------------- Animation ----------------------

    def run_dijkstra(self):
        if not self.start or not self.end:
            messagebox.showwarning("Missing Points", "Please set both Start and End points before running.")
            return
        self._anim_gen = dijkstra_generator(self.grid_data, self.start, self.end)
        self._anim_running = True
        self._start_time = time.time()
        self.path = None
        self.status_var.set("Running Dijkstra...")
        self._animate_step()

    def _animate_step(self):
        if not self._anim_running or self._anim_gen is None: return
        try:
            for _ in range(10):
                ev = next(self._anim_gen)
                tag = ev[0]
                if tag == 'visit':
                    node, _ = ev[1], ev[2]
                    if node not in (self.start, self.end): self._color_cell_direct(node, '#cceeff')
                elif tag == 'frontier':
                    node, _ = ev[1], ev[2]
                    if node not in (self.start, self.end): self._color_cell_direct(node, '#fff3b0')
                elif tag == 'found':
                    path, nodes = ev[1], ev[2]
                    self.path = path
                    for p in path:
                        if p not in (self.start, self.end): self._color_cell_direct(p, 'blue')
                    total_res = sum(self.grid_data[r][c] for r, c in path)
                    elapsed = time.time() - self._start_time
                    self.update_info(total_res)
                    self.explore_var.set(f"Nodes: {nodes}  Time: {elapsed:.3f}s")
                    self.status_var.set("Path found.")
                    self._anim_running = False
                    return
            self.after(25, self._animate_step)
        except StopIteration:
            self._anim_running = False

    def _color_cell_direct(self, pos, color):
        r, c = pos
        self.canvas.itemconfig(self._rect_ids[r][c], fill=color)

    def stop_dijkstra(self):
        self._anim_running = False
        self.status_var.set("Stopped.")

    def save_image(self):
        path = filedialog.asksaveasfilename(defaultextension='.png', filetypes=[('PNG Image', '.png')])
        if not path: return
        try:
            if PIL_AVAILABLE:
                self.update()
                x = self.winfo_rootx() + self.canvas.winfo_x()
                y = self.winfo_rooty() + self.canvas.winfo_y()
                x1, y1 = x + self.canvas.winfo_width(), y + self.canvas.winfo_height()
                img = ImageGrab.grab(bbox=(x, y, x1, y1))
                img.save(path)
                messagebox.showinfo('Saved', f'Saved to {path}')
        except Exception as e:
            messagebox.showerror('Error', str(e))


# ---------------------- Run ----------------------

if __name__ == '__main__':
    app = CircuitGUI(rows=25, cols=35, cell_size=24)
    app.mainloop()


