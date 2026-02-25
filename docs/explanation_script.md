# PathEval — 30-Minute Explanation Script

> This is a word-for-word script you can use to explain the entire PathEval data generation pipeline. Estimated delivery time: 28–32 minutes. Sections are marked with timestamps.

---

## [0:00 – 2:00] Introduction & Motivation

"So the project I'm going to walk you through is called **PathEval**. It's a data generation pipeline for robot path planning evaluation.

Here's the core question we're trying to answer: **Given two different paths a robot could take through an obstacle-filled environment, which one is better?**

Now, 'better' depends on context. If you're driving a large truck through traffic, you want smooth paths with no sharp turns. If you're flying a rescue drone through a burning building, you want maximum distance from walls. The same pair of paths could have a different 'winner' depending on the scenario.

The goal of this project is to **generate a dataset** of path pairs, each annotated with a scenario and a label saying which path is better under that scenario. This dataset can then be used to train or evaluate AI models on path quality judgement.

So this is NOT an AI model — it's the **data factory** that produces training examples for one."

---

## [2:00 – 5:00] High-Level Architecture

"The pipeline has three major stages. Let me draw this out.

**Stage 1: Path Generation** — We have a C++ program that uses a library called OMPL to solve motion planning problems. Given an environment full of obstacles, it finds paths from a start point to a goal point using algorithms like RRT or PRM. We run this hundreds of times per environment to get diverse paths.

**Stage 2: Pair Construction & Annotation** — A Python script takes all those generated paths, computes quality metrics for each one — things like how close it gets to obstacles, how long it is, how smooth it is — then selects diverse pairs and labels them under different scenarios.

**Stage 3: Visualization** — Another Python script generates 2D top-down views and 3D perspective renders of each path, so humans can also visually inspect the results.

The data flow is:

```
Environment files → C++ solver → raw paths → Python pairing → annotated JSON → Python renderer → PNG images
```

Each stage produces files that the next stage consumes. Let's go through each one in detail."

---

## [5:00 – 8:00] The Input: Environment Files

"Let's start with what the input looks like. Every environment is stored as a simple text file in the `data/` folder.

The format is straightforward:
- Line 1: The number of obstacle polygons
- Line 2 onwards: For each polygon, the number of vertices followed by their (x, y) coordinates

Here's what parsing that looks like in code:

```python
def parse_obstacles(obstacle_file):
    lines = open(obstacle_file).read().strip().split('\n')
    n_polygons = int(lines[0])
    polygon_data = lines[1].split()
    
    polygons = []
    index = 0
    for _ in range(n_polygons):
        n_points = int(polygon_data[index])
        index += 1
        points = [
            (float(polygon_data[index + i*2]),
             float(polygon_data[index + i*2 + 1]))
            for i in range(n_points)
        ]
        polygons.append(points)
        index += 2 * n_points
    return polygons
```

All environments share the same arena — an 80×80 unit square from (-40, -40) to (40, 40). The start position is always at the bottom-left at (-36.6, -36.4), and the goal is at the top-right at (36.1, 36.4).

What changes between environments is the **obstacle layout** — different shapes, sizes, positions, and counts. The filenames indicate the type — for example, `SceneRings_Gap8_14Obstacles.txt` is a ring pattern with 14 obstacles.

We also have a file called `Scenarios.xlsx` which defines 15 real-world scenarios. Each scenario is a description like 'A large truck navigating heavy traffic' paired with metric preferences — for each of the 7 metrics, it says whether lower is better (-1), higher is better (+1), or it doesn't matter (0)."

---

## [8:00 – 16:00] Stage 1: Path Planning with OMPL (GeneratePaths.cpp)

"Now let's get into the core algorithm — the C++ path planner. This is the most algorithmically dense part, so I'll go through it carefully.

### What is OMPL?

OMPL stands for the Open Motion Planning Library. It's a well-established robotics library from Rice University that implements dozens of sampling-based planning algorithms. We use two: **RRT** and **PRM**.

### The RRT Algorithm — Step by Step

RRT stands for **Rapidly-exploring Random Tree**. Here's the pseudocode:

```
ALGORITHM RRT(start, goal, obstacles, max_time):
    tree ← {start}              # Initialize tree with just the start node
    
    WHILE elapsed_time < max_time:
        x_rand ← RANDOM_POINT()             # 1. Sample a random point in space
        x_near ← NEAREST(tree, x_rand)      # 2. Find closest node in tree
        x_new  ← STEER(x_near, x_rand, Δ)  # 3. Step toward random point by Δ
        
        IF COLLISION_FREE(x_near, x_new):    # 4. Check if edge is valid
            tree.ADD_EDGE(x_near → x_new)    # 5. Add new node and edge
            
            IF DISTANCE(x_new, goal) < ε:    # 6. Check if we reached the goal
                RETURN EXTRACT_PATH(tree, start, x_new)
    
    RETURN FAILURE
```

Let me walk through why each step matters:

**Step 1 — Random Sampling:** We pick a completely random point in the space. This is what makes RRT exploratory — it doesn't follow a fixed strategy, it randomly probes the environment. Over many iterations, this naturally explores the reachable space because...

**Step 2 — Nearest Neighbour:** We find the node in our existing tree that's closest to the random sample. This is the key property — nodes in sparsely explored regions of space are more likely to be the nearest neighbour of a random sample, so the tree grows preferentially toward unexplored areas.

**Step 3 — Steering:** We don't jump directly to the random point. We take a fixed step Δ from the nearest node *toward* the random point. This keeps the tree edges short and manageable.

**Step 4 — Collision Checking:** Before adding the new edge, we verify it doesn't pass through any obstacle. This is where the geometry comes in.

Here's how our collision checking works in C++:

```cpp
// A state is valid if no point on the robot's circumference
// intersects any obstacle
ss->setStateValidityChecker([&](const ob::State *state) {
    double x = state->as<ob::SE2StateSpace::StateType>()->getX();
    double y = state->as<ob::SE2StateSpace::StateType>()->getY();

    // Check: robot must fit inside arena boundaries
    if (x - robotRadius < -40 || x + robotRadius > 40 ||
        y - robotRadius < -40 || y + robotRadius > 40)
        return false;

    // Check 20 points around robot's circumference
    for (int i = 0; i < 20; ++i) {
        double angle = 2 * M_PI * i / 20;
        double check_x = x + robotRadius * cos(angle);
        double check_y = y + robotRadius * sin(angle);
        if (isPointInObstacle(check_x, check_y, obstacles))
            return false;   // Collision!
    }
    return true;  // All clear
});
```

Notice we don't just check the center of the robot — we sample 20 points around its circular boundary. A point might be clear, but the robot's body could still clip an obstacle.

### The Ray-Casting Algorithm

The `isPointInObstacle` function uses the **ray-casting algorithm** to test if a point is inside a polygon:

```
ALGORITHM RAY_CAST(point, polygon):
    inside ← false
    FOR each edge (vertex_i, vertex_j) of polygon:
        IF horizontal ray from point crosses this edge:
            inside ← NOT inside
    RETURN inside
```

The idea is simple: cast a ray from the point going right (positive x direction) and count how many polygon edges it crosses. If the count is **odd**, the point is inside. If **even**, it's outside.

```
    ─────── Ray ────────→
    
    Point OUTSIDE:          Point INSIDE:
    ● ──── │ ──── │ ───→    ● ──── │ ───→
           ×      ×                ×
    Crossings: 2 (even)     Crossings: 1 (odd)
    → OUTSIDE ✓             → INSIDE ✓
```

Here's the C++ implementation:

```cpp
bool isPointInObstacle(double x, double y,
                       const std::vector<Polygon> &obstacles) {
    for (const auto &polygon : obstacles) {
        int n = polygon.vertices.size();
        bool inside = false;
        for (int i = 0, j = n - 1; i < n; j = i++) {
            auto [xi, yi] = polygon.vertices[i];
            auto [xj, yj] = polygon.vertices[j];
            // Does horizontal ray from (x,y) cross edge (i,j)?
            if (((yi > y) != (yj > y)) &&
                (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) {
                inside = !inside;
            }
        }
        if (inside) return true;
    }
    return false;
}
```

### RRT vs PRM

Let me also briefly explain PRM for contrast:

```
ALGORITHM PRM(start, goal, obstacles):
    Phase 1 — BUILD ROADMAP:
        samples ← GENERATE_N_RANDOM_VALID_POINTS()
        FOR each pair of nearby samples (s1, s2):
            IF COLLISION_FREE(s1, s2):
                graph.ADD_EDGE(s1, s2)
    
    Phase 2 — QUERY:
        CONNECT start and goal to nearest roadmap nodes
        RETURN SHORTEST_PATH(graph, start, goal)
```

| Feature | RRT | PRM |
|---|---|---|
| Strategy | Grow tree from start | Build roadmap, then query |
| Best for | Single start-goal | Multiple queries in same env |
| Explores | Incrementally from start | Entire space uniformly |
| Deterministic? | No (random sampling) | No |

### Path Simplification

After OMPL finds a path, it's often jagged with unnecessary waypoints. OMPL's `simplifySolution()` post-processes it:

```cpp
ss->simplifySolution();  // Remove redundant intermediate waypoints
```

This reduces, say, 35 waypoints down to 13, keeping only the essential ones that define the path shape.

### Robot Radius Randomization

One deliberate design choice — we randomize the robot radius between 0.5 and 1.5 for each run:

```cpp
std::uniform_real_distribution<> dis(0.5, 1.5);
double robotRadius = dis(gen);
```

A fat robot (r=1.5) must take wider turns and stay farther from walls, producing very different paths from a thin one (r=0.5). This is how we get path diversity from the same environment."

---

## [16:00 – 22:00] Stage 2: Pair Construction & Annotation (generate_samples.py)

"This is the most intellectually interesting part of the pipeline. We have raw paths; now we need to turn them into evaluation samples.

### Step 1: Reading and Validating Paths

First, we read all the paths from the output files:

```python
def read_data(filename):
    paths_str = open(filename).read().split('@')
    goal = (36.0982, 36.363)
    paths = []

    for path in paths_str:
        pp = []
        for line in path.split('\n'):
            coords = line.split(' ')
            if len(coords) >= 2 and 'Robot' not in coords[0]:
                pp.append((float(coords[0]), float(coords[1])))
        
        # Validate: did the path actually reach the goal?
        if pp and abs(pp[-1][0] - goal[0]) < 1.5 \
             and abs(pp[-1][1] - goal[1]) < 1.5:
            paths.append(pp)
    
    return paths
```

Not every OMPL run produces a usable path — the solver might time out, or the path might not reach the goal. We only keep paths whose final point is within 1.5 units of the target.

### Step 2: Computing Quality Metrics

For each valid path, we compute 7 quality metrics. Here's the pseudocode for the master metric function:

```
FUNCTION calculate_metrics(path, obstacles):
    total_length ← 0
    smoothness  ← 0
    sharp_turns ← 0
    max_angle   ← 0

    FOR i = 1 TO |path| - 1:
        # Path length: sum of all segment distances
        total_length += euclidean_distance(path[i-1], path[i])

        # Turning angle: need 3 consecutive points
        IF i > 1:
            v1 ← normalize(path[i-1] - path[i-2])    # incoming direction
            v2 ← normalize(path[i]   - path[i-1])    # outgoing direction
            angle ← arccos(clip(dot(v1, v2), -1, 1))  # angle between them
            
            smoothness += angle
            IF angle > 90° THEN sharp_turns += 1
            max_angle ← max(max_angle, angle)

    # Clearance: distance from each path point to nearest obstacle
    FOR each point in path:
        min_dist ← min distance to any polygon boundary
        Track min, max, and average across all points

    RETURN {min_clearance, max_clearance, avg_clearance,
            path_length, smoothness, sharp_turns, max_angle}
```

And the actual Python code for the turning angle calculation:

```python
# Incoming and outgoing direction vectors
v1 = np.array(path[i-1]) - np.array(path[i-2])
v2 = np.array(path[i])   - np.array(path[i-1])

# Normalize to unit vectors
v1 /= np.linalg.norm(v1)
v2 /= np.linalg.norm(v2)

# Angle between them (clip prevents arccos domain errors)
angle = np.arccos(np.clip(np.dot(v1, v2), -1.0, 1.0))
angle_deg = np.degrees(angle)
```

The dot product of two unit vectors gives the cosine of the angle between them. When the vectors point in the same direction, dot = 1 and angle = 0° (no turn). When perpendicular, dot = 0 and angle = 90°. When opposite, dot = -1 and angle = 180° (complete reversal).

### Step 3: Selecting Diverse Pairs

This is the cleverest part. Here's the full pseudocode:

```
FUNCTION build_pairs(paths, num_pairs):
    # 1. Compute metrics for every path
    metrics[i] ← calculate_metrics(paths[i]) for each path i

    # 2. Normalize all metrics to [0, 1]
    #    Without this, path_length (~100) would dominate
    #    sharp_turns (~3) in distance calculations
    normalized ← MinMaxScaler().fit_transform(metrics)

    # 3. Compute pairwise distances in 7D metric space
    #    Two paths far apart = very different quality profiles
    dist_matrix ← squareform(pdist(normalized, 'euclidean'))

    # 4. Sort all (i, j) pairs by distance DESCENDING
    sorted_pairs ← sort dist_matrix entries from largest to smallest

    # 5. Greedy selection — no path reuse
    selected ← ∅
    FOR each (i, j) in sorted_pairs:
        IF i ∉ selected AND j ∉ selected:
            selected ← selected ∪ {i, j}
        IF |selected| ≥ 2 × num_pairs:
            BREAK

    RETURN paired entries from selected
```

And the key Python code:

```python
# Normalize metrics — critical for fair distance comparison
scaler = MinMaxScaler()
data_normalized = scaler.fit_transform(data)

# Compute N×N distance matrix
pairwise_distances = squareform(pdist(data_normalized, 'euclidean'))

# Sort all pairs by distance (most different first)
sorted_indices = np.argsort(-pairwise_distances, axis=None)
row_indices, col_indices = np.unravel_index(
    sorted_indices, pairwise_distances.shape
)

# Greedy: pick most different pair, then next most different
# ensuring no path is reused
selected_paths = set()
for r, c in zip(row_indices, col_indices):
    if r not in selected_paths and c not in selected_paths:
        selected_indices.extend([r, c])
        selected_paths.update([r, c])
    if len(selected_indices) >= num_paths:
        break
```

**Why this approach?** Imagine a 2D scatter plot where the X-axis is path length and Y-axis is smoothness. One path might be short but bumpy (bottom-right), another long but smooth (top-left). By maximizing distance in metric space, we guarantee pairs that represent genuinely different trade-offs.

### Step 4: Scenario-Based Annotation

Now for each pair (Path 1, Path 2), we evaluate it under every scenario:

```
FUNCTION annotate(pair, scenario):
    p1_wins ← []     # Metrics where Path 1 is better
    p2_wins ← []     # Metrics where Path 2 is better

    FOR each metric WHERE scenario.preference ≠ 0:
        diff ← |P1.metric - P2.metric|
        IF diff < threshold[metric]:
            CONTINUE      # Difference too small — skip

        IF scenario.preference = -1:     # Lower is better
            winner ← path with LOWER value
        ELSE IF scenario.preference = +1: # Higher is better
            winner ← path with HIGHER value
        
        Add metric to winner's win list

    # Decision: all decided metrics must agree
    IF p2_wins = ∅ AND p1_wins ≠ ∅:  label ← 'Path 1'
    IF p1_wins = ∅ AND p2_wins ≠ ∅:  label ← 'Path 2'
    IF conflict (both have wins):      label ← 'Unresolved' → SKIP
```

The thresholds (from `params.txt`) prevent trivially small differences from affecting the annotation. If two paths differ in length by only 0.3 units, that's within noise — we don't count it.

Example: Scenario says 'large truck in traffic' with preferences sharp_turns: -1, smoothness: -1. If Path 1 has 2 sharp turns and Path 2 has 5, and Path 1 has smoothness 45° and Path 2 has 120°, then Path 1 wins on both metrics → label is 'Path 1'. But if Path 1 had fewer sharp turns but worse smoothness, that's a conflict → 'Unresolved' → skip."

---

## [22:00 – 26:00] Stage 3: Visualization (generate_image.py)

"The last stage generates visual representations of the paths.

### 2D Images (Matplotlib)

The 2D renderer creates a simple top-down view. Here's the pseudocode:

```
FUNCTION generate_2D_image(environment, path, output_dir):
    1. Parse obstacle polygons from environment file
    2. FOR each polygon:
         plt.fill(x_coords, y_coords, color='black')
    3. Plot path as red line:
         plt.plot(path_x, path_y, color='red')
    4. Mark start (red dot) and goal (blue dot)
    5. Set axis limits [-40, 40], hide axis labels
    6. Save as PNG
```

```python
# Draw each obstacle as a filled black polygon
for polygon in polygons:
    x_coords = [v[0] for v in polygon] + [polygon[0][0]]
    y_coords = [v[1] for v in polygon] + [polygon[0][1]]
    plt.fill(x_coords, y_coords, color='black')

# Draw the path
path_x, path_y = zip(*path_coordinates)
plt.plot(path_x, path_y, color='red', linewidth=2)
```

### 3D Images (Pygame + OpenGL)

The 3D renderer creates perspective views. The process:

```
FUNCTION generate_3D_image(environment, path, output_dir):
    1. Initialize pygame window + OpenGL context
    2. Set perspective camera (looking down at ~55° angle)
    3. gluLookAt(eye=[0, -70, 55], center=[0, 0, -10])
    4. Draw layers:
       a. Gray floor plane at z=0
       b. Extruded obstacles (z=0 to z=2) with texture
       c. Boundary walls around arena
       d. Path as red line at z=0.03
       e. Start/goal circle markers
    5. Capture framebuffer → save PNG
    6. Quit pygame
```

The obstacle extrusion is interesting — we take 2D polygons and make them 3D:

```python
# Side walls: quad strip connecting bottom (z=0) to top (z=height)
glBegin(GL_QUAD_STRIP)
for (x, y) in polygon:
    glVertex3f(x, y, 0.0)       # Bottom edge
    glVertex3f(x, y, height)    # Top edge
glEnd()

# Top face: GLU tessellation (handles concave polygons)
tess = gluNewTess()
gluTessBeginPolygon(tess, None)
for (x, y) in polygon:
    gluTessVertex(tess, (x, y, height), (x, y, height))
gluTessEndPolygon(tess)
```

We use GLU tessellation for the top face because OpenGL's basic `GL_POLYGON` can't correctly render concave shapes — it would produce visual artifacts. The tessellator decomposes concave polygons into triangles first."

---

## [26:00 – 28:00] Helper Functions & Libraries

"Let me quickly go through the supporting libraries:

On the C++ side:
- **OMPL** provides the planning algorithms (RRT, PRM) and state space framework
- **Boost** is a dependency of OMPL for serialization and filesystem operations

On the Python side:
- **NumPy** — vector math: `np.dot()`, `np.arccos()`, `np.linalg.norm()`
- **Pandas** — reads `Scenarios.xlsx` via `pd.read_excel()`
- **Shapely** — geometric distance: `Point(x,y).distance(Polygon(...))`
- **Scikit-learn** — `MinMaxScaler` normalizes metrics to [0,1]
- **SciPy** — `pdist` + `squareform` for the pairwise distance matrix
- **Matplotlib** — 2D image rendering
- **Pygame + PyOpenGL** — 3D window management + OpenGL rendering
- **Pillow** — texture loading + framebuffer capture to PNG"

---

## [28:00 – 30:00] Putting It All Together

"So to summarize the entire flow:

1. We start with environment files containing obstacle polygons in an 80×80 arena.

2. The C++ solver, powered by OMPL, uses **RRT** — sampling random points, growing a tree from start, checking collisions with ray-casting — to find multiple paths per environment. Random robot radii create diversity.

3. The Python pairing script computes **7 quality metrics** per path, normalizes them, computes pairwise distances in metric space, and greedily selects the most diverse pairs. Then for each of 15 scenarios, it compares the paired paths and labels a winner.

4. The visualization script renders 2D and 3D images of every path.

To run the whole thing yourself, it's two commands:

```bash
bash generate_paths.sh 10 0 5 RRT    # Generate paths
bash construct_samples.sh output      # Pair, annotate, render
```

Any questions?"

---

## Quick Reference: File → Purpose

| File | One-Liner |
|---|---|
| `data/*.txt` | Input: obstacle polygon coordinates |
| `Scenarios.xlsx` | Input: 15 real-world scenario definitions |
| `GeneratePaths.cpp` | Solve paths using OMPL (RRT/PRM) |
| `generate_paths.py` | Orchestrate C++ solver across environments |
| `generate_samples.py` | Pair paths + annotate with scenarios |
| `helpers.py` | Compute the 7 quality metrics |
| `generate_image.py` | Render 2D/3D images |
| `construct_samples.sh` | Run pairing + imaging in one command |
| `generate_paths.sh` | Compile C++ + run path generation |
