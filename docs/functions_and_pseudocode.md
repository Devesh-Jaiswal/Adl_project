# Functions, Pseudocode & Execution Flow

This document provides a deep dive into every function in the PathEval data generation pipeline, with pseudocode and execution flow explanations.

---

## Table of Contents

1. [Pipeline Overview](#pipeline-overview)
2. [GeneratePaths.cpp — Path Planning](#generatepathscpp)
3. [generate_paths.py — Batch Orchestrator](#generate_pathspy)
4. [generate_samples.py — Pair Construction & Annotation](#generate_samplespy)
5. [helpers.py — Metric Computation](#helperspy)
6. [generate_image.py — Visualization](#generate_imagepy)

---

## Pipeline Overview

```
Environment Files (.txt)
        │
        ▼
┌─────────────────────┐
│  GeneratePaths.cpp   │  ← C++ binary using OMPL
│  (RRT / PRM solver)  │
└─────────┬───────────┘
          │  Produces: paths-rrt/<env>.txt
          ▼
┌─────────────────────┐
│ generate_samples.py  │  ← Python
│ (Pair + Annotate)    │
└─────────┬───────────┘
          │  Produces: <output>/<env>.json
          ▼
┌─────────────────────┐
│  generate_image.py   │  ← Python
│ (2D + 3D rendering)  │
└─────────────────────┘
   Produces: <output>/images/<env>_2D_<id>.png
             <output>/images/<env>_3D_<id>.png
```

---

## GeneratePaths.cpp

### `isPointInObstacle(x, y, obstacles)`

Checks whether a point lies inside any obstacle polygon.

```
FUNCTION isPointInObstacle(x, y, obstacles):
    FOR each polygon in obstacles:
        inside ← false
        FOR each edge (i, j) of polygon:
            IF ray from (x, y) going right crosses edge (i, j):
                inside ← NOT inside
        IF inside:
            RETURN true
    RETURN false
```

**Algorithm:** Ray-casting — cast a horizontal ray from the query point. If it crosses an odd number of edges, the point is inside.

---

### `planRRT(radius)` / `planPRM(radius)`

```
FUNCTION planRRT(radius):
    1. Define SE(2) state space with bounds [-100, 100]
    2. Set start = (-36.6031, -36.4332) and goal = (36.0982, 36.363)
    3. Define validity checker:
       - Robot (circle of given radius) must be within [-40, 40] bounds
       - Sample 20 points on robot circumference; none may be inside obstacles
    4. Create RRT planner with 0.003 resolution
    5. Attempt to solve within 26 seconds
    6. If solution found:
       a. Simplify the path (remove redundant waypoints)
       b. Store (x, y) coordinates in rrtPath
    7. Print solution or "No solution found"
```

**Key difference RRT vs PRM:**
- **RRT** builds a single tree from start, extending toward random samples → good for single-query problems
- **PRM** builds a roadmap graph first, then queries it → good for multi-query problems

---

### `main()`

```
FUNCTION main(argc, argv):
    1. Parse arguments: environment_file, algorithm
    2. Load obstacles from file
    3. Set arena boundaries to [-40, 40] × [-40, 40]
    4. Generate random robot radius ∈ [0.5, 1.5]
    5. Run planRRT() or planPRM()
    6. Append solution to paths-<algo>/<filename>:
       - '@' separator
       - (x, y) waypoints, one per line
       - "Robot Radius: <value>"
```

---

## generate_paths.py

### Main Execution

```
FUNCTION main():
    1. Parse: n_samples, start_id, end_id, algorithm
    2. List all files in data/
    3. FOR each file in files[start_id:end_id]:
       a. Create output directory paths-<algo>/ if needed
       b. Check if paths already exist → resume from last completed sample
       c. FOR i = already_done TO n_samples:
          - Run: ./GeneratePaths <file_path> <algorithm>
          - Log success/failure to progress file
```

**Purpose:** Orchestrates running the C++ binary on many environment files. Supports batching (parallel ranges) and resumption.

---

## generate_samples.py

### `read_data(filename)`

```
FUNCTION read_data(filename):
    1. Read file, split by '@' separator
    2. FOR each path string:
       a. Parse each line as (x, y) coordinates
       b. Skip metadata lines (e.g., "Robot Radius: ...")
       c. Validate: last point must be within 1.5 units of goal (36.0982, 36.363)
       d. If valid, add to paths list
    3. RETURN list of valid paths
```

---

### `build_pairs(root, file, num_pairs)`

This is the most complex function. It selects diverse path pairs for evaluation.

```
FUNCTION build_pairs(root, file, num_pairs):
    1. Read all valid paths from the file
    2. FOR each path:
       - Compute 7 quality metrics (clearance, length, smoothness, etc.)
    3. IF fewer than 2 valid paths → RETURN None

    4. NORMALIZE all metrics to [0, 1] using MinMaxScaler
       (prevents large-valued metrics from dominating)

    5. Compute pairwise Euclidean distances in normalized metric space
       - Creates an N×N distance matrix

    6. SORT all (i, j) pairs by distance DESCENDING (most different first)

    7. GREEDY SELECTION:
       selected ← empty set
       FOR each (i, j) in sorted order:
           IF neither i nor j is already selected:
               Add both to selected
           IF enough pairs selected → BREAK

    8. BUILD output: pair Path 1 with Path 2, include metrics and coordinates
    9. RETURN list of pair dictionaries
```

**Why this approach?** Maximizing metric dissimilarity ensures that paired paths represent genuinely different trade-offs (e.g., one short but bumpy, another long but smooth). This makes the evaluation task more meaningful.

---

### Main Execution — Scenario Annotation

```
FOR each environment file:
    pairs ← build_pairs(file, num_pairs=6)
    FOR each pair (P1, P2):
        FOR each scenario in Scenarios.xlsx:
            p1_wins ← []    (metrics where P1 is better)
            p2_wins ← []    (metrics where P2 is better)

            FOR each metric with non-zero preference:
                IF |P1.metric - P2.metric| < threshold:
                    SKIP (difference too small)
                IF preference == -1 (prefer lower):
                    Lower value wins
                IF preference == +1 (prefer higher):
                    Higher value wins

            ANNOTATE:
                IF only P1 wins → label "Path 1"
                IF only P2 wins → label "Path 2"
                IF conflict     → label "Unresolved" (skip)

    SAVE annotated samples to <output_dir>/<env>.json
```

**Scenarios:** Each scenario in `Scenarios.xlsx` represents a real-world context (e.g., "large truck navigating traffic" prefers few sharp turns). The metric preferences (+1/-1/0) encode what matters in that context.

---

## helpers.py

### `euclidean_distance(p1, p2)`

```
RETURN √((p1.x - p2.x)² + (p1.y - p2.y)²)
```

### `point_to_polygon_distance(point, polygon)`

```
RETURN Shapely's minimum distance from point to polygon boundary
```

### `parse_obstacles(file)`

```
FUNCTION parse_obstacles(file):
    1. Read file: line 1 = polygon count, line 2 = flattened vertex data
    2. FOR each polygon:
       - Read vertex count, then (x, y) pairs
    3. RETURN list of polygon vertex lists
```

### `calculate_clearance_metrics(path, polygons)`

```
FUNCTION calculate_clearance_metrics(path, polygons):
    min_clearance ← ∞
    max_clearance ← 0
    total ← 0
    FOR each point in path:
        d ← min distance to any polygon (via point_to_polygon_distance)
        min_clearance ← min(min_clearance, d)
        max_clearance ← max(max_clearance, d)
        total ← total + d
    avg_clearance ← total / |path|
    RETURN (min_clearance, max_clearance, avg_clearance)
```

### `calculate_metrics(path, polygons)`

```
FUNCTION calculate_metrics(path, polygons):
    total_length ← 0
    smoothness ← 0
    sharp_turns ← 0
    max_angle ← 0

    FOR i = 1 to |path|-1:
        total_length += distance(path[i-1], path[i])

        IF i > 1:  (need 3 points for angle)
            v1 ← normalize(path[i-1] - path[i-2])   # incoming
            v2 ← normalize(path[i] - path[i-1])     # outgoing
            angle ← arccos(clip(dot(v1, v2), -1, 1))
            smoothness += angle
            IF angle > 90° → sharp_turns++
            max_angle ← max(max_angle, angle)

    (min_c, max_c, avg_c) ← calculate_clearance_metrics(path, polygons)

    RETURN {min_clearance, max_clearance, avg_clearance,
            path_length, smoothness, sharp_turns, max_angle}
```

---

## generate_image.py

### `generate_2D_image(data_file, id, path, output_dir)`

```
FUNCTION generate_2D_image(...):
    1. Clear matplotlib figure
    2. Parse obstacles from environment file
    3. Plot start (red dot) and goal (blue dot)
    4. FOR each obstacle polygon:
       - Draw filled black shape
    5. Plot path as red line
    6. Set axis limits [-40, 40], draw border, hide axes
    7. Save as PNG to <output_dir>/images/<env>_2D_<id>.png
```

### `generate_3D_image(data_file, id, path, output_dir)`

```
FUNCTION generate_3D_image(...):
    1. Initialize pygame window + OpenGL context
    2. Set up perspective camera (looking down at 55° from y=-70)
    3. Load obstacle texture from PPM file
    4. Clear buffers, position camera with gluLookAt
    5. Draw scene layers:
       a. Gray floor plane (z=0)
       b. Extruded obstacle polygons (z=0 to z=2)
       c. Boundary walls around arena
       d. Path as red line strip (z=0.03, slightly above floor)
       e. Start/goal circles
    6. Capture framebuffer → save as PNG
    7. Quit pygame
```

### `draw_extruded_polygons(polygons, height, texture_id)`

```
FOR each polygon:
    1. Draw SIDE WALLS: GL_QUAD_STRIP connecting
       bottom vertices (z=0) to top vertices (z=height)
    2. Draw TOP FACE: GLU tessellation to handle
       potentially concave polygons correctly
```

**Why tessellation?** Simple GL_POLYGON can't correctly render concave polygons. GLU tessellation decomposes them into triangles first.
