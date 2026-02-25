# Presentation Guide: Explaining the PathEval Data Generation Pipeline

Use this guide to structure your explanation of the project to someone else. It provides a recommended order of explanation, key diagrams to draw, and talking points for each section.

---

## Recommended Explanation Order

```
1. Problem Statement    — What problem does this solve?
2. High-Level Pipeline  — What are the major stages?
3. Environment Setup    — What does the input look like?
4. Path Planning        — How does the C++ solver work?
5. Pair Construction    — How are paths compared?
6. Scenario Annotation  — How are paths labelled?
7. Visualization        — How are results displayed?
8. Demo / Output        — Show real outputs
```

---

## 1. Problem Statement (2 minutes)

**What to say:**
> "PathEval is a dataset for evaluating whether AI models can judge which of two robot paths is better, given a specific real-world scenario. For example, a large truck needs smooth paths, while a fire rescue robot needs to maximize distance from obstacles."

**Key point:** This is a *dataset generation* pipeline, not a model/AI itself. It produces training data for future AI evaluation.

---

## 2. High-Level Pipeline Diagram (3 minutes)

**Draw this flowchart:**

```mermaid
flowchart TD
    A["📁 Environment Files<br/>(obstacle polygons)"] --> B["⚙️ GeneratePaths.cpp<br/>(RRT / PRM solver)"]
    B --> C["📄 Raw Path Solutions<br/>(paths-rrt/*.txt)"]
    C --> D["🔬 generate_samples.py<br/>(Pair + Annotate)"]
    E["📊 Scenarios.xlsx<br/>(real-world contexts)"] --> D
    D --> F["📋 Annotated JSON<br/>(path pairs + labels)"]
    F --> G["🖼️ generate_image.py<br/>(2D + 3D rendering)"]
    G --> H["🎨 PNG Images<br/>(2D top-down + 3D perspective)"]
```

**Talking points:**
- 3 major stages: **Generate** → **Compare** → **Visualize**
- C++ does the heavy computation; Python does data processing and visualization
- Each stage produces files consumed by the next

---

## 3. Environment Setup (2 minutes)

**Draw this diagram:**

```
┌──────────────────────────────┐
│  80 × 80 Arena (-40 to 40)  │
│                              │
│   ★ Start (-36.6, -36.4)    │
│                              │
│   ▓▓▓   ▓▓▓▓               │
│   ▓▓▓   ▓▓▓▓   Obstacles   │
│          ▓▓▓                │
│                              │
│              ◆ Goal (36.1, 36.4)
│                              │
└──────────────────────────────┘
```

**Key points:**
- Fixed start and goal for all environments
- Obstacles are 2D polygons (varying shapes, sizes, and counts)
- Data is stored in `.txt` files (polygon vertex coordinates)

---

## 4. Path Planning — RRT & PRM (5 minutes)

**This is the core algorithmic section. Draw the RRT tree growth:**

```
Step 1: Start with tree rooted at Start
Step 2: Sample random point in space
Step 3: Find nearest node in tree
Step 4: Extend tree toward random point (if collision-free)
Step 5: Repeat until tree reaches Goal

     Start ●──────●
                    \
                     ●──────● (random sample)
                    /
           ●──────●
                    \
                     ●────● Goal ✓
```

**Key concepts to explain:**
1. **Sampling-based planning** — doesn't discretize the space; samples random points
2. **Collision checking** — robot has a radius; check 20 points on its circumference
3. **Path simplification** — OMPL removes unnecessary waypoints after solving
4. **Random robot radius [0.5, 1.5]** — creates path diversity

**Contrast RRT vs PRM:**
| Feature | RRT | PRM |
|---|---|---|
| Strategy | Grow tree from start | Build roadmap, then query |
| Best for | Single start-goal | Multiple queries |
| Deterministic? | No (random sampling) | No |

---

## 5. Pair Construction (4 minutes)

**Draw the metric space diagram:**

```
       Smoothness ↑
                  │
        Path B ●  │     ● Path D
                  │
    ──────────────┼────────────→ Path Length
                  │
        Path A ●  │     ● Path C
                  │

    Most diverse pair: (B, C) — maximum distance in metric space
```

**Steps to explain:**
1. Compute 7 metrics per path
2. Normalize all metrics to [0, 1]
3. Calculate pairwise distances (Euclidean in 7D metric space)
4. Greedily select most distant pairs

**Why diversity matters:**
> "If we paired two very similar paths, there would be nothing interesting to evaluate. By maximizing distance in metric space, we ensure each pair has clear trade-offs."

---

## 6. Scenario-Based Annotation (3 minutes)

**Show a scenario example:**

```
┌─────────────────────────────────────────────┐
│ Scenario: "A large truck navigating traffic" │
├───────────────┬─────────────────────────────┤
│ Metric        │ Preference                  │
├───────────────┼─────────────────────────────┤
│ Sharp turns   │ -1 (prefer fewer)           │
│ Max angle     │ -1 (prefer smaller)         │
│ Smoothness    │ -1 (prefer smoother)        │
│ Path length   │  0 (don't care)             │
│ Clearance     │  0 (don't care)             │
└───────────────┴─────────────────────────────┘
```

**Draw the decision flowchart:**

```mermaid
flowchart TD
    A["Compare P1 vs P2 for each metric"] --> B{"Difference > threshold?"}
    B -->|No| C["Skip (too similar)"]
    B -->|Yes| D{"Which path is better?"}
    D --> E["Add to P1_wins or P2_wins"]
    E --> F{"All metrics agree?"}
    F -->|Yes, P1 wins all| G["Label: Path 1"]
    F -->|Yes, P2 wins all| H["Label: Path 2"]
    F -->|Conflict| I["Label: Unresolved (skip)"]
```

---

## 7. Visualization (2 minutes)

**Show example outputs side by side:**

```
    2D (matplotlib)              3D (OpenGL)
┌─────────────────────┐   ┌─────────────────────┐
│ ● Start             │   │  Camera: 55° angle   │
│  ███  ██            │   │  ▓█████▓  ▓████▓    │
│   \     \           │   │   \        \         │
│    --------→        │   │    --------→         │
│            ██       │   │            █████     │
│              ● Goal │   │              ● Goal  │
└─────────────────────┘   └─────────────────────┘
```

**Key differences:**
- 2D: Top-down, simple, good for analysis
- 3D: Perspective view with textured obstacles, more visually appealing

---

## 8. Demo Walkthrough

**Suggested live demo sequence:**

```bash
# 1. Show an environment file
cat data/SceneWaves_Lines6_1Obstacles.txt

# 2. Run the path generator (small example)
source venv/bin/activate
export LD_LIBRARY_PATH=$HOME/ompl_install/lib:$LD_LIBRARY_PATH
bash generate_paths.sh 2 0 1 RRT

# 3. Show the generated paths
cat paths-rrt/SceneWaves_Lines6_1Obstacles.txt

# 4. Build pairs, annotate, and generate images (all-in-one)
bash construct_samples.sh output_demo

# 5. Show the JSON output
cat output_demo/*.json | python3 -m json.tool | head -40

# 6. Open the images
xdg-open output_demo/images/*.png
```

---

## Summary: What Diagrams to Prepare

| # | Diagram | Type | Purpose |
|---|---|---|---|
| 1 | **Pipeline flowchart** | Flow diagram | Show overall system architecture |
| 2 | **Arena layout** | Sketch | Explain input format and coordinate system |
| 3 | **RRT tree growth** | Step-by-step | Explain the core planning algorithm |
| 4 | **Metric space scatter** | 2D plot | Show why pair diversity selection works |
| 5 | **Scenario table** | Table | Show how scenarios encode preferences |
| 6 | **Annotation decision flow** | Flowchart | Show labelling logic |
| 7 | **2D vs 3D comparison** | Side-by-side images | Show visualization outputs |
| 8 | **Library dependency map** | Tree diagram | Show tech stack relationships |

---

## Common Questions to Prepare For

1. **"Why not use A* or Dijkstra?"**
   → Those require a discrete grid. Sampling-based methods (RRT/PRM) work directly in continuous space and handle arbitrary polygon obstacles.

2. **"Why random robot radius?"**
   → Creates path diversity. A fat robot (r=1.5) must take wider turns and stay farther from obstacles, producing very different paths than a thin robot (r=0.5).

3. **"What makes two paths 'diverse'?"**
   → We compute 7 quality metrics, normalize them, and measure Euclidean distance in that 7D space. Larger distance = more different trade-offs.

4. **"What does 'Unresolved' mean in annotation?"**
   → When some metrics favor Path 1 and others favor Path 2, there's no clear winner under that scenario. These conflicts are excluded from the dataset.

5. **"Can this work with other planning algorithms?"**
   → Yes! OMPL supports dozens of planners. Just add the include and planner creation in `GeneratePaths.cpp`.
