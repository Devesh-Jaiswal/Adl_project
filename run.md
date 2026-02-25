# How to Run the Scripts

This project generates a path-planning dataset: it solves motion-planning problems with RRT/PRM, pairs them, and renders 2D/3D images.

---

## Prerequisites

| Dependency | Needed By | Purpose |
|---|---|---|
| **OMPL** (Open Motion Planning Library) + **Boost** | `GeneratePaths.cpp` | C++ path planner (RRT / PRM) |
| **Eigen3** | `GeneratePaths.cpp` | Linear algebra (used by OMPL) |
| **g++ (C++17)** | `generate_paths.sh` | Compiles `GeneratePaths.cpp` |
| **Python 3** + venv packages | All `.py` scripts | Sample construction & image generation |

> **Note:** OMPL has been built from source and installed to `~/ompl_install`. Boost and Eigen3 are system packages.

---

## 1. Set Up the Python Virtual Environment

A `venv` has already been created. Activate it and install dependencies:

```bash
source venv/bin/activate
pip install -r requirements.txt
```

---

## 2. Compile the C++ Path Generator (if needed)

The `GeneratePaths` binary is already compiled. If you need to recompile:

```bash
export LD_LIBRARY_PATH=$HOME/ompl_install/lib:$LD_LIBRARY_PATH

g++ -std=c++17 -o GeneratePaths GeneratePaths.cpp \
    -I$HOME/ompl_install/include/ompl-1.6 \
    -I/usr/include/eigen3 \
    -L$HOME/ompl_install/lib -lompl \
    -lboost_serialization -lboost_filesystem -lboost_program_options
```

---

## 3. Generate Paths (`generate_paths.sh`)

This script compiles `GeneratePaths.cpp` and then runs `generate_paths.py` to solve paths for environment files under `./data`.

```bash
source venv/bin/activate
export LD_LIBRARY_PATH=$HOME/ompl_install/lib:$LD_LIBRARY_PATH
bash generate_paths.sh <n_samples> <start_id> <end_id> <algorithm>
```

| Argument | Description |
|---|---|
| `n_samples` | Number of path solutions per environment |
| `start_id` | Index of the first environment file to process |
| `end_id` | Index of the last environment file to process |
| `algorithm` | `RRT` or `PRM` |

**Example:**

```bash
bash generate_paths.sh 10 0 5 RRT
```

- Reads environment `.txt` files from `./data/`
- Writes path solutions to `./paths-rrt/` (or `./paths-prm/`)
- Logs progress to `progress<start>_<end>.txt`

> You can run multiple ranges in parallel (e.g., `0–100`, `100–200`) to speed things up.

---

## 4. Construct Sample Pairs & Generate Images (`construct_samples.sh`)

Once paths are generated (Step 3), this script:
1. Runs `generate_samples.py` — reads paths from `paths-rrt/`, calculates metrics (clearance, smoothness, sharp turns, etc.), builds diverse pairs, and annotates them against scenarios in `Scenarios.xlsx`.
2. Runs `generate_image.py` — renders 2D (matplotlib) and 3D (pygame + OpenGL) images of each path.

```bash
source venv/bin/activate
bash construct_samples.sh <output_dir>
```

| Argument | Description |
|---|---|
| `output_dir` | Directory to store paired JSON files and an `images/` subfolder with PNGs |

**Before running**, ensure `<output_dir>/params.txt` exists with metric thresholds:

```
Minimum clearance: 0.5
Maximum clearance: 1.0
Average clearance: 0.5
Path length: 5.0
Smoothness: 10.0
Sharp turns: 1.0
Maximum angle: 15.0
```

**Example:**

```bash
mkdir -p output_dataset/images
# Create params.txt with thresholds (see above)
bash construct_samples.sh output_dataset
```

---

## 5. Running Scripts Individually

With the venv activated:

```bash
# Generate paths (requires compiled GeneratePaths binary)
export LD_LIBRARY_PATH=$HOME/ompl_install/lib:$LD_LIBRARY_PATH
python3 generate_paths.py <n_samples> <start_id> <end_id> <algorithm>

# Build pairs and annotate
python3 generate_samples.py <output_dir>

# Generate 2D/3D images from paired JSON data
python3 generate_image.py <output_dir>
```

---

## Project File Overview

| File | Role |
|---|---|
| `GeneratePaths.cpp` | C++ OMPL-based path planner (RRT / PRM) |
| `GeneratePaths` | Compiled binary |
| `generate_paths.sh` | Compiles C++ and runs `generate_paths.py` |
| `generate_paths.py` | Orchestrates running `GeneratePaths` on each environment file |
| `construct_samples.sh` | Runs `generate_samples.py` then `generate_image.py` |
| `generate_samples.py` | Builds path pairs, computes metrics, annotates with scenarios |
| `generate_image.py` | Renders 2D (matplotlib) and 3D (pygame/OpenGL) path images |
| `helpers.py` | Utility functions (clearance, smoothness, obstacle parsing) |
| `Scenarios.xlsx` | Scenario definitions with metric preferences |
| `textures/terrain5.ppm` | Texture for 3D obstacle rendering |
| `data/` | Environment `.txt` files (obstacle polygons) |
