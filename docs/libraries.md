# Libraries Used in PathEval

This document explains every external library used in the project, why it's needed, and how it's used.

---

## C++ Libraries

### OMPL (Open Motion Planning Library)

| Aspect | Detail |
|---|---|
| **What it is** | A sampling-based motion planning library from Rice University |
| **Why we use it** | Provides production-grade implementations of RRT, PRM, and other planning algorithms |
| **How it's used** | `GeneratePaths.cpp` uses OMPL's `SimpleSetup` API to define the state space, obstacles, and planner, then calls `solve()` to find paths |

**Key OMPL concepts used:**
- **SE2StateSpace** — Represents robot pose as (x, y, θ), suitable for planar robots
- **SimpleSetup** — High-level API that bundles state space, planner, and validity checker
- **StateValidityChecker** — Lambda function that checks if a state is collision-free
- **PathGeometric** — The resulting path as a sequence of states
- **simplifySolution()** — Post-processes the path to remove redundant waypoints

```cpp
// Example: Setting up RRT with OMPL
auto space = std::make_shared<ob::SE2StateSpace>();
auto ss = std::make_shared<og::SimpleSetup>(space);
ss->setPlanner(std::make_shared<og::RRT>(ss->getSpaceInformation()));
ss->solve(26.0);  // 26-second timeout
```

### Boost

| Aspect | Detail |
|---|---|
| **What it is** | A collection of peer-reviewed C++ libraries |
| **Why we use it** | Required dependency of OMPL (serialization, filesystem, program options) |
| **How it's used** | Linked at compile time; not directly called in our code |

---

## Python Libraries

### NumPy

| Aspect | Detail |
|---|---|
| **What it is** | Fundamental package for numerical computing in Python |
| **Why we use it** | Vector math for path metrics (distances, angles, normalization) |
| **Where it's used** | `helpers.py` — all metric calculations |

**Key functions used:**
- `np.linalg.norm()` — Euclidean distance / vector length
- `np.array()` — Convert tuples to arrays for math
- `np.arccos()` — Compute turning angles between path segments
- `np.dot()` — Dot product for angle calculation
- `np.clip()` — Prevent floating-point errors in arccos domain
- `np.degrees()` — Convert radians to degrees
- `np.argsort()` — Sort distance matrix for pair selection
- `np.unravel_index()` — Convert flat indices to 2D matrix indices

### Pandas

| Aspect | Detail |
|---|---|
| **What it is** | Data manipulation and analysis library |
| **Why we use it** | Read scenario definitions from `Scenarios.xlsx` |
| **Where it's used** | `generate_samples.py` — `pd.read_excel()` to load scenario matrix |

```python
scenarios_df = pd.read_excel('Scenarios.xlsx')
scenario = scenarios_df.iloc[i].iloc[0]      # Scenario description
sc_metrics = scenarios_df.iloc[i].iloc[1:]   # Metric preferences
```

### OpenPyXL

| Aspect | Detail |
|---|---|
| **What it is** | Python library for reading/writing Excel files |
| **Why we use it** | Backend engine for `pandas.read_excel()` with `.xlsx` files |
| **Where it's used** | Implicitly by pandas when loading `Scenarios.xlsx` |

### Shapely

| Aspect | Detail |
|---|---|
| **What it is** | Computational geometry library |
| **Why we use it** | Compute distance from path points to obstacle polygon boundaries |
| **Where it's used** | `helpers.py` → `point_to_polygon_distance()` |

```python
from shapely.geometry import Point, Polygon
point = Point(x, y)
polygon = Polygon([(0,0), (1,0), (1,1), (0,1)])
distance = point.distance(polygon)  # Minimum distance to boundary
```

### Scikit-learn

| Aspect | Detail |
|---|---|
| **What it is** | Machine learning library |
| **Why we use it** | `MinMaxScaler` to normalize metrics before computing pairwise distances |
| **Where it's used** | `generate_samples.py` → `build_pairs()` |

```python
from sklearn.preprocessing import MinMaxScaler
scaler = MinMaxScaler()
normalized = scaler.fit_transform(data)  # Scales each column to [0, 1]
```

**Why normalize?** Without normalization, a metric like "path length" (values ~100) would completely dominate "sharp turns" (values ~3) in the distance calculation.

### SciPy

| Aspect | Detail |
|---|---|
| **What it is** | Scientific computing library |
| **Why we use it** | Compute pairwise Euclidean distances between paths' normalized metrics |
| **Where it's used** | `generate_samples.py` → `build_pairs()` |

```python
from scipy.spatial.distance import pdist, squareform
condensed = pdist(data, metric='euclidean')  # Condensed distance matrix
full_matrix = squareform(condensed)          # Full N×N matrix
```

### Matplotlib

| Aspect | Detail |
|---|---|
| **What it is** | 2D plotting library |
| **Why we use it** | Generate top-down 2D images of environments with paths |
| **Where it's used** | `generate_image.py` → `generate_2D_image()` |

**Key functions used:**
- `plt.fill()` — Draw filled obstacle polygons
- `plt.plot()` — Draw the path line
- `plt.scatter()` — Draw start/goal markers
- `plt.savefig()` — Save as PNG

### Pygame

| Aspect | Detail |
|---|---|
| **What it is** | Multimedia library for games and graphics |
| **Why we use it** | Create an OpenGL rendering window for 3D visualization |
| **Where it's used** | `generate_image.py` → `generate_3D_image()` |

```python
pygame.init()
pygame.display.set_mode((1280, 720), DOUBLEBUF | OPENGL)
# ... render with OpenGL ...
pygame.quit()
```

**Note:** Pygame here acts only as the window manager. All actual rendering is done through OpenGL.

### PyOpenGL

| Aspect | Detail |
|---|---|
| **What it is** | Python bindings for OpenGL |
| **Why we use it** | 3D rendering — drawing textured obstacles, paths, and markers |
| **Where it's used** | `generate_image.py` — all `gl*` and `glu*` function calls |

**Key OpenGL concepts used:**

| Concept | Function | Purpose |
|---|---|---|
| Perspective projection | `gluPerspective()` | Set up 3D camera |
| Camera positioning | `gluLookAt()` | Place and orient camera |
| Drawing primitives | `glBegin(GL_QUADS)` | Draw floor, walls |
| Texture mapping | `glBindTexture()`, `glTexCoord2f()` | Apply textures to obstacles |
| Depth testing | `glEnable(GL_DEPTH_TEST)` | Proper 3D occlusion |
| Tessellation | `gluNewTess()` | Handle concave polygon top faces |
| Framebuffer capture | `glReadPixels()` | Save rendered image |

### Pillow (PIL)

| Aspect | Detail |
|---|---|
| **What it is** | Image processing library (fork of PIL) |
| **Why we use it** | Load texture images and save rendered OpenGL output |
| **Where it's used** | `generate_image.py` → `load_texture()`, `save_image()` |

```python
# Loading a texture for OpenGL
image = Image.open('textures/terrain5.ppm')
data = image.convert("RGBA").tobytes()

# Saving an OpenGL framebuffer capture
pixels = glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE)
image = Image.frombytes("RGB", (w, h), pixels)
image.save("output.png")
```

---

## Library Dependency Map

```
                    ┌──────────────┐
                    │   Boost      │
                    └──────┬───────┘
                           │ (C++ dependency)
                    ┌──────┴───────┐
                    │    OMPL      │
                    └──────┬───────┘
                           │
            ┌──────────────┴──────────────┐
            │     GeneratePaths.cpp        │
            └─────────────────────────────┘
                           │
                           ▼ (output files)
     ┌─────────────────────────────────────────┐
     │         generate_samples.py             │
     │  ┌────────┐ ┌─────────┐ ┌───────────┐  │
     │  │ pandas │ │ sklearn │ │   scipy   │  │
     │  │openpyxl│ │MinMax   │ │  pdist    │  │
     │  └────────┘ └─────────┘ └───────────┘  │
     │  ┌──────────────────────────────────┐   │
     │  │  helpers.py (numpy, shapely)     │   │
     │  └──────────────────────────────────┘   │
     └──────────────┬──────────────────────────┘
                    │
                    ▼ (JSON files)
     ┌─────────────────────────────────────────┐
     │          generate_image.py              │
     │  ┌──────────┐ ┌────────┐ ┌──────────┐  │
     │  │matplotlib│ │ pygame │ │ PyOpenGL │  │
     │  └──────────┘ └────────┘ └──────────┘  │
     │  ┌──────────┐                           │
     │  │  Pillow  │                           │
     │  └──────────┘                           │
     └─────────────────────────────────────────┘
```
