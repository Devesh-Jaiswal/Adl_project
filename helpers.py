"""
helpers.py — Utility Functions for Path Quality Metrics
=======================================================

This module provides reusable helper functions used by `generate_samples.py`
to evaluate and compare generated robot paths. It includes:

1. Distance calculations (Euclidean, point-to-polygon)
2. Obstacle parsing from environment files
3. Clearance metric computation (min, max, average distance to obstacles)
4. Comprehensive path quality metrics (length, smoothness, sharp turns, etc.)

These metrics form the basis for path comparison and scenario-based annotation
in the PathEval dataset construction pipeline.
"""

import numpy as np
from shapely.geometry import Point, Polygon


def euclidean_distance(point1, point2):
    """
    Compute the Euclidean distance between two 2D points.

    Args:
        point1: Tuple (x, y) — first point
        point2: Tuple (x, y) — second point

    Returns:
        float: The straight-line distance between the two points.

    Example:
        >>> euclidean_distance((0, 0), (3, 4))
        5.0
    """
    return np.linalg.norm(np.array(point1) - np.array(point2))


def point_to_polygon_distance(point, polygon):
    """
    Compute the minimum distance from a point to the boundary of a polygon.

    Uses Shapely's built-in distance function, which computes the shortest
    distance from the point to the nearest edge/vertex of the polygon.

    Args:
        point:   Tuple (x, y) — the query point
        polygon: List of (x, y) tuples — vertices of the polygon

    Returns:
        float: Minimum distance from the point to the polygon boundary.
               Returns 0 if the point is inside/on the polygon.
    """
    point_geom = Point(point)
    polygon_geom = Polygon(polygon)
    return point_geom.distance(polygon_geom)


def parse_obstacles(obstacle_file):
    """
    Parse obstacle polygons from an environment (.txt) file.

    File format:
        Line 1: Number of polygons (N)
        Line 2: Flattened polygon data:
                 n1 x1 y1 x2 y2 ... n2 x1 y1 x2 y2 ...
                 where n_i = number of vertices in polygon i,
                 followed by n_i pairs of (x, y) coordinates.

    Args:
        obstacle_file: Path to the environment .txt file

    Returns:
        list: A list of polygons, where each polygon is a list of (x, y) tuples.

    Example output:
        [[(0, 0), (1, 0), (1, 1), (0, 1)],   # Square obstacle
         [(5, 5), (6, 5), (5.5, 6)]]           # Triangle obstacle
    """
    obstacle_data = open(obstacle_file).read()
    lines = obstacle_data.strip().split('\n')

    n_polygons = int(lines[0])          # First line: total number of obstacle polygons
    polygon_data = lines[1].split()     # Second line: all polygon data flattened

    polygons = []
    index = 0

    for _ in range(n_polygons):
        n_points = int(polygon_data[index])     # Number of vertices in this polygon
        index += 1

        # Extract (x, y) pairs for each vertex
        points = [
            (float(polygon_data[index + i * 2]),
             float(polygon_data[index + i * 2 + 1]))
            for i in range(n_points)
        ]
        polygons.append(points)
        index += 2 * n_points   # Skip past all coordinates of this polygon

    return polygons


def calculate_clearance_metrics(path, polygons):
    """
    Compute clearance metrics for a path relative to obstacle polygons.

    Clearance = minimum distance from a path point to the nearest obstacle.
    This measures how "safe" the path is — higher clearance means more room
    for error.

    For each point on the path, we find the distance to the closest polygon
    and then aggregate across all points.

    Args:
        path:     List of (x, y) tuples — the path waypoints
        polygons: List of polygons (each is a list of (x, y) tuples)

    Returns:
        tuple: (min_clearance, max_clearance, average_clearance)
            - min_clearance:     Smallest distance from any path point to nearest obstacle
            - max_clearance:     Largest distance from any path point to nearest obstacle
            - average_clearance: Mean clearance across all path points
    """
    min_clearance = 100000      # Initialize to a very large value
    max_clearance = 0
    total_clearance = 0

    for point in path:
        # Find the distance to the closest obstacle polygon
        min_distance_to_polygon = 100000
        for polygon in polygons:
            distance = point_to_polygon_distance(point, polygon)
            if distance < min_distance_to_polygon:
                min_distance_to_polygon = distance

        # Update running aggregates
        min_clearance = min(min_clearance, min_distance_to_polygon)
        max_clearance = max(max_clearance, min_distance_to_polygon)
        total_clearance += min_distance_to_polygon

    average_clearance = total_clearance / len(path) if path else 0

    return min_clearance, max_clearance, average_clearance


def calculate_metrics(path, polygons):
    """
    Compute a comprehensive set of quality metrics for a given path.

    Metrics computed:
        1. Minimum clearance  — closest the path gets to any obstacle
        2. Maximum clearance  — farthest any path point is from all obstacles
        3. Average clearance  — mean clearance across all waypoints
        4. Path length        — total Euclidean length of the path
        5. Smoothness         — sum of all turning angles (degrees); lower = smoother
        6. Sharp turns        — count of turns exceeding 90°
        7. Maximum angle      — largest single turn angle (degrees)

    The turning angle at point P_i is computed as:
        v1 = P_i - P_{i-1}     (incoming direction)
        v2 = P_{i+1} - P_i     (outgoing direction)
        angle = arccos(v1_hat · v2_hat)

    Args:
        path:     List of (x, y) tuples — waypoints of the path
        polygons: List of polygons — obstacles

    Returns:
        dict: A dictionary with keys for each metric and their computed values.
              Returns (0, 0, 0, 0) if path has fewer than 2 points.
    """
    if len(path) < 2:       # Need at least 2 points to compute any metric
        return 0, 0, 0, 0

    total_length = 0
    smoothness = 0           # Cumulative turning angle (degrees)
    sharp_turns = 0          # Count of turns > 90°
    max_turn_angle = 0       # Largest individual turn (degrees)

    for i in range(1, len(path)):
        # --- Path length: sum of segment distances ---
        segment_length = euclidean_distance(path[i-1], path[i])
        total_length += segment_length

        # --- Turning angle: requires 3 consecutive points (i-2, i-1, i) ---
        if i > 1:
            # Incoming direction vector (from previous-previous to previous point)
            v1 = np.array(path[i-1]) - np.array(path[i-2])
            # Outgoing direction vector (from previous to current point)
            v2 = np.array(path[i]) - np.array(path[i-1])

            # Normalize both vectors to unit length
            v1 /= np.linalg.norm(v1)
            v2 /= np.linalg.norm(v2)

            # Angle between the two direction vectors
            # np.clip prevents floating point errors outside [-1, 1] for arccos
            angle = np.arccos(np.clip(np.dot(v1, v2), -1.0, 1.0))
            angle_deg = np.degrees(angle)

            smoothness += angle_deg     # Accumulate total turning

            if angle_deg > 90:
                sharp_turns += 1        # Count severe turns

            max_turn_angle = max(max_turn_angle, angle_deg)

    # --- Clearance metrics ---
    min_clearance, max_clearance, avg_clearance = calculate_clearance_metrics(
        path=path, polygons=polygons
    )

    return {
        'Minimum clearance': min_clearance,
        'Maximum clearance': max_clearance,
        'Average clearance': avg_clearance,
        'Path length': total_length,
        'Smoothness': smoothness,
        'Sharp turns': sharp_turns,
        'Maximum angle': max_turn_angle,
    }