"""
generate_image.py — 2D and 3D Path Visualization Generator
==========================================================

This script generates visual representations of robot paths through
obstacle-laden environments. For each path pair in the annotated JSON
files, it produces:

1. **2D images** (matplotlib) — top-down view with obstacles, path, start/goal
2. **3D images** (pygame + OpenGL) — perspective view with extruded obstacles,
   textured walls, and elevated paths

Usage:
    python3 generate_image.py <data_folder>

Arguments:
    data_folder — Directory containing the annotated JSON files and where
                  the `images/` subfolder will be populated with PNGs.

Output:
    <data_folder>/images/<env>_2D_<id>.png   — 2D top-down views
    <data_folder>/images/<env>_3D_<id>.png   — 3D perspective views
"""

import pygame
from pygame.locals import *
from OpenGL.GL import *
from OpenGL.GLUT import *
from OpenGL.GLU import *
from PIL import Image
import math
import matplotlib.pyplot as plt
import sys
import os
import json


# ═══════════════════════════════════════════════════════════════════════════
# OBSTACLE LOADING
# ═══════════════════════════════════════════════════════════════════════════

def load_polygon_data(file_path):
    """
    Parse obstacle polygons from an environment file.

    File format: First token is polygon count, then for each polygon:
    vertex count followed by (x, y) coordinate pairs.

    Args:
        file_path: Path to environment .txt file

    Returns:
        list: List of polygons, each a list of (x, y) tuples
    """
    with open(file_path, 'r') as f:
        data = f.read().split()

    num_polygons = int(data[0])
    polygons = []
    index = 1

    for _ in range(num_polygons):
        num_points = int(data[index])
        index += 1
        points = []
        for _ in range(num_points):
            x = float(data[index])
            y = float(data[index + 1])
            index += 2
            points.append((x, y))
        polygons.append(points)

    return polygons


# ═══════════════════════════════════════════════════════════════════════════
# OPENGL SETUP & 3D RENDERING HELPERS
# ═══════════════════════════════════════════════════════════════════════════

def init_gl(width, height, near_plane, far_plane):
    """
    Initialize OpenGL context with perspective projection.

    Sets up:
    - Viewport dimensions
    - White background
    - Depth testing (for proper 3D occlusion)
    - Perspective projection matrix
    """
    glViewport(0, 0, width, height)
    glClearColor(1.0, 1.0, 1.0, 1.0)   # White background
    glClearDepth(1.0)
    glEnable(GL_DEPTH_TEST)              # Enable depth buffer for 3D
    glDepthFunc(GL_LEQUAL)
    glShadeModel(GL_SMOOTH)

    # Fill polygons (not wireframe)
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL)

    # Set up perspective projection
    glMatrixMode(GL_PROJECTION)
    glLoadIdentity()
    gluPerspective(45.0, width / float(height), near_plane, far_plane)
    glMatrixMode(GL_MODELVIEW)


def draw_floor(min_x, max_x, min_y, max_y, color):
    """
    Draw a flat colored rectangle as the ground plane at z=0.

    Args:
        min_x, max_x, min_y, max_y: Floor boundaries
        color: RGB tuple (0-1 range)
    """
    glColor3f(color[0], color[1], color[2])
    glBegin(GL_QUADS)
    glVertex3f(min_x, min_y, 0.0)
    glVertex3f(max_x, min_y, 0.0)
    glVertex3f(max_x, max_y, 0.0)
    glVertex3f(min_x, max_y, 0.0)
    glEnd()


def draw_extruded_polygons(polygons, height, texture_id):
    """
    Draw obstacles as 3D extruded polygons with textured side walls.

    Each 2D polygon is extruded vertically from z=0 to z=height.
    The side walls get a repeating texture, and the top face is
    rendered using GLU tessellation (handles concave polygons).

    Args:
        polygons:   List of polygons (each is a list of (x,y) vertices)
        height:     Extrusion height (z-axis)
        texture_id: OpenGL texture ID for the obstacle surface
    """
    glEnable(GL_TEXTURE_2D)
    glBindTexture(GL_TEXTURE_2D, texture_id)
    glColor3f(1.0, 1.0, 1.0)   # White tint to show texture colors

    for polygon in polygons:
        # ── Side walls: quad strip connecting bottom and top edges ────
        glBegin(GL_QUAD_STRIP)
        for (x, y) in polygon:
            glTexCoord2f(x / 10.0, 0.0)
            glVertex3f(x, y, 0.0)       # Bottom vertex
            glTexCoord2f(x / 10.0, 1.0)
            glVertex3f(x, y, height)    # Top vertex
        # Close the strip by connecting back to the first vertex
        (x, y) = polygon[0]
        glTexCoord2f(x / 10.0, 0.0)
        glVertex3f(x, y, 0.0)
        glTexCoord2f(x / 10.0, 1.0)
        glVertex3f(x, y, height)
        glEnd()

        # ── Top face: GLU tessellation for potentially concave polygons ──
        tess = gluNewTess()

        def tess_vertex(vertex):
            glVertex3f(vertex[0], vertex[1], height)

        gluTessCallback(tess, GLU_TESS_VERTEX, tess_vertex)
        gluTessCallback(tess, GLU_TESS_BEGIN, glBegin)
        gluTessCallback(tess, GLU_TESS_END, glEnd)
        gluTessCallback(tess, GLU_TESS_ERROR, lambda error: None)

        gluTessBeginPolygon(tess, None)
        gluTessBeginContour(tess)
        for (x, y) in polygon:
            gluTessVertex(tess, (x, y, height), (x, y, height))
        gluTessEndContour(tess)
        gluTessEndPolygon(tess)
        gluDeleteTess(tess)

    glDisable(GL_TEXTURE_2D)


def draw_path(path_coords, path_elevation):
    """
    Draw the robot's path as a red line strip at a given elevation.

    Args:
        path_coords:    List of (x, y) tuples — path waypoints
        path_elevation: Z-coordinate for the path (slightly above floor)
    """
    glColor3f(1.0, 0.0, 0.0)       # Red
    glLineWidth(3.5)
    glBegin(GL_LINE_STRIP)
    for (x, y) in path_coords:
        glVertex3f(x, y, path_elevation)
    glEnd()
    glLineWidth(1.0)                # Reset


def draw_maze_boundary(min_x, max_x, min_y, max_y, height, texture_id):
    """
    Draw textured walls around the maze perimeter (4 thin rectangular walls).

    Creates a border of 0.5-unit thick walls on all four sides, each
    extruded to the given height with texture applied.
    """
    boundary_polygons = [
        [(min_x, min_y), (max_x, min_y), (max_x, min_y + 0.5), (min_x, min_y + 0.5)],  # Bottom
        [(min_x, max_y - 0.5), (max_x, max_y - 0.5), (max_x, max_y), (min_x, max_y)],  # Top
        [(min_x, min_y), (min_x, max_y), (min_x + 0.5, max_y), (min_x + 0.5, min_y)],  # Left
        [(max_x - 0.5, min_y), (max_x - 0.5, max_y), (max_x, max_y), (max_x, min_y)],  # Right
    ]

    glEnable(GL_TEXTURE_2D)
    glBindTexture(GL_TEXTURE_2D, texture_id)
    glColor3f(1.0, 1.0, 1.0)

    for polygon in boundary_polygons:
        # Top face
        glBegin(GL_POLYGON)
        for (x, y) in polygon:
            glTexCoord2f(x / 10.0, y / 10.0)
            glVertex3f(x, y, height)
        glEnd()

        # Bottom face
        glBegin(GL_POLYGON)
        for (x, y) in polygon:
            glTexCoord2f(x / 10.0, y / 10.0)
            glVertex3f(x, y, 0.0)
        glEnd()

        # Side faces
        glBegin(GL_QUAD_STRIP)
        for (x, y) in polygon:
            glTexCoord2f(x / 10.0, 0.0)
            glVertex3f(x, y, 0.0)
            glTexCoord2f(x / 10.0, 1.0)
            glVertex3f(x, y, height)
        (x, y) = polygon[0]
        glTexCoord2f(x / 10.0, 0.0)
        glVertex3f(x, y, 0.0)
        glTexCoord2f(x / 10.0, 1.0)
        glVertex3f(x, y, height)
        glEnd()

    glDisable(GL_TEXTURE_2D)


def draw_start_goal(start, goal, radius=1.5, num_segments=100):
    """
    Draw start (red circle) and goal (blue circle) markers.

    Args:
        start: (x, y, z) tuple for the start position
        goal:  (x, y, z) tuple for the goal position
        radius: Circle radius
        num_segments: Number of polygon segments for circle approximation
    """
    # Start point — red
    glBegin(GL_POLYGON)
    glColor3f(1.0, 0.0, 0.0)
    for i in range(num_segments):
        theta = 2.0 * math.pi * i / num_segments
        x = radius * math.cos(theta) + start[0]
        y = radius * math.sin(theta) + start[1]
        glVertex3f(x, y, start[2])
    glEnd()

    # Goal point — blue
    glBegin(GL_POLYGON)
    glColor3f(0.0, 0.0, 1.0)
    for i in range(num_segments):
        theta = 2.0 * math.pi * i / num_segments
        x = radius * math.cos(theta) + goal[0]
        y = radius * math.sin(theta) + goal[1]
        glVertex3f(x, y, goal[2])
    glEnd()


def save_image(filename, width, height):
    """
    Capture the current OpenGL framebuffer and save as a PNG file.

    OpenGL's origin is bottom-left, so the image is flipped vertically
    before saving to match standard image format (top-left origin).
    """
    pixels = glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE)
    image = Image.frombytes("RGB", (width, height), pixels)
    image = image.transpose(Image.FLIP_TOP_BOTTOM)
    image.save(filename)


def load_texture(file_path):
    """
    Load an image file as an OpenGL 2D texture.

    Supports any format PIL can read (PPM, PNG, JPG, etc.).
    Configures the texture with linear filtering and repeating wrap mode.

    Args:
        file_path: Path to the texture image file

    Returns:
        int: OpenGL texture ID
    """
    texture_image = Image.open(file_path)
    texture_image = texture_image.transpose(Image.FLIP_TOP_BOTTOM)

    texture_data = texture_image.convert("RGBA").tobytes()
    width, height = texture_image.size

    texture_id = glGenTextures(1)
    glBindTexture(GL_TEXTURE_2D, texture_id)

    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT)
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT)
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR)
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR)

    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, texture_data)

    return texture_id


# ═══════════════════════════════════════════════════════════════════════════
# IMAGE GENERATION FUNCTIONS
# ═══════════════════════════════════════════════════════════════════════════

def generate_2D_image(data_file, example_id, path_coordinates, output_dir):
    """
    Generate a 2D top-down visualization of an environment with a path.

    Uses matplotlib to render:
    - Black filled polygons for obstacles
    - Red line for the path
    - Red/Blue dots for start/goal
    - Black border around the arena

    Args:
        data_file:         Path to the environment .txt file
        example_id:        Path ID (for filename)
        path_coordinates:  List of (x, y) tuples
        output_dir:        Directory where images/ subfolder contains outputs
    """
    plt.clf()   # Clear previous figure to avoid overlaps

    # Parse obstacle data
    data = open(data_file).read()
    data_list = list(map(float, data.split()))
    num_polygons = int(data_list[0])
    index = 1

    # Fixed start and goal positions
    start_point = (-36.6031, -36.4332)
    goal_point = (36.0982, 36.363)

    plt.scatter(*start_point, color='red', s=100, label='Start Point')
    plt.scatter(*goal_point, color='blue', s=100, label='Goal Point')

    # Draw each obstacle polygon as a filled black shape
    for _ in range(num_polygons):
        num_points = int(data_list[index])
        index += 1
        x_coords = data_list[index:index + num_points * 2:2]
        y_coords = data_list[index + 1:index + num_points * 2:2]
        index += num_points * 2
        # Close the polygon by repeating the first vertex
        x_coords.append(x_coords[0])
        y_coords.append(y_coords[0])
        plt.fill(x_coords, y_coords, color='black')

    # Draw the path
    path_x, path_y = zip(*path_coordinates)
    plt.plot(path_x, path_y, color='red', linewidth=2, linestyle='-', label='Path')

    # Set axis bounds and formatting
    min_x, max_x = -40, 40
    min_y, max_y = -40, 40
    plt.xlim(min_x, max_x)
    plt.ylim(min_y, max_y)
    plt.plot([min_x, max_x, max_x, min_x, min_x],
             [min_y, min_y, max_y, max_y, min_y], color='black')
    plt.gca().set_aspect('equal')
    plt.gca().set_facecolor('white')
    plt.axis('off')
    plt.gca().margins(0)
    plt.subplots_adjust(left=0, right=1, top=1, bottom=0)

    # Save the image
    img_path = data_file.split('/')[-1].replace('.txt', '')
    plt.savefig(f'{output_dir}/images/{img_path}_2D_{example_id}.png',
                bbox_inches='tight', pad_inches=0)
    plt.close()


def generate_3D_image(data_file, example_id, path_coordinates, output_dir, params=None):
    """
    Generate a 3D perspective visualization using pygame + OpenGL.

    Renders the environment with:
    - Gray floor plane
    - Textured extruded obstacle polygons
    - Textured boundary walls
    - Red path line at slight elevation
    - Colored start/goal markers

    Args:
        data_file:         Path to the environment .txt file
        example_id:        Path ID (for filename)
        path_coordinates:  List of (x, y) tuples
        output_dir:        Output directory for images
        params:            Optional dict of rendering parameters
    """
    if(params == None):
        params = {
            'GraphicsResolutionX': 1280,
            'GraphicsResolutionY': 720,
            'GraphicsPerspectiveNearPlane': 1,
            'GraphicsPerspectiveFarPlane': 10000,
            'GraphicsCameraEyeX': 0.0,
            'GraphicsCameraEyeY': -70.0,        # Camera position: behind and above
            'GraphicsCameraEyeZ': 55.0,
            'GraphicsCameraCenterX': 0.0,        # Camera looks at origin
            'GraphicsCameraCenterY': 0.0,
            'GraphicsCameraCenterZ': -10.0,
            'SceneObstaclesHeight': 2,           # Obstacle extrusion height
            'PathElevation': 0.03,               # Path drawn slightly above floor
            'ObstacleTextureFile': 'textures/terrain5.ppm',
            'FloorTexture': (0.7, 0.7, 0.7),    # Light gray floor
            'SceneGridMinX': -40.0,
            'SceneGridMaxX': 40.0,
            'SceneGridMinY': -40.0,
            'SceneGridMaxY': 40.0,
            'StartPoint': (-36.6031, -36.4332, 0.03),
            'GoalPoint': (36.0982, 36.363, 0.03)
        }

    # ── Initialize pygame and OpenGL ──────────────────────────────────
    pygame.init()
    display = (params['GraphicsResolutionX'], params['GraphicsResolutionY'])
    pygame.display.set_mode(display, DOUBLEBUF | OPENGL)
    init_gl(display[0], display[1],
            params['GraphicsPerspectiveNearPlane'],
            params['GraphicsPerspectiveFarPlane'])

    # ── Load scene data ───────────────────────────────────────────────
    polygons = load_polygon_data(data_file)
    obstacle_texture_id = load_texture(params['ObstacleTextureFile'])

    # ── Render the scene ──────────────────────────────────────────────
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
    glLoadIdentity()

    # Position the camera
    gluLookAt(
        params['GraphicsCameraEyeX'], params['GraphicsCameraEyeY'], params['GraphicsCameraEyeZ'],
        params['GraphicsCameraCenterX'], params['GraphicsCameraCenterY'], params['GraphicsCameraCenterZ'],
        0, 1, 0     # Up vector
    )

    # Draw scene elements in order: floor → obstacles → boundary → path → markers
    draw_floor(params['SceneGridMinX'], params['SceneGridMaxX'],
               params['SceneGridMinY'], params['SceneGridMaxY'],
               color=params['FloorTexture'])

    draw_extruded_polygons(polygons, params['SceneObstaclesHeight'], obstacle_texture_id)

    draw_maze_boundary(params['SceneGridMinX'], params['SceneGridMaxX'],
                       params['SceneGridMinY'], params['SceneGridMaxY'],
                       params['SceneObstaclesHeight'], texture_id=obstacle_texture_id)

    draw_path(path_coordinates, params['PathElevation'])
    draw_start_goal(params['StartPoint'], params['GoalPoint'])

    # ── Capture and save ──────────────────────────────────────────────
    img_path = data_file.split('/')[-1].replace('.txt','')
    save_image(f'{output_dir}/images/{img_path}_3D_{example_id}.png',
               display[0], display[1])

    pygame.quit()


# ═══════════════════════════════════════════════════════════════════════════
# MAIN: Process all JSON files and generate images for every path
# ═══════════════════════════════════════════════════════════════════════════

def main():
    data_folder = sys.argv[1]

    for file in os.listdir(data_folder):
        if not 'json' in file:
            continue    # Only process annotated JSON files

        env_data = json.load(open(f"{data_folder}/{file}"))

        for dp in env_data:
            # Generate 2D and 3D images for both paths in each pair
            generate_2D_image(
                path_coordinates=dp['Path 1']['path'],
                example_id=dp['Path 1']['id'],
                output_dir=data_folder,
                data_file=f"data/{dp['Path 1']['file']}"
            )

            generate_2D_image(
                path_coordinates=dp['Path 2']['path'],
                example_id=dp['Path 2']['id'],
                output_dir=data_folder,
                data_file=f"data/{dp['Path 2']['file']}"
            )

            generate_3D_image(
                path_coordinates=dp['Path 1']['path'],
                example_id=dp['Path 1']['id'],
                output_dir=data_folder,
                data_file=f"data/{dp['Path 1']['file']}"
            )

            generate_3D_image(
                path_coordinates=dp['Path 2']['path'],
                example_id=dp['Path 2']['id'],
                output_dir=data_folder,
                data_file=f"data/{dp['Path 2']['file']}"
            )

if __name__ == "__main__":
    main()