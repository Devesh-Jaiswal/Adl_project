/**
 * GeneratePaths.cpp — OMPL-Based Motion Planning Path Generator
 * =============================================================
 *
 * This program uses the Open Motion Planning Library (OMPL) to solve
 * 2D motion planning problems in obstacle-laden environments.
 *
 * Supported algorithms:
 *   - RRT  (Rapidly-exploring Random Tree)
 *   - PRM  (Probabilistic Roadmap Method)
 *
 * Usage:
 *   ./GeneratePaths <path_to_environment_file> <RRT|PRM>
 *
 * Input:
 *   Environment file (.txt) with polygon obstacles (see parse format below)
 *
 * Output:
 *   Path waypoints appended to paths-<algo>/<filename>, separated by '@'.
 *   Each solution includes (x, y) coordinates and the robot radius used.
 *
 * Fixed parameters:
 *   - Start position: (-36.6031, -36.4332)
 *   - Goal position:  (36.0982, 36.363)
 *   - Arena bounds:   [-40, 40] × [-40, 40]
 *   - Robot radius:   Random in [0.5, 1.5] (varies per run)
 *   - Solve timeout:  26 seconds
 */

#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRT.h>
#include <ompl/geometric/planners/prm/PRM.h>
#include <ompl/base/spaces/SE2StateSpace.h>
#include <iostream>
#include <fstream>
#include <vector>
#include <utility>
#include <cmath>
#include <random>

// Namespace aliases for convenience
namespace ob = ompl::base;
namespace og = ompl::geometric;

// ═══════════════════════════════════════════════════════════════════════════
// OBSTACLE REPRESENTATION & COLLISION CHECKING
// ═══════════════════════════════════════════════════════════════════════════

/**
 * Polygon structure — represents a single obstacle as a list of vertices.
 */
struct Polygon {
    std::vector<std::pair<double, double>> vertices;
};

/**
 * Check if a given point (x, y) lies inside any of the obstacle polygons.
 *
 * Uses the ray-casting algorithm:
 * Cast a horizontal ray from the point to the right (+x direction).
 * Count how many polygon edges the ray crosses. If odd → inside.
 *
 * @param x, y       The query point
 * @param obstacles  Vector of obstacle polygons
 * @return true if the point is inside any obstacle
 */
bool isPointInObstacle(double x, double y, const std::vector<Polygon> &obstacles) {
    for (const auto &polygon : obstacles) {
        int n = polygon.vertices.size();
        bool inside = false;
        for (int i = 0, j = n - 1; i < n; j = i++) {
            auto [xi, yi] = polygon.vertices[i];
            auto [xj, yj] = polygon.vertices[j];
            // Ray-casting: check if horizontal ray from (x,y) crosses edge (i,j)
            if (((yi > y) != (yj > y)) &&
                (x < (xj - xi) * (y - yi) / (yj - yi) + xi)) {
                inside = !inside;
            }
        }
        if (inside) return true;
    }
    return false;
}


// ═══════════════════════════════════════════════════════════════════════════
// SCENE CLASS — Manages obstacles and environment boundaries
// ═══════════════════════════════════════════════════════════════════════════

class Scene {
public:
    std::vector<Polygon> GetObstacles() const {
        return obstacles;
    }

    /**
     * Load obstacle polygons from an environment file.
     *
     * File format:
     *   Line 1: Number of polygons
     *   Remaining: For each polygon — vertex count, then (x, y) pairs
     */
    void LoadObstacles(const std::string &filename) {
        std::ifstream infile(filename);
        if (!infile) {
            std::cerr << "Could not open the polygon file!" << std::endl;
            exit(1);
        }

        int numPolygons;
        infile >> numPolygons;

        for (int i = 0; i < numPolygons; ++i) {
            int numVertices;
            infile >> numVertices;

            Polygon polygon;
            for (int j = 0; j < numVertices; ++j) {
                double x, y;
                infile >> x >> y;
                polygon.vertices.emplace_back(x, y);
            }
            obstacles.push_back(polygon);
        }
    }

    void SetBoundaries(double minX, double maxX, double minY, double maxY) {
        mazeMinX = minX;
        mazeMaxX = maxX;
        mazeMinY = minY;
        mazeMaxY = maxY;
    }

    double getMinX() const { return mazeMinX; }
    double getMaxX() const { return mazeMaxX; }
    double getMinY() const { return mazeMinY; }
    double getMaxY() const { return mazeMaxY; }

private:
    std::vector<Polygon> obstacles;
    double mazeMinX = -40;
    double mazeMaxX = 40;
    double mazeMinY = -40;
    double mazeMaxY = 40;
};

Scene m_scene;  // Global scene instance


// ═══════════════════════════════════════════════════════════════════════════
// RRT PLANNER
// ═══════════════════════════════════════════════════════════════════════════

std::vector<std::pair<double, double>> rrtPath;  // Stores the computed RRT path

/**
 * Plan a path using the RRT (Rapidly-exploring Random Tree) algorithm.
 *
 * RRT works by incrementally building a tree from the start state:
 * 1. Sample a random point in the state space
 * 2. Find the nearest existing node in the tree
 * 3. Extend the tree toward the random point (if collision-free)
 * 4. Repeat until the goal is reached
 *
 * After finding a solution, OMPL's simplifySolution() is used to
 * reduce unnecessary waypoints.
 *
 * @param radius  Robot radius used for collision checking (clearance)
 */
void planRRT(double radius) {
    double robotRadius = radius;
    int num_checks = 20;  // Number of points sampled around the robot's circumference

    // ── Define state space: SE(2) = position (x, y) + orientation (θ) ──
    auto space = std::make_shared<ob::SE2StateSpace>();
    ob::RealVectorBounds bounds(2);
    bounds.setLow(-100);
    bounds.setHigh(100);
    space->setBounds(bounds);

    // ── Initialize OMPL SimpleSetup ─────────────────────────────────────
    auto ss = std::make_shared<og::SimpleSetup>(space);

    // Start state: bottom-left corner
    ob::ScopedState<ob::SE2StateSpace> startState(space);
    startState->setX(-36.6031);
    startState->setY(-36.4332);
    startState->setYaw(0.0);

    // Goal state: top-right corner
    ob::ScopedState<ob::SE2StateSpace> goalState(space);
    goalState->setX(36.0982);
    goalState->setY(36.363);
    goalState->setYaw(0.0);

    ss->setStartAndGoalStates(startState, goalState);

    // ── State validity checker ──────────────────────────────────────────
    // A state is valid if:
    //   1. The robot (with its radius) stays within maze boundaries
    //   2. No point on the robot's circumference intersects an obstacle
    auto obstacles = m_scene.GetObstacles();

    ss->setStateValidityChecker([&](const ob::State *state) {
        const auto *se2state = state->as<ob::SE2StateSpace::StateType>();
        double x = se2state->getX();
        double y = se2state->getY();

        // Boundary check (robot must fit entirely within arena)
        if (x - robotRadius < m_scene.getMinX() || x + robotRadius > m_scene.getMaxX() ||
            y - robotRadius < m_scene.getMinY() || y + robotRadius > m_scene.getMaxY()) {
            return false;
        }

        // Collision check: sample points around robot's circumference
        for (int i = 0; i < num_checks; ++i) {
            double angle = 2 * M_PI * i / num_checks;
            double check_x = x + robotRadius * cos(angle);
            double check_y = y + robotRadius * sin(angle);
            if (isPointInObstacle(check_x, check_y, obstacles)) {
                return false;
            }
        }
        return true;
    });

    // Higher resolution = more precise collision checking (but slower)
    ss->getSpaceInformation()->setStateValidityCheckingResolution(0.003);

    // ── Set RRT as the planner and solve ────────────────────────────────
    auto planner = std::make_shared<og::RRT>(ss->getSpaceInformation());
    ss->setPlanner(planner);

    ob::PlannerStatus solved = ss->solve(26.0);  // 26-second timeout

    if (solved) {
        std::cout << "Found solution:\n";
        ss->simplifySolution();             // Remove redundant waypoints
        og::PathGeometric path = ss->getSolutionPath();
        path.printAsMatrix(std::cout);      // Print to stdout

        // Store path points for file output
        rrtPath.clear();
        for (size_t j = 0; j < path.getStateCount(); ++j) {
            const auto *state = path.getState(j)->as<ob::SE2StateSpace::StateType>();
            rrtPath.push_back({state->getX(), state->getY()});
        }
    } else {
        std::cout << "No solution found.\n";
    }
}


// ═══════════════════════════════════════════════════════════════════════════
// PRM PLANNER
// ═══════════════════════════════════════════════════════════════════════════

std::vector<std::pair<double, double>> prmPath;  // Stores the computed PRM path

/**
 * Plan a path using the PRM (Probabilistic Roadmap) algorithm.
 *
 * PRM works in two phases:
 * 1. Construction: Sample random valid configurations and connect nearby
 *    ones with collision-free edges to build a roadmap graph
 * 2. Query: Search the roadmap for a path from start to goal
 *
 * PRM is better for multi-query scenarios (same environment, many start/goals)
 * while RRT is better for single-query problems.
 *
 * @param radius  Robot radius for collision checking
 */
void planPRM(double radius) {
    double robotRadius = radius;
    int num_checks = 20;

    auto space = std::make_shared<ob::SE2StateSpace>();
    ob::RealVectorBounds bounds(2);
    bounds.setLow(-100);
    bounds.setHigh(100);
    space->setBounds(bounds);

    auto ss = std::make_shared<og::SimpleSetup>(space);

    ob::ScopedState<ob::SE2StateSpace> startState(space);
    startState->setX(-36.6031);
    startState->setY(-36.4332);
    startState->setYaw(0.0);

    ob::ScopedState<ob::SE2StateSpace> goalState(space);
    goalState->setX(36.0982);
    goalState->setY(36.363);
    goalState->setYaw(0.0);

    ss->setStartAndGoalStates(startState, goalState);

    auto obstacles = m_scene.GetObstacles();

    // Same validity checker as RRT
    ss->setStateValidityChecker([&](const ob::State *state) {
        const auto *se2state = state->as<ob::SE2StateSpace::StateType>();
        double x = se2state->getX();
        double y = se2state->getY();

        if (x - robotRadius < m_scene.getMinX() || x + robotRadius > m_scene.getMaxX() ||
            y - robotRadius < m_scene.getMinY() || y + robotRadius > m_scene.getMaxY()) {
            return false;
        }

        for (int i = 0; i < num_checks; ++i) {
            double angle = 2 * M_PI * i / num_checks;
            double check_x = x + robotRadius * cos(angle);
            double check_y = y + robotRadius * sin(angle);
            if (isPointInObstacle(check_x, check_y, obstacles)) {
                return false;
            }
        }
        return true;
    });

    ss->getSpaceInformation()->setStateValidityCheckingResolution(0.003);

    auto planner = std::make_shared<og::PRM>(ss->getSpaceInformation());
    ss->setPlanner(planner);

    ob::PlannerStatus solved = ss->solve(26.0);

    if (solved) {
        std::cout << "Found solution:\n";
        ss->simplifySolution();
        og::PathGeometric path = ss->getSolutionPath();
        path.printAsMatrix(std::cout);

        prmPath.clear();
        for (size_t j = 0; j < path.getStateCount(); ++j) {
            const auto *state = path.getState(j)->as<ob::SE2StateSpace::StateType>();
            prmPath.push_back({state->getX(), state->getY()});
        }
    } else {
        std::cout << "No solution found.\n";
    }
}


// ═══════════════════════════════════════════════════════════════════════════
// MAIN — Parse args, load obstacles, plan, and save results
// ═══════════════════════════════════════════════════════════════════════════

int main(int argc, char *argv[]) {
    if (argc != 3) {
        std::cerr << "Usage: " << argv[0] << " <path_to_polygons_file> <RRT|PRM>" << std::endl;
        return 1;
    }

    std::string obsts_file = argv[1];    // Environment file path
    std::string algorithm = argv[2];      // "RRT" or "PRM"

    // Load obstacles from file
    m_scene.LoadObstacles(obsts_file);
    m_scene.SetBoundaries(-40, 40, -40, 40);

    // Randomize robot radius between 0.5 and 1.5 for each run
    // This creates path diversity since different radii produce different solutions
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<> dis(0.5, 1.5);
    double robotRadius = dis(gen);

    std::cout << "Robot radius: " << robotRadius << std::endl;

    // Run the selected planning algorithm
    if (algorithm == "RRT") {
        planRRT(robotRadius);
    } else if (algorithm == "PRM") {
        planPRM(robotRadius);
    } else {
        std::cerr << "Invalid algorithm specified. Use 'RRT' or 'PRM'." << std::endl;
        return 1;
    }

    // ── Save path to output file ────────────────────────────────────────
    // Extract just the filename from the full path (e.g., "data/env1.txt" → "env1.txt")
    std::string baseName(obsts_file);
    size_t lastSlash = baseName.rfind('/');
    if (lastSlash != std::string::npos) {
        baseName = baseName.substr(lastSlash + 1);
    }

    // Append path data to the algorithm-specific output file
    // Format: @ separator, then (x y) per line, then robot radius
    std::ostringstream filePath;
    if (algorithm == "RRT"){
        filePath << "paths-rrt/" << baseName;
        std::ofstream outFile(filePath.str(), std::ios::app);   // Append mode
        outFile << "@" << std::endl;
        for (const auto &point : rrtPath){
            outFile << point.first << " " << point.second << std::endl;
        }
        outFile << "Robot Radius:" << " " << robotRadius << std::endl;
    } else if (algorithm == "PRM") {
        filePath << "paths-prm/" << baseName;
        std::ofstream outFile(filePath.str(), std::ios::app);
        outFile << "@" << std::endl;
        for (const auto &point : prmPath){
            outFile << point.first << " " << point.second << std::endl;
        }
        outFile << "Robot Radius:" << " " << robotRadius << std::endl;
    }

    return 0;
}