*This project has been created as part of the 42 curriculum by besoares.*

# Fly-in

## Description

Fly-in is a drone routing simulator that plans time-indexed paths for a fleet of drones moving across a directed graph of zones, then visualises the result as an animated pygame window.

Each zone (hub) has a capacity, a type, and optional color metadata. Connections between zones can also carry capacity limits. The planner finds conflict-free routes for all drones simultaneously, respecting every constraint, and outputs the step-by-step movement log required by the subject.

## Algorithm & implementation strategy

Time-expanded state space: states are (hub_name, turn). Transitions are wait (turn+1) or move to neighbor (turn+cost).

Traversal costs: NORMAL/PRIORITY = 1 turn, RESTRICTED = 2 turns (implemented in Connection.get_traversal_cost / Graph.get_cost).

Reservations: after each planned path is accepted, hub and connection occupancies are recorded per-turn to prevent over-capacity conflicts for subsequent drones (simple greedy sequential planning).

Priority handling: PRIORITY zones bias the open list to prefer those hubs (tie-breaker).

Data modelling: hubs and connections are validated with pydantic models (class_def.py). Graph holds adjacency and connection objects; PathFinder builds Drone objects and assigns time-indexed paths.

This approach is simple, deterministic, and appropriate for small maps; it is effectively a MAPF-style greedy planner using time-expanded search and capacity reservations.

## Visual representation & UX

Implemented in graph.py using pygame:
-Hubs drawn as colored circles with labels.
-Connections drawn as lines.
-Each drone is a small white circle with its ID label, smoothly interpolated between hub coordinates during an animation tick.
-Controls: SPACE — next turn animation; R — restart; Q or window close — quit.
-A background.png placed in the project root is rendered as the scene background.

---

## Instructions

### Requirements
* Python 3.8+
* Dependencies listed in requirements.txt

### Basic commands (Makefile):

* Initialize and install deps:
make install

* Run simulation (uses default map or set MAP):
make run
make run MAP=maps/easy/01_linear_path.txt

* Linting:
make lint

The Makefile creates a virtualenv in venv by default. Linters are configured to exclude the venv directory.

---

## Project layout (key files)

class_def.py — data models (Hub, Connection, Graph, Drone)
parser.py — parse textual map config into models
pathfinder.py — planning / PathFinder implementation
graph.py — pygame visualization / Simulation
Makefile, requirements.txt (optional), maps/ (example maps)

---

## Resources

Multi-Agent Path Finding (MAPF) overview / literature (search for "MAPF time-expanded A*")
Dijkstra / A* algorithm descriptions (textbooks & online tutorials)
pygame docs: https://www.pygame.org/docs/
pydantic docs: https://pydantic-docs.helpmanual.io/

### AI usage disclosure

Add and improve docstrings across the codebase
Draft this README content. AI-assisted edits focused on documentation, lint configuration, and README writing only;
