"""
This module contains PathFinder which implements a time-expanded pathfinding
algorithm for multiple drones on a shared graph with hub capacity limits and
link capacities.
It supports waiting at hubs, multi-turn traversal for restricted zones, and
reservation bookkeeping to prevent over-capacity conflicts.
"""
from typing import List, Any, Dict
import heapq
from class_def import Graph, Hub, Drone, ZoneType


class PathFinder:
    """
    Multi-drone path planner.

    Args:
        graph: Graph object containing hubs, connections,
        and adjacency information.
        start_hub: Hub instance representing the starting hub for all drones.
        end_hub: Hub instance representing the goal hub for all drones.
        num_drones: Number of Drone objects to create and plan for.

    Attributes:
        drones: List of Drone objects created for this planning session.
        reservations: Dictionary mapping
            turn -> {location_or_connection_name: count}
                      representing how many drones are
                        reserved at each hub/connection per turn.
    """

    def __init__(self,
                 graph: Graph,
                 start_hub: Hub,
                 end_hub: Hub,
                 num_drones: int) -> None:

        self.graph = graph
        self.start_hub = start_hub
        self.goal_hub = end_hub
        self.drones = []
        self.reservations: dict[int, dict] = {}

        id = 1
        for i in range(num_drones):
            drone = Drone(id)
            self.drones.append(drone)
            id += 1
        graph.drones = self.drones

    def output(self) -> Dict:
        """
        Build a output mapping of turn -> list of drone-location strings.

        The output format contains, for each turn,
        a list of strings like "D1-hubname"
        representing drones that moved to a new hub on that turn.
        Waiting or repeated entries are collapsed so a drone
        is only reported for turns when its place changes.

        Returns:
            A dict keyed by turn (int) with values lists
            of strings representing placements.
        """
        output: dict[int, list] = {}
        for drone in self.drones:
            for (place, turn) in drone.path:
                if turn == 0:
                    prev_place = place
                    continue
                if place != prev_place:
                    output.setdefault(turn, [])
                    output_format = f"D{drone.drone_id}-{place}"
                    if output_format not in output[turn]:
                        output[turn].append(output_format)
                prev_place = place
        return output

    def plan_all_drones(self) -> None:
        """
        Plan paths for all drones and record reservations.

        For each drone this method:
            - calls find_path() to get a time-indexed path for the drone,
            - assigns the path to drone.path,
            - updates hub occupancy reservations for each step,
            - updates connection reservations when a drone
              transits across a connection.

        Raises:
            RuntimeError: If no feasible path is found for any drone.
        """
        for drone in self.drones:
            path = self.find_path(drone)
            if path is None:
                raise RuntimeError(f"no path found for {drone.drone_id}")
            drone.path = path
            for (hub_name, turn) in path:
                self.reservations.setdefault(turn, {})
                self.reservations[turn][hub_name] = (
                    self.reservations[turn].get(
                        hub_name, 0) + 1)

            for (place_a, turn_a), (place_b, turn_b) in zip(path, path[1:]):
                if place_a == place_b or turn_b - turn_a != 1:
                    continue
                if (place_a not in self.graph.hubs or
                        place_b not in self.graph.hubs):
                    continue
                connection = self.graph.get_connection(place_a, place_b)
                key = connection.get_name()
                self.reservations[turn_b][key] = self.reservations[turn_b].get(
                    key, 0) + 1

    def find_path(self, drone: Drone) -> Any:
        """
        Find a time-indexed path for a single drone using a best-first search.

        The search state is (hub_name, turn). The open list is
        prioritized by turn, then by hub priority
        (PRIORITY zones are preferred). The search supports
        waiting at the current hub (increment turn by 1),
        traversing a neighbor hub with cost 1 or 2 depending on destination
        zone, and checking capacity constraints on hubs and link (connection)
        capacities using self.reservations.

        Args:
            drone: Drone instance for which to find a path
            (Currently only used
                   for ID assignment / bookkeeping, not for constraints.)

        Returns:
            A list of (location_label, turn) tuples representing the
            planned path if a path is found, otherwise None.
        """
        start_turn = 0
        open_list = [(start_turn, 1, self.start_hub.name)]
        previous: dict = {}  # (hub, turn) -> (previoushub, previousturn)
        visited = set()

        while open_list:
            turn, _, hub_name = heapq.heappop(open_list)
            if (hub_name, turn) in visited:
                continue
            visited.add((hub_name, turn))
            current_hub = self.graph.get_hub(hub_name)
            if current_hub == self.goal_hub:
                return self.reconstruct_path(previous, (hub_name, turn))

            candidates: list[tuple[Hub, int, tuple | None]] = [
                (current_hub, turn + 1, None)
            ]  # waiting option

            neighbors = self.graph.get_neighbors(hub_name)
            for neighbor_hub in neighbors:
                cost = self.graph.get_cost(neighbor_hub)
                next_turn = turn + cost

                if cost == 2:
                    connection = self.graph.get_connection(
                        hub_name, neighbor_hub.name)
                    link_used = self.reservations.get(
                        turn + 1, {}).get(connection.get_name(), 0)
                    if link_used >= connection.max_link_capacity:
                        continue
                    transit_step = (connection.get_name(), turn + 1)
                else:
                    connection = self.graph.get_connection(
                        hub_name, neighbor_hub.name)
                    link_used = self.reservations.get(
                        turn + 1, {}).get(connection.get_name(), 0)
                    if link_used >= connection.max_link_capacity:
                        continue
                    transit_step = None

                candidates.append((neighbor_hub, next_turn, transit_step))

            for next_hub, next_turn, transit_step in candidates:
                state = (next_hub.name, next_turn)
                if state in visited:
                    continue
                occupied = self.reservations.get(
                    next_turn, {}).get(next_hub.name, 0)
                is_unlimited = (next_hub.name in
                                (self.start_hub.name, self.goal_hub.name))
                if not is_unlimited and occupied >= next_hub.max_drones:
                    continue
                if state not in previous:
                    previous[state] = (hub_name, turn, transit_step)
                    heapq.heappush(open_list, (
                        next_turn, 0 if
                        next_hub.zone == ZoneType.PRIORITY else 1,
                        next_hub.name))

        return None

    def reconstruct_path(self, parent: dict, end_state: tuple) -> List:
        """
        Reconstruct a path from the parent dictionary produced by find_path.

        Args:
            parent: Mapping from (hub_name, turn) ->
                (prev_hub_name, prev_turn, transit_step).
            end_state: The terminal state (hub_name, turn).

        Returns:
            A list of (label, turn) states describing the full
            time-indexed path from start to goal.
        """
        path = []
        state = end_state

        while state in parent:
            path.append(state)
            prev_name, prev_turn, transit_step = parent[state]
            if transit_step is not None:
                path.append(transit_step)
            state = (prev_name, prev_turn)
        path.append(state)
        path.reverse()
        return path
