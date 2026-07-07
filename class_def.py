"""
Core domain model definitions: Hub, Connection, Graph, and Drone.

This module defines the data structures used by the parser, pathfinder and
visualization:
  - ZoneType: enumeration for hub zoning.
  - Hub: pydantic model representing a location/hub in the graph.
  - Connection: pydantic model representing a directional link between hubs.
  - Graph: runtime graph with adjacency lists, hub lookup and helper methods.
  - Drone: a simple container for drone id and planned path.

Hub names must not contain dashes or spaces. Connection names are represented
as "from-to" using Connection.get_name(). Graph stores connections keyed by
(from, to) tuples and maintains adjacency lists for neighbor lookup.
"""
from typing import Optional, List
from enum import Enum
from typing_extensions import Self
from pydantic import BaseModel, Field, model_validator


class ZoneType(Enum):
    """
    Enumeration of hub zone types that affect traversal cost and permissions.

    Values:
        NORMAL: Default zone, normal traversal cost.
        BLOCKED: Zone that is not traversable.
        RESTRICTED: Traversal into restricted zones costs more (2 turns).
        PRIORITY: Zone that should be preferred by the planner (ties broken).
    """
    NORMAL = "normal"
    BLOCKED = "blocked"
    RESTRICTED = "restricted"
    PRIORITY = "priority"


class Hub(BaseModel):
    """
    Represents a location (hub) in the graph.

    Attributes:
        name: Unique hub name (no dashes or spaces).
        coord: Tuple (x, y) representing coordinates in simulation space.
        zone: ZoneType enum value controlling cost and priority.
        color: Optional color string for visualization.
        max_drones: Maximum drones allowed to occupy this hub in a single turn.
    """
    name: str = Field(min_length=3)
    coord: tuple
    zone: ZoneType = Field(default=ZoneType.NORMAL)
    color: Optional[str] = Field(default=None)
    max_drones: int = Field(default=1)

    @model_validator(mode='after')
    def hub_validator(self) -> Self:
        """
        Validate Hub fields after model creation.

        Ensures that the name does not contain dashes or spaces, that color
        (if provided) is a single word, and that max_drones is positive.
        """
        if "-" in self.name:
            raise ValueError(f"Hub name {self.name} can't contain dashes")
        if " " in self.name:
            raise ValueError(f"Hub name {self.name} can't contain spaces")
        if self.color is not None and " " in self.color:
            raise ValueError(
                f"Color '{self.color} for hub '{self.name}' must be a"
                " single word"
            )
        if self.max_drones < 1:
            raise ValueError(
                f"max_drones for hub '{self.name} must be a"
                " positive integer"
            )
        return self


class Connection(BaseModel):
    """
    Represents a directed connection between two hubs.

    Attributes:
        from_hub: Name of origin hub.
        to_hub: Name of destination hub.
        max_link_capacity: The maximum number of drones that can traverse
                           this connection on the same intermediate turn.
    """
    from_hub: str
    to_hub: str
    max_link_capacity: Optional[int] = Field(ge=1, default=1)

    def get_traversal_cost(self, to_hub: Hub) -> int:
        """
        Return traversal cost (in turns) for moving into `to_hub`.

        Restricted hubs cost 2 turns, others cost 1.

        Args:
            to_hub: Destination Hub instance.

        Returns:
            int: traversal cost in turns.
        """
        if to_hub.zone == ZoneType.RESTRICTED:
            return 2
        return 1

    def get_name(self) -> str:
        """
        Return a canonical string name for this
        connection in the form "from-to".

        Returns:
            str: connection name.
        """
        return f"{self.from_hub}-{self.to_hub}"


class Graph:
    """
    Runtime graph structure with hub and connection
    lookups and adjacency lists.

    Attributes:
        hubs: dict mapping hub_name -> Hub instance.
        connections: dict mapping (from_name, to_name) -> Connection instance.
        adjacency: dict mapping hub_name -> list of neighbor hub names.
        drones: list of Drone objects attached to this graph (optional).
    """

    def __init__(self,
                 hubs_list: list[Hub],
                 connections_list: list[Connection]) -> None:

        self.hubs: dict[str, Hub] = {}  # {hub_name: Hub object}
        self.connections: dict[tuple, Connection] = {}
        # {(from_name, to_name): Connection obj}
        self.adjacency: dict[str, list] = {}  # {hub_name: [neighbor_names]}
        self.drones: list[Drone] = []

        for hub in hubs_list:
            self.hubs[hub.name] = hub
            self.adjacency[hub.name] = []

        for connection in connections_list:
            from_name = connection.from_hub
            to_name = connection.to_hub

            self.adjacency[from_name].append(to_name)
            self.connections[(from_name, to_name)] = connection

    def get_neighbors(self, hub_name: str) -> List[Hub]:
        """
        Return a list of neighbor Hub objects for a given hub name,
        excluding BLOCKED zones.

        Args:
            hub_name: Name of the hub to query.

        Returns:
            List[Hub]: Neighbor hubs that are not BLOCKED.
        """
        neighbors: list[Hub] = []

        for neighbor_hub in self.adjacency[hub_name]:
            hub = self.get_hub(neighbor_hub)
            if hub.zone != ZoneType.BLOCKED:
                neighbors.append(hub)

        return neighbors

    def get_cost(self, hub: Hub) -> int:
        """
        Return traversal cost associated with entering the provided hub.

        Args:
            hub: Hub instance.

        Returns:
            int: cost in turns (1 for NORMAL/PRIORITY, 2 for RESTRICTED).
        """
        if hub.zone == ZoneType.NORMAL:
            return 1
        elif hub.zone == ZoneType.RESTRICTED:
            return 2
        elif hub.zone == ZoneType.PRIORITY:
            return 1
        return 0

    def get_connection(self, from_hub: str, to_hub: str) -> Connection:
        """
        Lookup a Connection object given origin and destination hub names.

        Args:
            from_hub: Origin hub name.
            to_hub: Destination hub name.

        Returns:
            Connection or None if not found.
        """
        return self.connections[(from_hub, to_hub)]

    def get_hub(self, hub_name: str) -> Hub:
        """
        Lookup a Hub by name.

        Args:
            hub_name: Name of the hub.

        Returns:
            Hub instance or None if not found.
        """
        return self.hubs[hub_name]


class Drone:
    """
    Lightweight drone record that holds an id and the planned path.

    Attributes:
        drone_id: Integer identifier.
        path: List of (label, turn) tuples representing the time-indexed path.
    """

    def __init__(self, drone_id: int) -> None:
        self.drone_id = drone_id
        self.path: list[tuple[Hub, int]] = []
