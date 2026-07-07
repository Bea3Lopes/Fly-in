"""
Visualization utilities for the drone delivery simulation using pygame.

This module defines the Simulation class which renders the graph of hubs,
connections, and animated drone movements. It expects a `Graph` object (see
class_def.py) containing hubs, connections, and drones. The Simulation class
contains helper methods to convert hub coordinates to screen pixels, compute
bounds, retrieve hub coordinates for interpolated path positions, and run the
main pygame loop.

The module does not attempt to manage game loop resources beyond initializing
pygame and rendering frames; the caller should ensure the environment supports
pygame and that "background.png" is available in the working directory.
"""
import pygame
from class_def import Graph, Hub, Drone
from typing import Any, Iterable


class Simulation:
    """
    A visual simulation of drones moving on a graph.

    Attributes:
        graph (Graph): The graph to render. The Graph instance must provide
            hubs, connections and a list of Drone objects with planned paths.
    """

    def __init__(self, graph: Graph) -> None:
        """
        Create a Simulation for a given graph.

        Args:
            graph: The Graph instance containing hubs, connections, and
                   drones to visualize.
        """
        self.graph = graph

    def get_hub_at_turn(self, drone: Drone, turn: int) -> Any:
        """
        Determine the hub (or connection label) where a drone is located at
        a given turn.

        The drone.path is expected to be a list of
            (hub_or_connection_name, turn) tuples sorted by turn.

        Args:
            drone: Drone object with a `path` attribute.
            turn: The turn index to query.

        Returns:
            The name of the hub or connection where the drone is at `turn`.
        """
        current_hub = drone.path[0][0]

        for hub_name, hub_turn in drone.path:
            if hub_turn <= turn:
                current_hub = hub_name
            else:
                break
        return current_hub

    def get_coord_bounds(self, hubs: Iterable[Hub]) -> tuple:
        """
        Compute bounding box (min_x, max_x, min_y, max_y) for a set of hubs.

        Args:
            hubs: Iterable of Hub objects

        Returns:
            A tuple (min_x, max_x, min_y, max_y) giving coordinate bounds.
        """
        x_coords = [hub.coord[0] for hub in hubs]
        y_coords = [hub.coord[1] for hub in hubs]

        return min(x_coords), max(x_coords), min(y_coords), max(y_coords)

    def hub_coord_to_pixel(self,
                           hub_coord: tuple,
                           bounds: tuple,
                           window_size: tuple) -> tuple:
        """
        Convert hub coordinate in simulation space to a pixel
        position on the screen.

        Handles normalization and padding so that hubs are positioned
        within the window with margins.

        Args:
            hub_coord: (x, y) tuple in simulation coordinates.
            bounds: (min_x, max_x, min_y, max_y) bounding box
                returned by get_coord_bounds.
            window_size: (width, height) of the pygame window in pixels.

        Returns:
            (pixel_x, pixel_y) as integer pixel coordinates
                suitable for pygame drawing.
        """
        padding = 50

        min_x, max_x, min_y, max_y = bounds
        width, height = window_size

        available_width = width - (2 * padding)
        available_height = height - (2 * padding)

        if max_x == min_x:
            normalized_x = 0.5
        else:
            normalized_x = (hub_coord[0] - min_x) / (max_x - min_x)

        if max_y == min_y:
            normalized_y = 0.5
        else:
            normalized_y = (hub_coord[1] - min_y) / (max_y - min_y)

        pixel_x = padding + (normalized_x * available_width)
        pixel_y = height - (padding + (normalized_y * available_height))

        return (int(pixel_x), int(pixel_y))

    def get_coord_path(self, hub_name: str) -> Any:
        """
        Return the coordinate corresponding to a hub name or
            to a connection label.

        Args:
            hub_name: A hub name or a connection label "from-to".

        Returns:
            (x, y) coordinate tuple, or None if not resolvable.
        """

        if "-" in hub_name:
            from_name, to_name = hub_name.split("-", 1)

            from_hub = self.graph.get_hub(from_name)
            to_hub = self.graph.get_hub(to_name)

            if from_hub and to_hub:
                x = (from_hub.coord[0] + to_hub.coord[0]) / 2
                y = (from_hub.coord[1] + to_hub.coord[1]) / 2

                return (x, y)
        else:
            hub = self.graph.get_hub(hub_name)
            if hub is not None:
                return hub.coord
        return None

    def simulation(self) -> None:
        """
        Run the pygame-based simulation loop.

        The loop renders the graph background, hub nodes, connections and
        animated drones. Controls:
            - SPACE: animate the next turn
            - R: reset to turn 0
            - Q or window close: exit simulation

        Notes:
            - Expects a "background.png" to be present in
                the working directory.
            - Uses the Graph object set on this Simulation instance to obtain
              hubs, connections and drones. Drone path entries are expected to
              contain (label, turn) tuples.
        """
        clock = pygame.time.Clock()
        current_turn = 0
        max_turn = max(
            turn for drone in self.graph.drones for _, turn in drone.path)
        animation_progress = 1.0
        animation = False
        animation_speed = 2.0
        pygame.init()
        window_size = (1024, 576)
        color = (255, 255, 255)
        position = (0, 0)
        bounds = self.get_coord_bounds(self.graph.hubs.values())

        canvas = pygame.display.set_mode(window_size)
        pygame.display.set_caption("Fly-In")
        image = pygame.image.load("background.png")

        exit = False
        while not exit:
            canvas.fill(color)
            canvas.blit(image, dest=position)

            dt = clock.tick(60) / 1000

            if animation:
                animation_progress += animation_speed * dt

                if animation_progress >= 1.0:
                    animation_progress = 1.0
                    animation = False
                    current_turn += 1

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    exit = True

                elif event.type == pygame.KEYDOWN:
                    if (event.key == pygame.K_SPACE and not animation
                            and current_turn < max_turn):
                        animation_progress = 0.0
                        animation = True

                    if event.key == pygame.K_r:
                        current_turn = 0
                        animation_progress = 0.0
                        animation = False

                    if event.key == pygame.K_q:
                        exit = True

            font = pygame.font.Font(None, 30)
            turn_text = font.render(f"Turn: {current_turn}", True, (0, 0, 0))
            canvas.blit(turn_text, (20, 20))

            for (from_name, to_name), connection in (
                    self.graph.connections.items()):
                from_hub = self.graph.get_hub(from_name)
                to_hub = self.graph.get_hub(to_name)

                from_pixel = self.hub_coord_to_pixel(from_hub.coord,
                                                     bounds, window_size)
                to_pixel = self.hub_coord_to_pixel(to_hub.coord,
                                                   bounds, window_size)

                pygame.draw.line(canvas, (100, 100, 100), from_pixel,
                                 to_pixel, width=2)

            for hub_name, hub in self.graph.hubs.items():
                pixel_pos = self.hub_coord_to_pixel(hub.coord, bounds,
                                                    window_size)
                x, y = pixel_pos
                label_margin = 4

                color_hub: pygame.Color
                if hub.color is None:
                    color_hub = pygame.Color("gray")
                else:
                    try:
                        color_hub = pygame.Color(hub.color)
                    except ValueError:
                        color_hub = pygame.Color("gray")

                pygame.draw.circle(canvas, color_hub, pixel_pos, radius=20)

                font = pygame.font.Font(None, 12)
                text = font.render(hub_name, True, (0, 0, 0))
                text_rect = text.get_rect()
                text_rect.centerx = x
                text_rect.top = y + 20 + label_margin
                canvas.blit(text, text_rect)

            for drone in self.graph.drones:

                if animation:
                    t = animation_progress
                    next_turn = current_turn + 1
                else:
                    t = 0
                    next_turn = current_turn

                from_hub_name = self.get_hub_at_turn(drone, current_turn)
                to_hub_name = self.get_hub_at_turn(drone, next_turn)

                from_coord = self.get_coord_path(from_hub_name)
                to_coord = self.get_coord_path(to_hub_name)

                t = animation_progress

                x = from_coord[0] + (to_coord[0] - from_coord[0]) * t
                y = from_coord[1] + (to_coord[1] - from_coord[1]) * t

                pixel_pos = self.hub_coord_to_pixel((x, y),
                                                    bounds, window_size)

                pygame.draw.circle(canvas, (255, 255, 255), pixel_pos, 8)

                font = pygame.font.Font(None, 15)
                drone_id = f"D{drone.drone_id}"
                text = font.render(drone_id, True, (0, 0, 0))
                text_rect = text.get_rect()
                x, y = pixel_pos
                text_rect.centerx = x
                text_rect.top = y - label_margin
                canvas.blit(text, text_rect)

            font = pygame.font.Font(None, 20)
            help_text = "SPACE - Next Turn    R - Restart    Q - Quit"
            text_surface = font.render(help_text, True, (0, 0, 0))
            text_rect = text_surface.get_rect()
            text_rect.centerx = window_size[0] // 2
            text_rect.bottom = window_size[1] - 10
            canvas.blit(text_surface, text_rect)

            pygame.display.flip()

            pygame.display.update()
