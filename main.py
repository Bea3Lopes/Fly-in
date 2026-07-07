from class_def import Graph
from parser import Parser
from pathfinder import PathFinder
from graph import Simulation
import sys


if __name__ == "__main__":

    if len(sys.argv) != 2:
        raise Exception("Usage: python3 main.py <map_file>")
    map_path = sys.argv[1]

    try:
        parser = Parser()
        hubs, connections, nb_drones = parser.parse(map_path)

        graph = Graph(hubs, connections)

        start = graph.get_hub("start")
        goal = graph.get_hub("goal")

        pathfinder = PathFinder(graph, start, goal, nb_drones)
        pathfinder.plan_all_drones()

        output = pathfinder.output()
        for turn in output:
            print(*output[turn])

        simulation = Simulation(graph)
        simulation.simulation()

    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)
