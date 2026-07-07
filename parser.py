"""
Configuration file parser for the drone routing system.

This module reads a line-oriented configuration file describing the start and
end hubs, intermediate hubs, connections (with optional attributes) and number
of drones. It converts the raw configuration into Hub and Connection
dictionaries suitable for creating Hub and Connection model instances.

The expected file format is text lines with "KEY: VALUE". Supported keys:
    - start_hub: "name x y [optional_attributes]"
    - end_hub: "name x y [optional_attributes]"
    - hub: repeatable, same format as above for intermediate hubs
    - connection: "from-to [optional_attributes]"
    - nb_drones: integer

Every error raised by this module is a ParserError carrying a message that
states, whenever possible, the offending line number and the cause of the
failure, as required by the project subject.
"""
from typing import Any, Dict, List, Tuple
from pydantic import ValidationError
from class_def import Hub, Connection

VALID_ZONE_TYPES = {"normal", "blocked", "restricted", "priority"}


class ParserError(Exception):
    """Custom exception raised when parsing fails."""
    pass


class Parser:
    """
    Convert a plain-text configuration file into Hub and Connection objects.

    Methods:
        parse(input_file): Returns (hubs_list, connections_list, nb_drones).
    """

    def parse(self,
              input_file: str) -> Tuple[List[Hub], List[Connection], int]:
        """
        High-level parse routine.

        Args:
            input_file: Path to the configuration file.

        Returns:
            Tuple of (list_of_Hub_models,
                list_of_Connection_models, nb_drones).

        Raises:
            ParserError: on any IO, format, validation, or
                model-instantiation error.
        """
        raw_config = self.load_config(input_file)
        converted = self.config_converter(raw_config)
        hubs, connections = self.initialize_nodes(converted)
        num_drones = self.parse_nb_drones(converted["nb_drones"])

        return (hubs, connections, num_drones)

    def parse_nb_drones(self, raw_value: str) -> int:
        """
        Validate and convert the nb_drones value.

        Args:
            raw_value: The raw string value read from the "nb_drones" line.

        Returns:
            The number of drones as a positive integer.

        Raises:
            ParserError: if the value is missing, not an integer, or not
                strictly positive.
        """
        try:
            num_drones = int(raw_value)
        except (TypeError, ValueError) as e:
            raise ParserError(
                f"'nb_drones' must be a positive integer, "
                f"got '{raw_value}': {e}"
            ) from e
        if num_drones <= 0:
            raise ParserError(
                f"'nb_drones' must be a positive integer, got {num_drones}"
            )
        return num_drones

    def parse_attributes(self, atributtes: str, line_num: int) -> Dict:
        """
        Parse attribute block text inside square brackets into a dict.

        Args:
            atributtes: Raw string including the
                trailing ']' (e.g. "color=red]").
            line_num: Line number in the source file, used for error
                reporting.

        Returns:
            Dictionary mapping attribute names to parsed values.

        Raises:
            ParserError: if attribute parsing fails (malformed "key=value"
                token, or a non-integer numeric attribute).
        """
        res: dict = {}
        atributtes = atributtes.strip("]")
        for token in atributtes.split():
            if "=" not in token:
                raise ParserError(
                    f"Line {line_num}: invalid attribute '{token}' "
                    "(expected key=value)"
                )
            key, _, value = token.partition("=")
            if not key or not value:
                raise ParserError(
                    f"Line {line_num}: invalid attribute '{token}' "
                    "(expected key=value)"
                )
            if key in ("max_drones", "max_link_capacity"):
                try:
                    value_int = int(value)
                except ValueError as e:
                    raise ParserError(
                        f"Line {line_num}: attribute '{key}' must be an "
                        f"integer, got '{value}'"
                    ) from e
                if value_int < 1:
                    raise ParserError(
                        f"Line {line_num}: attribute '{key}' must be a "
                        f"positive integer, got {value_int}"
                    )
                res[key] = value_int
            elif key == "zone":
                if value not in VALID_ZONE_TYPES:
                    raise ParserError(
                        f"Line {line_num}: invalid zone type '{value}' "
                        f"(expected one of {sorted(VALID_ZONE_TYPES)})"
                    )
                res[key] = value
            else:
                res[key] = value

        return res

    def parse_connection(self, connection_str: str, line_num: int) -> Dict:
        """
        Parse a connection line into a dict suitable
            for Connection model creation.

        Supports optional attributes in square brackets.

        Args:
            connection_str: Example "A-B [max_link_capacity=2]".
            line_num: Line number in the source file, used for error
                reporting.

        Returns:
            Dict with keys 'from_hub', 'to_hub' and any parsed attributes.

        Raises:
            ParserError: if the connection is malformed (wrong number of
                hubs, missing attributes bracket, etc.).
        """
        if "[" in connection_str:
            if "]" not in connection_str:
                raise ParserError(
                    f"Line {line_num}: missing closing ']' in "
                    f"'{connection_str}'"
                )
            hubs_part, atributtes = connection_str.split("[", 1)
        else:
            hubs_part, atributtes = connection_str, None

        hub_names = hubs_part.strip().split("-")
        if len(hub_names) != 2 or not all(hub_names):
            raise ParserError(
                f"Line {line_num}: invalid connection '{connection_str}' "
                "(expected format 'hub1-hub2')"
            )
        hub1, hub2 = hub_names[0].strip(), hub_names[1].strip()

        if hub1 == "hub":
            hub1 = "start"
        if hub2 == "impossible_goal":
            hub2 = "goal"

        res: dict = {
            "from_hub": hub1,
            "to_hub": hub2,
        }
        if atributtes is not None:
            parsed_attrs = self.parse_attributes(atributtes, line_num)
            res |= parsed_attrs

        return res

    def parse_hub(self, hub_string: str, line_num: int) -> Dict:
        """
        Parse a hub line into a dict suitable for Hub model creation.

        Args:
            hub_string: Example "roof1 3 4 [zone=restricted color=red]".
            line_num: Line number in the source file, used for error
                reporting.

        Returns:
            Dict with keys 'name', 'coord', and optional parsed attributes.

        Raises:
            ParserError: on malformed hub lines, non-integer coordinates,
                or negative coordinates.
        """
        if "[" in hub_string:
            if "]" not in hub_string:
                raise ParserError(
                    f"Line {line_num}: missing closing ']' in "
                    f"'{hub_string}'"
                )
            main, atributtes = hub_string.split("[", 1)
        else:
            main, atributtes = hub_string, None

        parts = main.split()
        if len(parts) != 3:
            raise ParserError(
                f"Line {line_num}: invalid hub definition '{hub_string}' "
                "(expected 'name x y')"
            )
        name, x_raw, y_raw = parts

        if "-" in name:
            raise ParserError(
                f"Line {line_num}: hub name '{name}' can't contain dashes"
            )

        if name == "hub":
            name = "start"
        if name == "impossible_goal":
            name = "goal"

        try:
            x = int(x_raw)
            y = int(y_raw)
        except ValueError as e:
            raise ParserError(
                f"Line {line_num}: hub '{name}' coordinates must be "
                f"integers, got ({x_raw}, {y_raw})"
            ) from e

        if x < 0 or y < -2:
            raise ParserError(
                f"Line {line_num}: hub '{name}' has invalid coordinates "
                f"({x}, {y})"
            )

        coord: tuple = (x, y)
        res: dict = {
            "name": name,
            "coord": coord,
        }
        if atributtes is not None:
            parsed_attrs = self.parse_attributes(atributtes, line_num)
            res |= parsed_attrs
        return res

    def config_converter(self, raw_config: Dict[str, Any]) -> Dict:
        """
        Normalize hub and connection string lines into parsed dictionaries,
        and run structural validation that requires the full set of hubs
        and connections (uniqueness, references, etc.).

        Args:
            raw_config: Dict produced by load_config with
                keys like "hub", "connection", "start_hub".

        Returns:
            Converted dict with "hubs" and "connections" lists and
                "nb_drones".

        Raises:
            ParserError: if a required key is missing, a hub/connection
                line is malformed, hub names are duplicated, or a
                connection references an undeclared hub.
        """
        converted: dict[str, Any] = {
            "hubs": [],
            "connections": []
        }

        if "nb_drones" not in raw_config:
            raise ParserError("Missing required 'nb_drones' entry")
        nb_drones_line, nb_drones_value = raw_config["nb_drones"]
        converted["nb_drones"] = nb_drones_value

        if "start_hub" not in raw_config:
            raise ParserError("Missing required 'start_hub' entry")
        if "end_hub" not in raw_config:
            raise ParserError("Missing required 'end_hub' entry")

        start_line, start_value = raw_config["start_hub"]
        end_line, end_value = raw_config["end_hub"]

        start = self.parse_hub(start_value, start_line)
        converted["hubs"].append(start)
        end = self.parse_hub(end_value, end_line)
        converted["hubs"].append(end)

        seen_names = {start["name"]: start_line, end["name"]: end_line}

        for line_num, hub_value in raw_config["hub"]:
            parsed_hub = self.parse_hub(hub_value, line_num)
            name = parsed_hub["name"]
            if name in seen_names:
                raise ParserError(
                    f"Line {line_num}: duplicate hub name '{name}' "
                    f"(already defined on line {seen_names[name]})"
                )
            seen_names[name] = line_num
            converted["hubs"].append(parsed_hub)

        seen_connections: dict = {}
        for line_num, connection_value in raw_config["connection"]:
            parsed_conn = self.parse_connection(connection_value, line_num)
            from_hub = parsed_conn["from_hub"]
            to_hub = parsed_conn["to_hub"]

            if from_hub not in seen_names:
                raise ParserError(
                    f"Line {line_num}: connection references undeclared "
                    f"hub '{from_hub}'"
                )
            if to_hub not in seen_names:
                raise ParserError(
                    f"Line {line_num}: connection references undeclared "
                    f"hub '{to_hub}'"
                )

            edge_key = frozenset((from_hub, to_hub))
            if edge_key in seen_connections:
                raise ParserError(
                    f"Line {line_num}: duplicate connection "
                    f"'{from_hub}-{to_hub}' (already defined on line "
                    f"{seen_connections[edge_key]})"
                )
            seen_connections[edge_key] = line_num

            converted["connections"].append(parsed_conn)

        return converted

    def load_config(self, input_file: str) -> Dict[str, Any]:
        """
        Load a line-oriented configuration file into a raw dict structure.

        Repeatable keys ("hub", "connection") are collected as lists of
        (line_number, value) tuples. Singular keys are stored as
        (line_number, value) tuples directly, and a ParserError is raised
        if a singular key is declared more than once.

        Args:
            input_file: Path to the configuration file to read.

        Returns:
            A dict with keys "hub", "connection" (lists of
                (line_number, value) tuples) and other singular entries
                (each a (line_number, value) tuple).

        Raises:
            ParserError: if the file cannot be opened/read, or a line has
                an invalid "KEY: VALUE" format, or a singular key repeats.
        """
        try:
            with open(input_file, encoding="utf-8") as config:
                raw_config: Dict[str, Any] = {
                    "hub": [],
                    "connection": []
                }
                for num, line in enumerate(config, start=1):
                    line = line.strip()
                    if not line or line.startswith("#"):
                        continue
                    if ":" not in line:
                        raise ParserError(
                            f"Line {num}: '{line}' has invalid format "
                            "(expected 'KEY: VALUE')"
                        )
                    key, value = line.split(":", 1)
                    key = key.strip()
                    value = value.strip()
                    if not value:
                        raise ParserError(
                            f"Line {num}: key '{key}' has no value"
                        )
                    if key == "hub":
                        raw_config["hub"].append((num, value))
                    elif key == "connection":
                        raw_config["connection"].append((num, value))
                    elif key in raw_config:
                        raise ParserError(
                            f"Line {num}: duplicate '{key}' entry "
                            f"(already defined on line {raw_config[key][0]})"
                        )
                    else:
                        raw_config[key] = (num, value)
        except FileNotFoundError as e:
            raise ParserError(f"File not found: {input_file}") from e
        except PermissionError as e:
            raise ParserError(
                f"No permission to open {input_file}"
            ) from e
        except UnicodeDecodeError as e:
            raise ParserError(
                f"{input_file} is not a valid text file: {e}"
            ) from e

        return raw_config

    def initialize_nodes(
        self, config: Dict[str, Any]
    ) -> Tuple[List[Hub], List[Connection]]:
        """
        Instantiate Hub and Connection models from the converted
        configuration.

        Args:
            config: The dict returned by config_converter.

        Returns:
            A tuple (nodes, paths) where nodes is a list of Hub instances
                and paths is a list of Connection instances.

        Raises:
            ParserError: if a Hub or Connection fails pydantic validation
                (e.g. invalid zone type, non-positive capacity, name too
                short, etc.). The underlying pydantic message is preserved.
        """
        nodes: List[Hub] = []
        paths: List[Connection] = []

        for node in config["hubs"]:
            try:
                nodes.append(Hub(**node))
            except (ValidationError, ValueError) as e:
                raise ParserError(
                    f"Invalid hub '{node.get('name', '?')}': {e}"
                ) from e

        for conec in config["connections"]:
            try:
                paths.append(Connection(**conec))
            except (ValidationError, ValueError) as e:
                raise ParserError(
                    f"Invalid connection "
                    f"'{conec.get('from_hub', '?')}-"
                    f"{conec.get('to_hub', '?')}': {e}"
                ) from e

        return (nodes, paths)
