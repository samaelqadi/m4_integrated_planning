"""Fixed, versioned JSON export for a shared directed graph."""

from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from typing import ClassVar

from .graph import DirectedGraph, Edge, MovementType, Node, NodeMode, validate_graph


@dataclass(frozen=True, init=False)
class GraphSnapshot:
    schema_version: ClassVar[int] = 1

    nodes: tuple[Node, ...]
    edges: tuple[Edge, ...]
    map_id: str | None
    map_revision: str | int | None
    graph_revision: str | int
    algorithm: str | None
    _settings_json: str

    def __init__(
        self, graph: DirectedGraph, *, graph_revision: str | int,
        map_id: str | None = None, map_revision: str | int | None = None,
        algorithm: str | None = None, settings: dict[str, object] | None = None,
    ) -> None:
        validate_graph(graph)
        for name, value in (("map_id", map_id), ("algorithm", algorithm)):
            if value is not None and not (isinstance(value, str) and value.strip()):
                raise ValueError(f"{name} must be a nonempty string or null")
        _check_revision(graph_revision, "graph_revision")
        if map_revision is not None:
            _check_revision(map_revision, "map_revision")
        if settings is not None and not isinstance(settings, dict):
            raise ValueError("settings must be a JSON object")
        try:
            settings_json = json.dumps({} if settings is None else settings,
                                       allow_nan=False, sort_keys=True)
        except (TypeError, ValueError) as exc:
            raise ValueError("settings must contain finite JSON values") from exc

        _check_settings_keys(settings)

        object.__setattr__(self, "nodes", tuple(graph.nodes[key] for key in sorted(graph.nodes)))
        object.__setattr__(self, "edges", tuple(graph.edges[key] for key in sorted(graph.edges)))
        object.__setattr__(self, "map_id", map_id)
        object.__setattr__(self, "map_revision", map_revision)
        object.__setattr__(self, "graph_revision", graph_revision)
        object.__setattr__(self, "algorithm", algorithm)
        object.__setattr__(self, "_settings_json", settings_json)

    @property
    def settings(self) -> dict[str, object]:
        """Return an independent copy of the settings stored in the snapshot."""
        return json.loads(self._settings_json)

    def to_graph(self) -> DirectedGraph:
        """Rebuild a mutable graph with independently owned adjacency sets."""
        return DirectedGraph.from_records(self.nodes, self.edges)

    def save(self, path: str | Path) -> None:
        """Write UTF-8 JSON and replace the destination after a successful write."""
        destination = Path(path)
        document = {
            "schema_version": self.schema_version,
            "map_id": self.map_id,
            "map_revision": self.map_revision,
            "graph_revision": self.graph_revision,
            "algorithm": self.algorithm,
            "settings": self.settings,
            "nodes": [asdict(node) for node in self.nodes],
            "edges": [asdict(edge) for edge in self.edges],
        }
        payload = json.dumps(document, allow_nan=False, sort_keys=True, indent=2) + "\n"
        temporary = NamedTemporaryFile(mode="w", encoding="utf-8", newline="\n",
                                       dir=destination.parent, delete=False)
        temp_path = Path(temporary.name)
        try:
            with temporary:
                temporary.write(payload)
            os.replace(temp_path, destination)
        finally:
            temp_path.unlink(missing_ok=True)

    @classmethod
    def load(cls, path: str | Path) -> "GraphSnapshot":
        """Load a v1 snapshot and validate records before reconstructing it."""
        document = json.loads(Path(path).read_text(encoding="utf-8"),
                              object_pairs_hook=_unique_object)
        if not isinstance(document, dict):
            raise ValueError("snapshot must be a JSON object")
        version = document.get("schema_version")
        if type(version) is not int or version != cls.schema_version:
            raise ValueError(f"unsupported snapshot schema version {version!r}")
        expected = {"schema_version", "map_id", "map_revision", "graph_revision",
                    "algorithm", "settings", "nodes", "edges"}
        if (document.keys() != expected or not isinstance(document["nodes"], list)
                or not isinstance(document["edges"], list)
                or not isinstance(document["settings"], dict)):
            raise ValueError("snapshot fields do not match the v1 schema")

        try:
            nodes = [Node(**(record | {"mode": NodeMode(record["mode"])}))
                     for record in document["nodes"]]
            edges = [Edge(**(record | {"movement_type": MovementType(record["movement_type"])}))
                     for record in document["edges"]]
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("malformed snapshot node or edge record") from exc
        graph = DirectedGraph.from_records(nodes, edges)
        return cls(graph, map_id=document["map_id"], map_revision=document["map_revision"],
                   graph_revision=document["graph_revision"], algorithm=document["algorithm"],
                   settings=document["settings"])


def _check_revision(value: object, name: str) -> None:
    if not ((type(value) is int and value >= 0)
            or (isinstance(value, str) and value.strip())):
        raise ValueError(f"{name} must be a nonnegative integer or nonempty string")


def _check_settings_keys(value: object) -> None:
    if isinstance(value, dict):
        for key, member in value.items():
            if not isinstance(key, str):
                raise ValueError("settings object keys must be strings")
            _check_settings_keys(member)
    elif isinstance(value, (list, tuple)):
        for member in value:
            _check_settings_keys(member)


def _unique_object(pairs: list[tuple[str, object]]) -> dict[str, object]:
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate snapshot JSON key {key!r}")
        result[key] = value
    return result
