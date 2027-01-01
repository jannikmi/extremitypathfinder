import os
from collections.abc import Iterable
from typing import TYPE_CHECKING, Self, cast

import numpy as np

from extremitypathfinder import configs, queries, storage, utils
from extremitypathfinder import types as t
from extremitypathfinder.queries import SearchResult
from extremitypathfinder.types import (
    InputCoord,
    InputCoordList,
    Length,
    ObstacleIterator,
    OptionalInputCoordList,
    Path,
)
from extremitypathfinder.utils_numba import is_within_map
from extremitypathfinder.wedges import Point, Points

if TYPE_CHECKING:
    # optional dependency (extra "networkx"), only imported when used
    import networkx as nx

__all__ = ("PolygonEnvironment", "SearchResult")

_PICKLE_FORMAT_KEY = "_pickle_format_version"


class PolygonEnvironment:
    """Class allowing to use polygons to represent "2D environments" and use them for path finding.

    Keeps a "loaded" environment with a precomputed visibility graph for consecutive path queries.
    Internally uses a visibility graph optimised for shortest path finding.
    General approach and some optimisations theoretically described in:
    [1] Vinther, Anders Strand-Holm, Magnus Strand-Holm Vinther, and Peyman Afshani.
    "`Pathfinding in Two-dimensional Worlds
    <https://www.cs.au.dk/~gerth/advising/thesis/anders-strand-holm-vinther_magnus-strand-holm-vinther.pdf>`__"

    The environment is initialised in one step: the polygons are passed to the constructor
    (or a grid with blocked cells to :meth:`from_grid`) and the visibility graph is computed right away.
    Afterwards these attributes are available:

    * ``boundary_polygon``: the boundary coordinates (``None`` for unbounded environments),
      counter clockwise numbering (reversed if given clockwise)
    * ``holes``: the list of hole coordinates, clockwise numbering (reversed if given counter clockwise)
    * ``coords``: the coordinates of all polygon vertices (boundary first, then all holes)
    * ``extremity_indices``: the indices of all extremities in ``coords`` (at most one per vertex position)
    * ``graph``: the precomputed visibility graph of the extremities, as dicts:
      node (the index of an extremity in ``coords``) -> neighbour -> edge length (Euclidean distance),
      every edge in both directions. :meth:`edges` lists every edge once,
      :meth:`to_networkx` converts it into a networkx graph.
    * ``points``: the vertex positions within the map and the free space around them
      (cf. :mod:`extremitypathfinder.wedges`)

    Obstacles are the holes and everything outside the boundary polygon.
    Obstacles that touch form a wall: a path never passes between two obstacles that touch
    (shared vertices, a vertex on an edge, overlapping edges), and never through a point where
    an obstacle touches itself. Paths may run along obstacle edges and through the vertices of a single obstacle.
    A contact means exactly equal coordinates or a vertex exactly on an edge, near-contacts (tiny gaps) do not block.
    Overlapping polygons act as their union.

    Queries do not change the environment: they may run in several threads at once (cf. the usage page).
    """

    nr_vertices: int
    holes: list[np.ndarray]
    extremity_indices: np.ndarray
    graph: t.Graph
    boundary_polygon: np.ndarray | None
    coords: np.ndarray
    edge_vertex_idxs: np.ndarray
    vertex_edge_idxs: np.ndarray
    points: Points

    def __init__(
        self,
        boundary_coordinates: OptionalInputCoordList,
        list_of_hole_coordinates: Iterable[InputCoordList],
        validate: bool = True,
    ):
        """stores the passed input polygons in the environment and computes the visibility graph

        .. note:: the passed polygons must meet these requirements:

            * given as numpy or python array of coordinate tuples: ``[(x1,y1), (x2,y2,)...]``
            * no repetition of the first point at the end
            * at least 3 vertices (no single points or lines allowed)
            * no consequent vertices with identical coordinates in the polygons (same coordinates allowed)
            * no self intersections. A polygon may touch itself (identical vertices, a vertex on an edge),
              but must not cross itself there
            * no collinear overlapping edges within a polygon (zero-width spikes or slits)
            * the vertex numbering may be clockwise or counter clockwise. Internally the boundary polygon
              is numbered counter clockwise and the holes clockwise: polygons with the opposite numbering
              are stored reversed (``boundary_polygon``, ``holes``)

            Polygons may touch or intersect each other. Touching obstacles block paths.

        :param boundary_coordinates: array of coordinates (clockwise or counter clockwise numbering).
            When ``None``, the environment is unbounded and at least one hole must
            be supplied.
        :param list_of_hole_coordinates: arrays of coordinates (clockwise or counter clockwise numbering)
        :param validate: whether the requirements of the data should be tested (default). Pass ``False`` to skip
            the validation for trusted input. Invalid input without validation leads to undefined results.

        :raises TypeError: when a polygon is no list of at least 3 coordinate pairs (always checked).
        :raises ValueError: when a coordinate is not finite (always checked),
            when validate=True and the input violates the requirements above,
            and when ``boundary_coordinates`` is ``None`` and no holes are given.
        """
        # loading the map
        expected = "a list of (x,y) coordinate pairs"
        hole_arrays = [
            utils.to_float_array(hole_coords, f"hole {hole_idx}", expected)
            for hole_idx, hole_coords in enumerate(list_of_hole_coordinates)
        ]
        boundary_array: t.FloatArray | None = None
        if boundary_coordinates is not None:
            boundary_array = utils.to_float_array(
                boundary_coordinates, "boundary polygon", expected
            )
        elif not hole_arrays:
            raise ValueError(
                "At least one hole is required when boundary_coordinates is None."
            )
        utils.check_polygon_formats(boundary_array, hole_arrays)
        # accept both vertex numberings: reverse polygons with the opposite numbering
        input_boundary, input_holes = boundary_array, hole_arrays
        boundary_array, hole_arrays = utils.orient_polygons(boundary_array, hole_arrays)
        if validate:
            # the error messages give the vertex indices of the input
            holes_reversed = [
                hole is not input_hole
                for hole, input_hole in zip(hole_arrays, input_holes, strict=True)
            ]
            if boundary_array is None:
                utils.check_hole_data_requirements(hole_arrays, holes_reversed)
            else:
                utils.check_data_requirements(
                    boundary_array,
                    hole_arrays,
                    boundary_array is not input_boundary,
                    holes_reversed,
                )

        self._store_polygons(boundary_array, hole_arrays)
        self._compute_graph()

    def _store_polygons(
        self, boundary_array: t.FloatArray | None, hole_arrays: list[t.FloatArray]
    ) -> None:
        """stores the (oriented) polygons and the data structures computed from them, without the graph"""
        # Note: independent copy!
        self.holes = hole_arrays
        self.boundary_polygon = boundary_array

        (
            self.coords,
            self.edge_vertex_idxs,
            self.vertex_edge_idxs,
            self.points,
        ) = utils.compile_polygon_datastructs(boundary_array, hole_arrays)
        self.extremity_indices = self.points.extremity_idxs

        self.nr_vertices = len(self.coords)

        # start and goal points will be stored after all polygon coordinates
        self.idx_start = self.nr_vertices
        self.idx_goal = self.nr_vertices + 1

    @classmethod
    def from_grid(
        cls,
        size_x: int,
        size_y: int,
        obstacle_iter: ObstacleIterator,
        validate: bool = True,
    ) -> "PolygonEnvironment":
        """Convert a grid with blocked cells (obstacles) into a polygon environment

        Prerequisites: the grid must not have single non-obstacle cells which are surrounded by obstacles
        ("white cells in black surrounding" = useless for path planning)

        Diagonally adjacent blocked cells touch at a corner and block paths (no corner cutting).

        :param size_x: the horizontal grid size
        :param size_y: the vertical grid size
        :param obstacle_iter: an iterable of coordinate pairs (x,y) representing blocked grid cells (obstacles)
        :param validate: whether the input should be validated (default), cf. the constructor
        :raises TypeError: when a size is no integer or a blocked cell is no pair of integers
        :raises ValueError: when a size is not positive, a blocked cell lies outside of the grid
            or all cells are blocked
        """
        boundary_coordinates, list_of_hole_coordinates = utils.convert_grid(
            size_x, size_y, obstacle_iter
        )
        return cls(boundary_coordinates, list_of_hole_coordinates, validate)

    @classmethod
    def from_shapely(
        cls,
        boundary: t.GeometryInput,
        obstacles: t.GeometryInput = None,
        validate: bool = True,
    ) -> Self:
        """Create an environment from `Shapely <https://shapely.readthedocs.io/>`__ or GeoJSON-like geometries

        Requires Shapely (``pip install "extremitypathfinder[shapely]"``).
        The geometries are converted into the coordinate input of the constructor:
        the result is the same environment as from the equivalent coordinate lists.

        * the exterior ring of the boundary polygon becomes the boundary, its interior rings become holes
        * the exterior rings of the obstacle polygons become holes. Their interior rings (e.g. islands in a lake)
          are ignored with a warning: the free space inside an obstacle cannot be reached from the outside
          and is treated as part of the obstacle
        * the repeated closing vertex of the rings and repeated consecutive vertices are removed,
          a third (z) coordinate is ignored

        Geometries may be Shapely geometries, GeoJSON-like mappings (geometries, features, feature collections)
        or objects with a ``__geo_interface__`` (e.g. GeoPandas geometries).

        :param boundary: the boundary as a single polygon. When ``None``, the environment is unbounded
            and at least one obstacle must be supplied.
        :param obstacles: the obstacles: a polygon, a multi-polygon, a geometry collection of polygons
            or an iterable of these. Empty geometries are skipped.
        :param validate: whether the converted input should be validated (default),
            with the same validation as the coordinate input of the constructor
        :raises ImportError: when Shapely is not installed
        :raises TypeError: when a geometry is not a polygon (or a collection of polygons)
        :raises ValueError: when the boundary is not a single polygon,
            when a ring has fewer than 3 distinct vertices, and the errors of the constructor
        """
        boundary_coordinates, list_of_hole_coordinates = utils.convert_shapely(
            boundary, obstacles
        )
        return cls(boundary_coordinates, list_of_hole_coordinates, validate)

    @property
    def nr_edges(self) -> int:
        return self.nr_vertices

    @property
    def all_extremities(self) -> list[tuple[float, ...]]:
        coords = self.coords
        return [tuple(coords[i]) for i in self.extremity_indices]

    @property
    def all_vertices(self) -> list[tuple[float, ...]]:
        coords = self.coords
        return [tuple(coords[i]) for i in range(self.nr_vertices)]

    def save(self, path: str | os.PathLike[str]) -> str:
        """stores the environment with its visibility graph in a file (cf. :meth:`load`)

        The recommended way to keep a prepared environment: a documented ``.npz`` file with only the polygons
        and the visibility graph (the extremities, the edges and their lengths).
        Unlike a pickle of the environment it can be loaded by later versions of this package
        (as long as the visibility graph does not change), and loading it never executes code.
        The path is used as given, a missing extension ``.npz`` is not added.

        :param path: the file to write, an existing file is overwritten
        :return: the path of the file
        :raises OSError: when the file cannot be written
        """
        storage.write(
            path,
            self.boundary_polygon,
            self.holes,
            self.extremity_indices,
            self.graph,
        )
        return os.fspath(path)

    @classmethod
    def load(cls, path: str | os.PathLike[str]) -> Self:
        """loads an environment stored with :meth:`save`, without computing its visibility graph again

        Only the data structures computed from the polygons are rebuilt, which takes less time than
        the preparation of the environment (much less with Numba).
        The loaded environment gives the same paths and lengths as the stored one.
        The file is checked (format version, shapes and types, vertex numbering, extremities and edges),
        but the polygons are not validated again and the graph is not verified to be the visibility graph
        of the polygons: load files only from sources that you trust to be correct.

        :param path: a file written by :meth:`save`
        :raises ValueError: when the file is no environment file, is corrupted or truncated, was written with
            another file format version, or its content is inconsistent. The message names the problem.
        :raises OSError: when the file cannot be read
        """
        stored = storage.read(path)
        environment = cls.__new__(cls)
        environment._store_polygons(stored.boundary, stored.holes)
        environment.graph = storage.build_graph(stored, environment.extremity_indices)
        return environment

    def edges(self) -> list[tuple[int, int, float]]:
        """the edges ``(node, neighbour, length)`` of the visibility graph ``graph``, each edge once

        In a deterministic order: the order of the nodes and their neighbours in ``graph``.
        """
        return list(utils.graph_edges(self.graph))

    def to_networkx(self) -> "nx.Graph[int]":
        """the visibility graph as a new ``networkx.Graph``, e.g. to run own networkx algorithms

        The nodes are the indices of the extremities in ``coords`` (also those without edges),
        the edges have their length as attribute ``weight``.
        Requires networkx (``pip install "extremitypathfinder[networkx]"``).
        Changing the returned graph does not change the environment.

        :raises ImportError: when networkx is not installed
        """
        return utils.to_networkx(self.graph)

    def __getstate__(self) -> t.PickleState:
        """adds the pickle format version to the state. Subclasses overriding this must call ``super()``"""
        full_state = cast(t.PickleState, super().__getstate__())
        # (dict, slots) for subclasses with ``__slots__``
        state, slots = (
            full_state if isinstance(full_state, tuple) else (full_state, None)
        )
        state = {**state, _PICKLE_FORMAT_KEY: configs.PICKLE_FORMAT_VERSION}
        return state if slots is None else (state, slots)

    def __setstate__(self, full_state: t.PickleState) -> None:
        loaded, slots = (
            full_state if isinstance(full_state, tuple) else (full_state, None)
        )
        state = dict(loaded)
        pickle_format = state.pop(_PICKLE_FORMAT_KEY, None)
        if pickle_format != configs.PICKLE_FORMAT_VERSION:
            found = (
                "no pickle format version (pickled before 3.0)"
                if pickle_format is None
                else f"pickle format {pickle_format}"
            )
            raise ValueError(
                "The environment was pickled with an incompatible version of extremitypathfinder "
                f"({found}, expected {configs.PICKLE_FORMAT_VERSION}). "
                "Recreate the environment from its polygons and export it again."
            )
        self.__dict__.update(state)
        for name, value in (slots or {}).items():
            setattr(self, name, value)

    def _compute_graph(self) -> None:
        """Computes a visibility graph optimized (=reduced) for path planning and stores it

        Computes all directly reachable extremities based on visibility and their distance to each other
        pre-procesing of the map. pre-computation for faster shortest path queries
        optimizes graph further at construction time

        NOTE: initialise the graph with all extremities.
        even if a node has no edges (visibility to other extremities, dangling node),
        it must still be included!

        .. note::
            The extremities are the vertex positions with a free wedge larger than 180 degree,
            at most one per position (cf. :mod:`extremitypathfinder.wedges`).

        .. note::
            Pre computing the shortest paths between all directly reachable extremities
            and storing them in the graph would not be an advantage, because then the graph is fully connected.
            A* would visit every node in the graph at least once (-> disadvantage!).
        """
        self.graph = utils.compute_graph(
            self.extremity_indices,
            self.coords,
            self.edge_vertex_idxs,
            self.points,
        )

    def within_map(self, coords: np.ndarray) -> bool:
        """Check whether coordinates lie outside holes and within any boundary.

        :param coords: numerical tuple representing coordinates
        :return: whether the given coordinate is a valid query point
        """
        return is_within_map(coords, self.boundary_polygon, self.holes)

    def get_visible_idxs(
        self,
        origin: int,
        candidates: Iterable[int],
        coords: np.ndarray,
        vert_idx2repr: np.ndarray,
        vert_idx2dist: np.ndarray,
        query_points: dict[int, Point | None] | None = None,
    ) -> set[int]:
        """finds the candidates visible from a query point (start or goal)

        A query point may leave through any free wedge of its point (cf. :mod:`extremitypathfinder.wedges`).

        :param query_points: the points at the query points (``None``: no polygon passes the query point).
            Looked up when not given.
        """
        return queries.find_visible_from_query(
            origin,
            candidates,
            coords,
            vert_idx2repr,
            vert_idx2dist,
            self.edge_vertex_idxs,
            self.points,
            query_points,
        )

    def find_shortest_path(
        self,
        start_coordinates: InputCoord,
        goal_coordinates: InputCoord,
        *,
        verify: bool = True,
    ) -> tuple[Path, Length]:
        """computes the shortest path and its length between start and goal node

        :param start_coordinates: a (x,y) coordinate tuple representing the start node
        :param goal_coordinates:  a (x,y) coordinate tuple representing the goal node
        :param verify: whether it should be checked if start and goal points really lie inside the environment
         (polygon edges included). ``False`` skips the check. A point within rounding error of an edge,
         but not exactly on it, may then get a wrong path, whose length can depend on the query direction
         (cf. the numerical policy of the engineering design): move such a point onto the edge or away from it.
         Start and goal may lie on a contact point of touching obstacles, the path may leave through
         any free space next to it. On an edge shared by two touching obstacles (inside a wall) there is no path.
        :return: a tuple of shortest path and its length. ([], None) if there is no possible path.
         The path is a list of ``(x, y)`` tuples of Python floats (also start and goal,
         whatever type was passed), the length a Python float.
        :raises TypeError: when start or goal do not consist of two values
        :raises ValueError: when a coordinate of start or goal is not finite,
         and when ``verify=True`` and start or goal do not lie within the map
        """
        result = self.search(start_coordinates, goal_coordinates, verify=verify)
        return result.path, result.length

    def search(
        self,
        start_coordinates: InputCoord,
        goal_coordinates: InputCoord,
        *,
        verify: bool = True,
    ) -> SearchResult:
        """computes the shortest path between start and goal node, like :meth:`find_shortest_path`

        In addition to the path and its length, the returned :class:`SearchResult`
        contains the data of the search, e.g. for plotting it.
        The precomputed visibility graph is not changed by the search.

        :param start_coordinates: a (x,y) coordinate tuple representing the start node
        :param goal_coordinates:  a (x,y) coordinate tuple representing the goal node
        :param verify: whether it should be checked if start and goal points really lie inside the environment
         (cf. :meth:`find_shortest_path`)
        :return: the result of the search
        :raises TypeError: when start or goal do not consist of two values
        :raises ValueError: when a coordinate of start or goal is not finite,
         and when ``verify=True`` and start or goal do not lie within the map
        """
        expected = "two values (x,y)"
        coords_start = utils.to_float_array(start_coordinates, "start point", expected)
        coords_goal = utils.to_float_array(goal_coordinates, "goal point", expected)
        utils.check_query_point(coords_start, "start")
        utils.check_query_point(coords_goal, "goal")
        if verify and not self.within_map(coords_start):
            raise ValueError("start point does not lie within the map")
        if verify and not self.within_map(coords_goal):
            raise ValueError("goal point does not lie within the map")
        return queries.search(
            coords_start,
            coords_goal,
            self.graph,
            self.coords,
            self.edge_vertex_idxs,
            self.points,
        )

    def distance_matrix(
        self,
        points_a: Iterable[InputCoord],
        points_b: Iterable[InputCoord] | None = None,
        *,
        verify: bool = True,
    ) -> np.ndarray:
        """computes the shortest path lengths between many points (a distance matrix)

        Gives the same lengths as :meth:`find_shortest_path` for every pair, but faster:
        the visibility of every point is computed once (instead of twice per pair)
        and the visibility graph is searched with A* for every pair, like :meth:`find_shortest_path`.
        The environment and its visibility graph are not changed.

        :param points_a: the start points, (x,y) coordinate tuples
        :param points_b: the goal points, (x,y) coordinate tuples. ``None``: the points of ``points_a``
        :param verify: whether it should be checked if the points really lie inside the environment
            (cf. :meth:`find_shortest_path`)
        :return: the lengths of the shortest paths, a float array of shape ``(len(points_a), len(points_b))``:
            entry ``[i, j]`` is the length from ``points_a[i]`` to ``points_b[j]``, ``inf`` if there is no path
        :raises ValueError: when the points are no (x,y) coordinate pairs or not finite,
            and when ``verify=True`` and a point does not lie within the map
        """
        coords_a = queries.as_coord_array(points_a)
        coords_b = coords_a if points_b is None else queries.as_coord_array(points_b)
        if verify:
            checked = [("points_a", coords_a)]
            if points_b is not None:
                checked.append(("points_b", coords_b))
            for name, query_coords in checked:
                for i, point in enumerate(query_coords):
                    if not self.within_map(point):
                        raise ValueError(
                            f"{name}[{i}] {tuple(point.tolist())} does not lie within the map"
                        )
        return queries.distance_matrix(
            coords_a,
            coords_b,
            self.graph,
            self.coords,
            self.edge_vertex_idxs,
            self.points,
        )
