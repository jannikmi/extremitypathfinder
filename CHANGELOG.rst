Changelog
=========

Unreleased
----------

- citation: the Zenodo DOI 10.5281/zenodo.24316506 cites all versions (``CITATION.cff``, badge and citing sections
  of the README and the About page, #199).
- documentation: the README is Markdown, because PyPI temporarily does not render the reStructuredText descriptions
  of new releases (#312).

internal:

- linting and formatting: ruff replaces flake8, its plugins, pyupgrade and blacken-docs,
  configured in ``pyproject.toml`` (#173).
  Thanks to `zwei0213 <https://github.com/zwei0213>`__!
- the source distribution contains all scripts and documentation pages its tests need.
- ``zip()`` is called with ``strict=True``: different lengths would raise an error instead of dropping items.


4.0.0 (2026-11-17)
------------------

A major release: the visibility graph is stored as plain dicts (networkx is optional), plotting draws onto
Matplotlib axes, environments are stored in a stable file format instead of pickles, and the input is validated
by default. See the `upgrade guide <https://extremitypathfinder.readthedocs.io/en/latest/2_upgrading.html>`__
for how to port code written for 3.x, and code written for 2.x directly to this version.

BREAKING: the visibility graph is no ``networkx.Graph`` anymore, and networkx is no dependency anymore (#182):

- ``environment.graph`` is a dict of dicts: node -> neighbour -> edge length, every edge in both directions.
  It needs a fraction of the memory of the networkx graph, which was most of the memory of a large environment.
  ``SearchResult.graph`` (the search graph of a query) has the same form. Paths and lengths stay the same.
- new ``PolygonEnvironment.edges()`` and ``SearchResult.edges()`` list every edge once as ``(node, neighbour, length)``.
- new ``PolygonEnvironment.to_networkx()`` and ``SearchResult.to_networkx()`` convert them into a new ``networkx.Graph``
  (edge attribute ``weight``) for own networkx algorithms. They need the new extra ``networkx``:
  ``pip install "extremitypathfinder[networkx]"``.
- ``import extremitypathfinder`` no longer imports networkx, which took a large part of the import time.

Migration: replace ``environment.graph`` with ``environment.to_networkx()`` where a networkx graph is needed
and install the ``networkx`` extra, or use the dicts directly (cf. the upgrading page).

BREAKING: the plotting module (``extremitypathfinder.plotting``) has one consistent drawing:

- new ``draw()`` draws an environment and a path onto Matplotlib axes, ``draw_search()`` the result of a search
  (additionally the temporary edges of start and goal, dashed; ``path=False`` omits the path).
  The figure can be adjusted and saved in any format.
  The colors and sizes are set with ``PlotStyle``. The elements keep group ids in SVG exports (e.g. for styling with CSS).
- ``plot_environment()`` and ``plot_search()`` export these drawings: one file each (previously two and up to three),
  named ``environment_<timestamp>.svg`` and ``search_<timestamp>.svg`` unless a ``file_name`` is given
  (its extension selects the format). They return the path of the file.
  The plots of the environment without its visibility graph and of the search graph with arrows are no longer exported:
  use ``draw(environment, graph=False)``.
- removed the helper functions and settings which drew with the global Matplotlib state:
  ``draw_path()``, ``draw_boundaries()``, ``draw_internal_graph()``, ``draw_polygon()``, ``draw_edge()``,
  ``draw_loaded_map()``, ``draw_prepared_map()``, ``draw_with_path()``, ``draw_only_path()``, ``draw_graph()``,
  ``mark_points()``, ``set_limits()``, ``export_plot()``, ``get_plot_name()``, ``SHOW_PLOTS``, ``POLYGON_SETTINGS``
  and the ``EXPORT_*`` constants. Show figures with ``matplotlib.pyplot.show()``.
- new look: obstacles filled grey, including the area outside of the boundary polygon,
  extremities and the visibility graph in blue, the path in orange.

BREAKING: environments pickled with 3.0 cannot be loaded anymore (changed attributes, pickle format version 6):
recreate them. Loading them raises a ``ValueError`` explaining this.

BREAKING: the input is validated by default: ``PolygonEnvironment()``, ``from_grid()``, ``from_shapely()``
and the command line interface use ``validate=True``. Input that violates the requirements
(e.g. self intersecting polygons, collinear overlapping edges) previously gave wrong results without an error
(e.g. no path although start and goal are in the free space) and now raises a ``ValueError`` naming the polygon
and the location. The validation costs little compared to the preparation of the environment.
Migration: repair the input (cf. the ``shapely.make_valid()`` recipe of the usage page)
or pass ``validate=False`` to skip the validation for trusted input.

BREAKING: malformed input is always rejected with a clear error, also with ``validate=False`` and with ``verify=False``:

- polygons that are no list of at least 3 coordinate pairs (``TypeError``, also for ragged lists)
  or have non-finite coordinates (``ValueError``). The message names the polygon.
  Previously e.g. an empty boundary raised an ``IndexError`` and a boundary with 2 vertices was accepted.
  The geometric requirements (e.g. no self intersections) are checked by default and skipped with ``validate=False``.
- start and goal points that do not consist of two values (``TypeError``) or are not finite (``ValueError``).
  Previously a point with three values raised an internal error and a ``nan`` coordinate with ``verify=False``
  gave a path of length ``nan``. ``distance_matrix()`` rejects non-finite points too.
- ``from_grid()``: sizes that are no positive integers (also ``True``), blocked cells that are no integer pairs,
  blocked cells outside of the grid (previously ignored: remove them from the input)
  and grids without any free cell (``TypeError`` or ``ValueError`` instead of ``AssertionError``
  and ``AttributeError``). The blocked cells may be any iterable (e.g. a generator, previously a ``TypeError``).

BREAKING: ``export_pickle()``, ``load_pickle()`` and the import ``from extremitypathfinder import load_pickle`` are removed
(#245). Store environments with ``environment.save(path)`` and load them with ``PolygonEnvironment.load(path)``
(a stable file format, cf. below) and recreate stored pickles from their polygons.
Environments can still be pickled and copied (``pickle``, ``copy``, worker processes), but such pickles can only be loaded
by the same version of this package.

other changes:

- a stable file format for prepared environments (#245): ``environment.save(path)`` and ``PolygonEnvironment.load(path)``
  keep an environment with its visibility graph in a documented ``.npz`` file that contains only data (the polygons,
  the extremities and the edges with their lengths). Unlike a pickle it does not depend on the internal attributes,
  so it can be loaded by later versions as long as the visibility graph stays the same, loading it never executes code,
  and it is much smaller. Loading checks the file (format version, types and shapes, vertex numbering, extremities,
  edges and weights, ``ValueError``) and rebuilds the data structures computed from the polygons instead of computing the graph again
  (faster than the preparation, much faster with Numba).
  The loaded environment gives the same graph, paths and lengths.
- the package ships type information (``py.typed``, PEP 561) and is checked with ``mypy --strict``: type checkers now
  use its annotations. Corrected invalid and wrong annotations (e.g. ``utils.convert_grid()``).
- the worst case of the visibility computation is bounded (#216): environments with many extremities in front of
  many long edges (e.g. small obstacles in front of long walls) took ``O(n m²)`` to prepare and ``O(n m)`` per query
  point (``n`` vertices, ``m`` extremities), now ``O(m n log² n)`` and ``O(n log² n)``.
  AREA keeps only the closest edges per range of directions in a tree over the candidates
  (cf. the engineering design). Same results, except for directions differing in the last bit at edges
  whose angle range contains the direction (1, 0): they are now compared like at all other edges.
  Such environments are prepared and queried much faster, typical maps somewhat faster (with and without Numba).
- ``find_shortest_path()`` and ``search()`` always return the path as a list of ``(x, y)`` tuples of Python floats
  and the length as a Python float. Previously the coordinates and the length were ``numpy.float64``
  (printed as ``np.float64(1.0)``), and when the goal was directly visible from the start the passed objects were
  returned unchanged (e.g. tuples of ints, lists or arrays). The values are equal to the previous ones.
- faster queries (#222): start and goal (and the points of ``distance_matrix()``) are no longer connected to
  the graph nodes they lie "in front" of (they are never the next node of a shortest path, like in the visibility
  graph). Same paths and lengths, somewhat faster with and without Numba.
- shortest path lengths between many points (#175): ``PolygonEnvironment.distance_matrix(points_a, points_b=None)``
  returns the lengths between all start and goal points (``inf`` without a path), identical to a loop over
  ``find_shortest_path()`` but much faster: the visibility of every point is computed once instead of twice per pair.
  The usage page also documents the visibility graph ``environment.graph`` for own NetworkX algorithms.
- license: the package is licensed under MIT only again (#157). The A* search (``utils.astar_path()``) is an own
  implementation instead of a port of ``networkx.astar_path()``, so the 3-clause BSD license of networkx
  (``LICENSES/networkx.txt``) no longer applies. Same paths and lengths, same speed.
- Shapely and GeoJSON input (#166): ``PolygonEnvironment.from_shapely(boundary, obstacles, validate=True)``
  accepts Shapely polygons, multi-polygons and collections, GeoJSON-like mappings and objects with a
  ``__geo_interface__`` (e.g. GeoPandas), and gives the same environment as the equivalent coordinate lists.
  Repeated closing and consecutive vertices are removed, interior rings of obstacles are ignored with a warning,
  features with a null geometry are skipped.
  Shapely (2.0.6 or later) is an optional extra: ``pip install "extremitypathfinder[shapely]"``.
- much faster input validation of large polygons (``validate=True``, #193): only edge pairs with overlapping
  bounding boxes are tested for crossings, vectorised: from seconds to a fraction of a second for maps with
  thousands of vertices. The errors name the polygon (``boundary polygon``
  or ``hole <index>``) and the location of the violation (the crossing edges with their vertex indices,
  the crossing point). The crossing test solves its 2×2 system in closed form instead of with ``numpy.linalg.solve``
  and is exact for integer coordinates: valid polygons touching themselves with a vertex on an edge were rejected
  for one of the two vertex numberings.
- documentation: the accepted numeric types of the coordinates (integers, ``float32``, ``float16``: converted to
  ``float64``) and why all computations use ``float64`` (no ``float32`` or integer mode, #274).
- documentation: ``verify=False`` does not help with query points within rounding error of an edge (#239):
  their path may be wrong and depend on the query direction. Move them onto the edge or away from it.
- documentation: agent clearance (#167), a recipe for agents that keep a minimum distance to the obstacles:
  shrink the boundary and inflate the obstacles with Shapely, then pass them to ``from_shapely()``.
  Compares the join styles (vertex count, kept clearance, path length).
- documentation: the engineering design relates the algorithms to the literature (new section "Related Work"),
  what sets the package apart (README and the alternatives page, which now also lists TřiVis)
- documentation: when to install with or without Numba (#183): identical results, speed against memory
  (Numba is loaded in every process at import) and the compilation at the first import.
- citation metadata (#169): ``CITATION.cff`` (GitHub shows "Cite this repository"), how to cite is explained
  in the README and on the About page. The release tooling keeps its version and date up to date.
- releases are archived on Zenodo, with a DOI for every version and one for all versions.
  Once this release has its DOI, it is added to ``CITATION.cff`` and the badges (#199).
- reproducible benchmarks against pyvisgraph (#111): ``python -m benchmarks.run`` (``benchmarks/``,
  ``make benchmark``: quick smoke test, not run in CI) runs a size sweep
  on cleaned Natural Earth world maps with a build time budget (each map has at least its nominal number of
  vertices, e.g. 10,081 for 10k), validates every path independently with Shapely
  and renders the tables and figures of the performance section of the documentation.
  It measures time, peak and retained memory, with and without Numba.
  ``scripts/speed_benchmarks.py`` uses the same harness. The validation found pyvisgraph 0.2.1 paths
  through obstacles; the cause is described in the documentation.
- comparison with Polyanya, the state of the art (#170): ``python -m benchmarks.polyanya.compare``
  (``benchmarks/polyanya/``, a Rust harness, needs ``cargo``, not run in CI) checks that both find the same path
  lengths and compares the build and query times. Results and limitations on the performance and alternatives pages.
- much lower memory use and smaller pickles of large environments: the angle representations and distances
  of all vertices seen from every extremity are no longer stored (``O(m n)`` floats for ``m`` extremities
  and ``n`` vertices, gigabytes for maps with tens of thousands of vertices).
  They are computed per extremity while the visibility graph is built. Queries use the distances to the goal
  and the edge weights instead. Paths and lengths are identical, preparation and query times about the same.
  The undocumented attribute ``reprs_n_distances`` and the functions ``utils.cmp_reps_n_distance_dict()``
  and ``utils.get_distance()`` are removed.
- lower peak memory when preparing some environments with a few thousand vertices: the test which edges pass
  through vertices processes fewer vertex-edge pairs at once. No change where the visibility graph dominates the peak memory.
- faster preparation of large environments, identical visibility graphs and paths:
  the visibility computation skips the edges without candidates in their angle range (#217),
  and the test whether a vertex lies within the map only checks the holes whose bounding box contains it (#214).
  Large world maps are prepared much faster, with and without Numba. Queries take as long as before.
- much faster preparation of environments, identical visibility graphs and paths (#262):
  when the visibility graph is built, the tests whether the other extremities lie within the free wedge
  or in front of an extremity are done for all of them at once instead of one by one.
  They took most of the preparation time.
- faster visibility computation, identical visibility graphs and paths (#259): the setup before the compiled check
  only computes the terms of the edges with candidates in their angle range and sorts the candidates vectorised.
  It runs once per extremity and per query point. Preparation and queries are faster with Numba, less so without.
- faster visibility computation, identical visibility graphs and paths (#280): the test whether lines of sight
  may pass through points (rule 3) sorts only the visible candidates by direction instead of all points.
  It runs once per extremity and per query point. Preparation is somewhat faster, queries take about as long.
- faster preparation of environments (#263): extremities are connected only when neither lies in front of the other.
  Both directions are now tested before the visibility is computed. Previously an edge to an extremity
  the other one lies in front of was computed, added and removed again. The visibility graphs are identical
  except in the case fixed below.
- the ``numba`` extra no longer installs SciPy (#185): a much smaller installation
  and less memory per process with Numba.
  The test whether a vertex lies behind an edge solves its 2×2 system in closed form instead of with
  ``numpy.linalg.solve``, the same code with and without Numba. It is exact for integer coordinates
  (e.g. grids), where LAPACK misjudged some vertices lying exactly on an edge. No paths or visibility graphs
  change: these vertices never reach the test (they touch the edge and are no extremities).
- polygons are accepted with clockwise and counter clockwise vertex numbering, also mixed (#161).
  Polygons with the opposite numbering are reversed into the internal convention (boundary counter clockwise,
  holes clockwise), also in ``boundary_polygon`` and ``holes``. Previously wrongly numbered polygons
  raised a ``ValueError`` with ``validate=True`` and gave wrong results without validation.
- official support of free-threaded CPython 3.14 (``python3.14t``, #254), with and without Numba:
  queries on one environment can run in parallel threads, without the GIL. CI tests it and checks that no
  dependency re-enables the GIL. A new test checks that queries from several threads on one environment
  give the same results as sequential ones (also with the GIL).
- documentation: new demo image (SVG, adapts to dark mode) and all figures regenerated with the new plotting functions
  (SVG instead of PNG). ``scripts/docs_figures.py`` generates them.
- documentation: improved README and documentation landing page (features, quick start, navigation).
- documentation: engineering design document (goals, architecture, data model, pipelines, algorithms and design decisions).
  The implementation details moved there from the about page.
- documentation: corrected the worst-case time of the visibility computation (AREA) to ``O(n m²)``
  for ``n`` vertices and ``m`` extremities (previously stated as ``O(n² log n)``), with its relation to known techniques
  and the worst case of pyvisgraph's implementation of Lee's algorithm (``O(n³)``: a sorted list instead of a tree,
  and a test against all edges of the polygon per visible vertex).
- documentation: contacts and points on edges do not survive transforms that round the coordinates
  (reprojecting, rotating, shifting by decimals): snap the coordinates after transforming (#3).

bugfixes:

- wrong paths on maps with float32 coordinates (e.g. triangulated maps merged with Shapely, #3):
  the angle representation could not tell directions close to the horizontal and vertical axes apart
  (up to about 1e-8 rad). Paths cut corners of obstacles, or missed passages through tiny gaps and were too long.
  Directions are now represented with the "diamond angle" (``|dy| / (|dx| + |dy|)`` per quadrant),
  which resolves all directions equally well. Validation rejects spikes and slits too narrow for floating point
  precision (e.g. 1e-17 wide, from Shapely unions): their free side cannot be decided.
- a vertex in a direction nearly parallel to an edge, whose determinant rounds to 0, raised a ``ZeroDivisionError``
  with Numba and was decided by the sign of an infinite value without (#3). It is now not behind the edge in both modes.
- paths that were not the shortest when extremities lie almost, but not exactly, on one line
  (e.g. on slightly rotated grids, #263): an extremity whose edge to the origin was removed afterwards
  (the origin lies in front of it) still hid the farther extremities in the same direction.
  Such paths were up to a third longer. The visibility graph now has these edges.
- more paths that were not the shortest on rotated grids (#277): an extremity lying in front of another
  by a rounding error was not connected to it, although the straight shortcut was blocked.
  Extremities are now only disconnected when one lies clearly in front of the other
  (not within ``RAY_WINDOW`` of the bounds of its front). This only keeps more edges, all of them lines of sight:
  the visibility graphs of the test and benchmark maps are identical.
- distances without Numba could differ by one unit in the last place from those with Numba on macOS (#257):
  the squares used the C library ``pow()``, which is not correctly rounded there. They are now products,
  so the results are identical in both modes on all platforms.
- lines of sight leaving the map past vertices almost on them (e.g. on grids rotated by a tiny angle, #281):
  a direction about one unit in the last place outside of the free wedge of a vertex compared as inside,
  because the angle representations cannot tell such directions apart. Paths ran outside of the map and were too short.
  Directions this close to a bounding ray are now decided by their exact side of the ray.

internal:

- tests: polygons and query points given as integers, ``float32`` or ``float16`` give the results of the same values
  given as ``float64``.
- the query algorithms (start and goal visibility, graph search, distance matrix) moved from the root module
  ``extremitypathfinder.py`` into the new module ``queries.py``, together with ``SearchResult``
  (still importable from ``extremitypathfinder`` and ``extremitypathfinder.extremitypathfinder``).
  ``PolygonEnvironment`` only checks the input and delegates.
- text derived from the benchmark results is marked (``benchmark-derived`` comments), and a full benchmark run
  lists the files to update with the new results (#183).
- documentation: the API documentation lists the plotting functions
  (matplotlib was missing from the documentation dependencies, their import failed).
- the documentation build in CI (``tox -e docs``) fails on warnings.
- contributing guide for human and AI contributors in Markdown: ``CONTRIBUTING.md`` with topic pages in
  ``docs/contributing/`` (rendered with MyST), ``AGENTS.md`` and ``CLAUDE.md`` for coding agents,
  pull request and issue templates, ``make check`` for a quick check before committing,
  trade-off rules, a decision log and rules for prioritising issues.
- a release requires up-to-date benchmark results: measured with the current code of the package and the benchmark
  and with the locked dependency versions. ``scripts/release.py prepare``, the CI of pull requests changing
  the package version and the "tag release" workflow refuse outdated results.
  ``python scripts/release.py benchmarks`` checks them.
- ``prototypes/complexity_profile.py`` measures the steps of the preparation and how often the visibility
  computation checks a candidate (#215).
- contributing guide: pages have a word limit (``max-words`` in ``pyproject.toml``, exceptions need a reason)
  and every page must be reachable from ``CONTRIBUTING.md``, checked by ``scripts/check_contributing_guide.py``
  in pre-commit and the tests.
- contributing guide: implementing the next ready issue (bundling related issues, claiming issues so that several
  contributors and agents can work at the same time), automated by the ``/implement-next`` Claude Code skill.
- tests with random query points (``tests/test_random_queries.py``, #138): visibility against the reference
  implementation, paths checked against the free space, reversed queries and an unpruned visibility graph
  (the elimination of extremities "in front"), and transforms of the environments (scaling by powers of two gives
  identical results, shifts, scaling by 1/3 and rotations the same reachability and lengths within 1e-9).
- audit of the core floating point decisions (angle representations, edge, point in polygon and orientation tests,
  ``RAY_WINDOW``, ``_lies_behind_inner()``) against exact rational arithmetic (``prototypes/float_audit.py``, #3):
  no misdecisions when all coordinates are integers (tested in ``tests/test_exact_decisions.py``),
  the remaining ones lie within about one unit in the last place of a decision boundary
  (documented in the Numerical Policy of the design document).
- tests: the Python examples of the README and the documentation run and give the results their comments state (#246).
  The plotting examples of the usage page query points of the grid environment defined before them.
- CI also tests on Windows and macOS, with and without Numba (#246).


3.0.0 (2026-10-29)
------------------

A major release: the environment is set up in one step, and touching obstacles now block paths.
See the `upgrade guide <https://extremitypathfinder.readthedocs.io/en/latest/2_upgrading.html>`__
for how to port code written for 2.x.

BREAKING: the environment is initialised in one step:

- ``PolygonEnvironment(boundary_coordinates, list_of_hole_coordinates, validate=False)`` stores the polygons
  and computes the visibility graph. It replaces ``PolygonEnvironment()`` followed by ``.store()``.
- ``PolygonEnvironment.from_grid(size_x, size_y, obstacle_iter)`` replaces ``.store_grid_world()``.
  ``utils.convert_gridworld()`` is renamed to ``utils.convert_grid()``.
- removed the ``simplify`` parameter of ``from_grid()`` and ``utils.convert_grid()``.
  Polygon simplification was never implemented: ``store_grid_world()`` raised a ``NotImplementedError``
  with its default ``simplify=True``. Simplifying geometries is out of scope of this package (#68).
- removed the ``.prepare()`` method and the ``prepared`` attribute
  (a separate ``.prepare()`` call has not been needed since 2.5.0).
- removed the ``free_space_after`` parameter of ``find_shortest_path()`` and the ``temp_graph`` attribute.
  The search graph of a query is returned by ``search()`` instead of being stored in the environment.
- ``verify`` is a keyword-only parameter of ``find_shortest_path()`` and ``search()``: pass ``verify=False``.
  A positional third argument (e.g. ``free_space_after`` of 2.x) raises a ``TypeError``.
- new ``search()`` method: performs the same search as ``find_shortest_path()``, but returns a ``SearchResult``
  with the search data (start and goal nodes, their temporary edges, coordinates) in addition to the path
  and its length. The search graph (``SearchResult.graph``) is only built on request.
- removed ``PlottingEnvironment``. Use the functions ``plot_environment(environment, plotting_dir)``
  and ``plot_search(environment, result, plotting_dir)`` in ``extremitypathfinder.plotting`` instead.
  The plotting directory is a parameter of these functions instead of a global setting.
- environments pickled with earlier versions cannot be loaded anymore (new attributes): recreate them.
  Loading them raises a ``ValueError`` explaining this (pickles now store a format version).

BREAKING: touching obstacles block paths (#24):

- obstacles (the holes and everything outside the boundary polygon) that touch form a wall.
  A path never passes between two obstacles that touch, and never through a point where an obstacle touches itself.
  Previously contacts did not block. Every kind of contact blocks: shared vertices, a vertex on an edge,
  overlapping collinear edges, holes touching the boundary polygon and polygons touching themselves.
  Paths may still run along obstacle edges and through the vertices of a single obstacle.
- grids: diagonally adjacent blocked cells block paths (no corner cutting).
- a contact means exactly equal coordinates or a vertex exactly on an edge
  (an exact cross product test, e.g. for integer coordinates). Near-contacts (tiny gaps) do not block.
- query points exactly on a contact point may leave through any free space next to it.
  Query points on an edge shared by two touching obstacles have no path.
- at most one extremity per point: coincident vertices are no longer merged into one graph node.
  At a contact, a vertex is only an extremity when the free angle there is larger than 180 degree
  (e.g. two corners touching at a grid diagonal are no extremities anymore).
- removed the attribute ``PolygonEnvironment.extremity_mask``. New attribute ``points``:
  the vertex positions within the map and the free space around them (``extremitypathfinder.wedges``).
- ``validate=True`` detects crossings at vertices (#135): a vertex lying on another edge of the same polygon
  with its neighbours on opposite sides, and identical vertices whose corners interleave.
  Collinear overlapping edges within a polygon (zero-width spikes or slits) are rejected as well.
  Polygons touching themselves without crossing stay valid.

other changes:

- faster queries: the visibility graph is no longer copied for every query (#136).
  The A* search uses the precomputed graph and the temporary edges of start and goal directly.
  On large environments copying made up most of the query time (900 extremities: 72 ms -> 16 ms per query).
- license: the A* search is adapted from ``networkx.astar_path()`` and under the 3-clause BSD license of networkx
  (``LICENSES/networkx.txt``). The package license is now ``MIT AND BSD-3-Clause``.
- support CPython 3.15: tested in CI with the latest and the oldest dependencies providing 3.15 wheels.
- documentation: upgrade guide from 2.x (porting code and the changed handling of touching obstacles).
- documentation: grid example in the README.

bugfixes:

- lines of sight no longer pass straight through vertices with a free angle of at most 180 degree.
  Previously paths could run through a hole along collinear edges and reflex vertices (#84).
- a goal identical to an extremity is merged with it in the search graph.
  Previously such queries could return a longer path or no path at all.
- a query point identical to a polygon vertex sees along the edges of that vertex,
  and a query point on an edge sees along that edge (paths along polygon edges were partly blocked before).
  This also holds for edges whose vertex coordinates make the point only approximately lie on the edge.
- queries no longer store data in the environment (the angle representations of every query point were kept).
- ``validate=True`` no longer rejects some valid triangles as self-intersecting
  (the first and the last edge were not treated as neighbours).
- ``from_grid()`` supports grids without obstacles.
- documentation: ``load_pickle`` is imported from ``extremitypathfinder`` (the documented import failed).
- documentation: describe the A* search correctly, list the exceptions raised by the ``PolygonEnvironment`` constructor.

internal:

- one concept for the free space at the vertices (``wedges.py``): every vertex position is a point with free wedges.
  Extremities, the directions leaving an origin and passing or arriving at vertices follow the same rules at every
  point (contacts included). ``find_visible()`` only checks the edges (no special cases for edges touching the origin),
  ``find_visible_from()`` applies the rules of the free wedges. Shared point on edge test ``_lies_on_edge()``.
- core review follow-up: the graph reduction ("in front of each other") also applies to the last extremity
  and uses the free wedges of the points (``Point.in_front()``). Passing a contact point is detected despite
  rounding errors of the angle representations. Vectorised the angle representation computation,
  removed unused helper functions, added regression tests (``tests/test_core_regressions.py``).
- added tests for symmetric visibility, symmetric shortest paths and the graph construction.
- resolved or removed the ``TODO`` comments in the code, open topics are tracked as GitHub issues.
- switched the project tooling from Poetry to uv: standard ``[project]`` metadata and ``[dependency-groups]``,
  ``uv_build`` build backend, ``uv.lock`` (#142).
- automated releases: "prepare release" and "tag release" GitHub workflows, ``scripts/release.py``.
- Dependabot keeps the GitHub Actions (grouped into one PR) and the pre-commit hooks up to date (#76).
- updated the pre-commit hooks (``make hookup``, e.g. ruff 0.17) and applied their fixes.


2.8.0 (2026-09-18)
-------------------

- Add support for unbounded polygon environments without an explicit boundary.
- Support CPython 3.12–3.14 and NumPy 2.3.3+.
- Drop Python <3.12 and NumPy <2.3.3; use shared dependency floors across Python versions.
- Test minimum and latest dependencies with and without Numba in isolated
  wheel installations; update Numba and SciPy version constraints.
- Validate malformed, non-finite, and zero-area polygon inputs predictably and
  add deterministic geometry correctness regressions.

internal:

- Build and install-test wheel and source artifacts before publishing, including
  the public API, CLI, README example, and optional Numba acceleration.
- Gate publishing on a matching version tag and finalize the GitHub release only
  after PyPI publication succeeds.


2.7.2 (2024-04-10)
-------------------

- added support for python 3.12

internal:

- added tests for python 3.12
- use ruff pre-commit hooks
- made dependency groups docs and plot optional
- added tox test for documentation build



2.7.1 (2023-06-16)
-------------------

internal:

- JIT compile more utility functions (including numpy.linalg.solve)
- add scipy dependency for JIT compiling numpy.linalg.solve
- updated supported python versions to ">=3.8,<3.12" (required by scipy)
- remove debug print statements and assertions


2.7.0 (2023-06-08)
-------------------

- optional Numba JIT compilation offering significant speedup
- extra: `pip install extremitypathfinder[numba]`


2.6.0 (2023-06-04)
-------------------

internal:

- implemented an optimised visibility graph algorithm: sort edges and candidates after their representation to always only check the relevant fraction of candidates for each edge. Runtime complexity O(n^2 log_2 n).
- added visibility computation tests
- automatically skip GitHub actions publishing when the version already exists. useful for minor improvements without publishing a version. build would always fail otherwise
- updated pinned dependencies to fix security alerts
- minor code refactoring


2.5.0 (2023-05-05)
-------------------

- removed need for separate ``.prepare()`` call. Storing environment boundary data automatically triggers the preparation of the visibility graph. This is a non-breaking change. The ``.prepare()`` method is still available, but it is not needed anymore.

internal:

- updated dependency specification: networkx>=3, relaxed development dependency version requirements
- included tests for python 3.11
- minor code refactoring


2.4.1 (2022-08-22)
-------------------

- bugfix: catch the case where no path is possible in the graph in the ``networkx`` A* implementation
- added speed benchmarks and performance section in the documentation with benchmark results

internal:

- optimisation: checking edges with the biggest angle range first
- optimisation: skipping visibility checks for the last extremity
- using optimised point in polygon check algorithm
- using undirected Graph: The precomputed graph usually makes up the majority of the visibility graph (in comparison to the temporarily added edges for query start and goal nodes) and this precomputed part has to be undirected. Use undirected graph everywhere.
- added test cases


2.4.0 (2022-08-19)
-------------------

- A* and graph representation based on ``networkx`` library -> new dependency



2.3.0 (2022-08-18)
-------------------

- major overhaul of all functionality from OOP to functional programming/numpy based

internal:

- added test cases




2.2.3 (2022-08-11)
-------------------

- reverting changes of version ``2.2.2``


2.2.2 (2022-07-10)
-------------------

- yanked: release was faulty, changes reverted in ``2.2.3``


2.2.1 (2022-07-10)
-------------------

- packaging completely based on ``pyproject.toml`` (poetry)
- CI/CD: automatic publishing based on GitHub Actions

2.2.0  (2021-01-25)
-------------------

- Included a command line interface
- Improved testing routines and codestyle


2.1.0 (2021-01-07)
------------------

IMPORTANT BUGFIX: in some cases the visibility computation was faulty (fix #23)

- added new test case

2.0.0 (2020-12-22)
------------------

- IMPROVEMENT: Different polygons may now intersect each other. Thanks to `Georg Hess <https://github.com/georghess>`__!
- BUGFIX: Fixed a bug that caused "dangling" extremities in the graph to be left out
- ``TypeError`` and ``ValueError`` are being raised instead of ``AssertionError`` in case of invalid input parameters with ``validate=True``. Thanks to `Andrew Costello <https://github.com/Andrewsyl>`__!

1.5.0 (2020-06-18)
------------------

- BUGFIX: fix #16. introduce unique ordering of A* search heap queue with custom class ``SearchState`` (internal)


1.4.0 (2020-05-25)
------------------

- BUGFIX: fix clockwise polygon numbering test (for input data validation, mentioned in #12)



1.3.0 (2020-05-19)
------------------

- FIX #11: added option ``verify`` to ``find_shortest_path()`` for skipping the 'within map' test for goal and start points



1.2.0 (2020-05-18)
------------------

- supporting only python 3.7+
- fix #10: Memory leak in DirectedHeuristicGraph
- fix BUG where "dangling" extremities in the visibility graph would be deleted
- using generators to refer to the polygon properties (vertices,...) of an environment (save memory and remove redundancy)
- enabled plotting the test results, at the same time this is testing the plotting functionality
- added typing

internal:

- added sphinx documentation, included auto api documentation, improved docstrings
- added contribution guidelines
- add sponsor button
- updated publishing routine
- split up requirement files (basic, tests)
- specific tags for supported python versions in wheel
- testing all different python versions with tox
- added coverage tests
- added editorconfig
- specify version in VERSION file
- added new tests


1.1.0 (2018-10-17)
------------------

- optimised A*-algorithm to not visit all neighbours of the current node before continuing



1.0.0 (2018-10-07)
------------------

- first stable public version



0.0.1 (2018-09-27)
------------------

- birth of this package
