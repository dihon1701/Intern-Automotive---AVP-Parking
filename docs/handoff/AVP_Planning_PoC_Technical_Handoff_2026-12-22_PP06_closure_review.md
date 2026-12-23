# AVP Planning PoC --- Technical Handoff / Project State

**Current continuation:** 2026-12-22 — PP01.09 implementation approved; PP01.10 handoff review pending. Read Section 21 first. Sections 1–20 below are the preserved 2026-12-17 historical handoff; their active-task pointers are superseded by Section 21. The DSU conversion workstream is paused, not deleted or promoted to production.

# AVP Planning PoC --- Technical Handoff / Project State

**Original handoff date:** 2026-12-04\
**Current update:** 2026-12-17 (DSU builder integration sandbox: M00 and NEW_MAP_02 full E2E verified)\
**Purpose:** Living technical handoff for the AVP Planning PoC. It
preserves the original project history while keeping the latest verified
state, decisions, open issues, and next actions concise and current.
Read this document before proposing changes or continuing
implementation.

------------------------------------------------------------------------

## 1. Project objective

Build an Automated Valet Parking (AVP) proof of concept using:

-   **MetaDrive** as the vehicle and parking-lot simulation environment.
-   **ROS 2 Jazzy** as the middleware and integration layer.
-   **Lanelet2** as the map representation and routing-map format.
-   A ROS 2 planning/control workflow that can receive a parking goal,
    plan a route/manoeuvre, command the simulated vehicle, and observe
    vehicle state.

The current work has two connected tracks:

1.  **Vehicle/ROS 2 integration:** MetaDrive ↔ TCP bridge ↔ ROS 2
    topics.
2.  **Map conversion:** extract the custom MetaDrive parking map,
    convert its geometry/topology into Lanelet2 OSM, and visualize it in
    RViz2.

The immediate active task is the second track: automatically convert the
MetaDrive parking map to Lanelet2 `.osm`, then validate and visualize it
in RViz2.

------------------------------------------------------------------------

## 2. Working environment

### Host and WSL

-   Windows 11.

-   WSL2, Ubuntu 24.04.5 LTS (Noble).

-   ROS 2 Jazzy.

-   Physical RAM: **24 GB**.

-   CPU: Intel Core i5-11400H, 12 logical CPUs on host.

-   GPU: NVIDIA GeForce RTX 3050 Laptop GPU, 4 GB.

-   `.wslconfig` currently configured approximately as:

    ``` ini
    [wsl2]
    memory=14GB
    processors=8
    swap=8GB
    ```

-   Ubuntu distribution was moved to `D:\WSL\Ubuntu-24.04`. The user's
    WSL/Autoware/MetaDrive working data is on D:, not C:.

-   WSLg GPU acceleration has been verified. Do not recommend installing
    a Linux NVIDIA driver inside WSL or adding a Mesa PPA without a
    specific reason.

-   Benign warning sometimes seen:
    `Xlib: extension "XFree86-DGA" missing`. It has not prevented
    MetaDrive from running.

### MetaDrive Python environment

-   Virtual environment: `~/avp_ws/metadrive_env`

-   MetaDrive repository: `~/avp_ws/metadrive`

-   Package: `metadrive-simulator 0.4.3`, editable install from the
    repository.

-   Activate:

    ``` bash
    source ~/avp_ws/metadrive_env/bin/activate
    ```

-   Run MetaDrive scripts with:

    ``` bash
    env -u PYTHONPATH python <script.py>
    ```

    This avoids ROS 2 `PYTHONPATH` entries interfering with the
    MetaDrive virtual environment.

-   Important: scripts are generally kept in `~` rather than inside
    `~/avp_ws/metadrive`, because the repository directory name can
    shadow the Python package import.

### ROS 2 environment

For ROS 2 commands:

``` bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

ROS 2 workspace: - `~/ros2_ws`

------------------------------------------------------------------------

## 3. Custom MetaDrive parking map

The custom map is built from a `FirstPGBlock` followed by a `ParkingLot`
block.

The relevant configuration is:

``` python
parking_map_config = {
    "type": "pg_map_file",
    "config": [
        {"id": "I", "pre_block_socket_index": 0},
        {
            "id": "P",
            "pre_block_socket_index": 0,
            "one_side_vehicle_number": 2,
            "radius": 4,
            "length": 8,
        },
    ],
    "lane_width": 3.5,
    "lane_num": 1,
    "exit_length": 30,
    "start_position": [0, 0],
}
```

Known map structure: - Block 0: `FirstPGBlock`, ID `I`. - Block 1:
`ParkingLot`, ID `P`. - Approximate map extent: x = 0 to 45.5 m; y = -12
to 15.5 m. - `Map blocks: 2`.

Relevant existing scripts: - `~/avp_parking_env.py` -
`~/avp_keyboard_test.py` - `~/avp_metadrive_bridge.py`

The manual-control test has been made stable: - W: forward. - S: brake /
reverse depending on the reverse configuration. - A/D: steering. -
Reverse has been enabled and tested. - The terminal-based Enter-to-stop
handling was revised using a threading approach.

------------------------------------------------------------------------

## 4. ROS 2 ↔ MetaDrive integration status

### Architecture

There are two Python environments/processes:

-   MetaDrive runs in its dedicated virtual environment.
-   ROS 2 bridge runs in the system ROS 2 Python environment.

They communicate through a TCP socket using JSON Lines on
`127.0.0.1:5000`.

Data flow: - ROS 2 bridge subscribes to `/vehicle/cmd`. - Bridge sends
vehicle commands to MetaDrive over TCP. - MetaDrive applies commands in
its simulation main loop. - MetaDrive sends vehicle state back over
TCP. - Bridge publishes `/vehicle/state`.

Important threading constraint: - `env.step()` must be called only from
MetaDrive's main simulation thread. - The TCP thread should exchange
data, not step the simulation.

### ROS 2 interfaces

Custom package: - `avp_interfaces`

Messages: - `VehicleCommand.msg`: Header, steering, throttle, brake,
gear. - `VehicleState.msg`: Header, x, y, heading, speed, gear.

### Bridge package

-   Package: `avp_bridge`
-   Location: `~/ros2_ws/src/avp_bridge`
-   ROS 2 node: `bridge_node`

Start MetaDrive bridge:

``` bash
source ~/avp_ws/metadrive_env/bin/activate
cd ~
env -u PYTHONPATH python ~/avp_metadrive_bridge.py
```

Start ROS 2 bridge in another terminal:

``` bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run avp_bridge bridge_node
```

Verified: - TCP bridge works bidirectionally. - `/vehicle/state` has
been observed publishing at approximately 15 Hz. - `/vehicle/cmd`
commands reach the simulator. - Bridge mode is ROS-command-driven;
keyboard control is not the control interface in this mode.

Known topics include: - `/map` - `/mission/goal` - `/vehicle/cmd` -
`/vehicle/state` - `/planning/trajectory` - `/planning/status` -
`/avp/map_markers` - `/avp/vehicle_marker`

Gear note: - Gear `P` behavior currently uses a simulator-level
brake/velocity clamp (a software hold), not a real mechanical parking
pawl. - `gear` in `VehicleState` echoes the commanded gear; it is not an
independent physical gear sensor.

------------------------------------------------------------------------

## 5. Existing Lanelet2 map and RViz2 visualization

Existing map-generation scripts: - `~/build_avp_lanelet_map.py` -
`~/build_avp_lanelet_map_v2.py` - `~/build_avp_lanelet_map_v3.py`

Existing OSM files: - `~/avp_parking_base.osm` -
`~/avp_parking_base_v2.osm` - `~/avp_parking_base_v3.osm`

### V3 map contents

The V3 OSM currently contains: - 3 Lanelets. - 4 parking Areas. - 24
nodes. - 10 ways. - 7 relations.

Lanelet layout: - Lanelet 1001: +X direction, x = 0 to 20.75. - Lanelet
1003: +X direction, x = 20.75 to 41.5. - Lanelet 1002: -X direction, x =
41.5 to 0. - Four parking Areas represent the parking spaces.

### Validation already performed

Lanelet2 routing graph test with Germany/Vehicle configuration: - 3
Lanelets loaded. - 4 Areas loaded. - Lanelet 1001 follows 1003. -
Lanelet 1003 has previous Lanelet 1001. - Lanelet 1002 is currently
independent. - `canPass` returned true for the tested lanelets. -
`checkValidity(False)` reported no graph-level errors.

Important limitations: - `checkValidity(False)` is not proof that the
map is semantically complete or that every intended route is possible. -
No full route query has yet been completed. - Parking Areas are not
routable Lanelets and are not automatically connected to access lanes. -
`io.Origin(0,0,0)` is a synthetic local origin, not a real GPS origin. -
Some temporary LineString construction in the parking-area helper may be
redundant. - Speed limits and regulatory elements have not been added. -
Germany/Vehicle is only the current test traffic-rule configuration; it
does not establish Vietnamese traffic semantics.

### RViz2

Existing visualization scripts: - `~/map_visualizer.py` -
`~/vehicle_visualizer.py`

Current behavior: - `map_visualizer.py` loads
`~/avp_parking_base_v3.osm` and publishes `/avp/map_markers` using
TRANSIENT_LOCAL QoS. - It displays Lanelet surfaces, boundaries,
centerlines, Area surfaces, and labels. - Parking Area triangulation
currently uses a triangle fan and is suitable only for simple convex
polygons. - `vehicle_visualizer.py` publishes a simple cube/arrow/text
MarkerArray, not a detailed vehicle mesh. - RViz2 setup: Fixed Frame =
`map`, view = `TopDownOrtho`, display map and vehicle markers together.

------------------------------------------------------------------------

## 6. Current active task: MetaDrive map extraction → Lanelet2 OSM

### Goal

Build a reproducible conversion pipeline:

1.  Inspect MetaDrive map/lane APIs.
2.  Extract lane geometry and topology.
3.  Export an intermediate JSON representation.
4.  Convert selected road/lane geometry into Lanelet2 Lanelets and
    parking-space Areas.
5.  Convert topology and connectivity.
6.  Write `.osm`.
7.  Load and validate with Lanelet2.
8.  Visualize in RViz2.
9.  Compare the converted map against the MetaDrive source map.

Do not overwrite the existing V3 OSM or scripts during development.
Prefer new versioned files/scripts (for example, `_auto_v1`) until the
automatic output is validated.

### Work completed in the current inspection phase

The user supplied `Kết quả chạy lệnh 1.txt`. It was readable and
contained 898 lines. It documented MetaDrive API and map inspection
results.

The inspection established:

-   `NodeRoadNetwork.graph` is the relevant road graph structure.
-   Graph keys have the form `(start_node, end_node, lane_index)`.
-   `get_all_lanes()` returned 48 lane entries.
-   Lane classes encountered: `StraightLane` and `CircularLane`.
-   Useful lane geometry methods include:
    -   `position(s, lateral)`
    -   `width_at(s)`
    -   `heading_theta_at(s)`
    -   `heading_at(s)`
-   Useful network methods observed include:
    -   `get_all_lanes`
    -   `get_lane`
    -   `get_positive_lanes`
    -   `get_negative_lanes`
    -   `has_connection`
    -   `shortest_path`
    -   `bfs_paths`
-   `PGMap` and `NodeRoadNetwork` are involved in the map
    representation.
-   `ParkingLot.dest_roads` contains four parking destination Road
    objects.

### Four parking destination lanes

The four destination roads correspond to four 8 m long, 3.5 m wide
lanes:

  Parking slot   Graph key                   Centerline start → end       Heading
  -------------- --------------------------- ---------------------------- ---------
  P1             `('1P1_1_', '1P1_2_', 0)`   (37.5, 7.5) → (37.5, 15.5)   +π/2
  P2             `('1P2_1_', '1P2_2_', 0)`   (34, 7.5) → (34, 15.5)       +π/2
  P3             `('1P3_1_', '1P3_2_', 0)`   (34, -4) → (34, -12)         -π/2
  P4             `('1P4_1_', '1P4_2_', 0)`   (37.5, -4) → (37.5, -12)     -π/2

These are useful source geometries for defining the four parking spaces,
but the conversion must still decide whether each should be represented
as an Area, a Lanelet, or both (e.g. an Area for the physical parking
space and a separate access Lanelet if the intended routing model
requires one).

### Main road geometry observed

Examples of main road lanes: - `('>', '>>', 0)`: x = 0 → 10, y = 0. -
`('>>', '>>>', 0)`: x = 10 → 30, y = 0. - `('>>>', '1P0_0_', 0)`: x = 30
→ 41.5, y = 0. - Reverse-direction lanes occur on y = 3.5, travelling
from x = 41.5 back to x = 30, x = 30 back to x = 10, and x = 10 back to
x = 0. - An additional right-end segment was observed: -
`('1P0_0_', '1P0_1_', 0)`: x = 41.5 → 45.5, y = 0. - reverse counterpart
`('-1P0_1_', '-1P0_0_', 0)`: x = 45.5 → 41.5, y = 3.5.

There are also short straight and circular connectors around the parking
block. Some may be access paths or transition geometries rather than
independent full road segments.

### Critical caution: do not convert all 48 lanes blindly

The 48 entries include: - Main driving lanes. - Short straight
connectors. - Circular connectors. - Parking-related access lanes. -
Potential reverse-direction counterparts or geometrically overlapping
alternatives.

A direct one-object-to-one-Lanelet conversion may create: - Duplicate or
overlapping Lanelets. - Incorrect directionality. - Tiny fragments that
should be merged. - Incorrect connectivity at junctions. - Confusion
between parking-space geometry and drivable access geometry.

The next step must classify the graph entries and establish the intended
semantic map before generating OSM.

### Critical unresolved check: lateral sign / left-right boundary convention

Do **not** assume the previous inspection's printed `left`/`right`
labels are correct.

For a lane travelling along +X, geometric left should be toward global
+Y. The inspection output included boundary labels that may have been
assigned using a sign convention that needs explicit verification.

Before using Lanelet2 `left` and `right` boundary tags, run a targeted
test that prints the two lateral offsets separately and compares them to
the geometric left vector:

``` python
lane = ...  # select a known StraightLane whose heading is approximately 0
theta = lane.heading_theta_at(0)
half_width = lane.width_at(0) / 2

p_plus = lane.position(0, +half_width)
p_minus = lane.position(0, -half_width)

left_vector = (-math.sin(theta), math.cos(theta))

print("heading:", theta)
print("+half:", p_plus)
print("-half:", p_minus)
print("geometric left vector:", left_vector)
```

For heading 0, the geometric left vector is (0, +1). Determine which
returned point lies on that side. Then confirm with a lane travelling in
the opposite direction. Only after this check should the exporter assign
Lanelet2 left/right boundaries.

------------------------------------------------------------------------

## 7. Recommended next actions --- continue in this order

### Phase 1 --- Finish API and semantic inspection

1.  Run the explicit lateral-sign diagnostic described above.
2.  Print the 48 graph entries in a compact table containing:
    -   graph key;
    -   lane class;
    -   length;
    -   width;
    -   start/end centerline coordinates;
    -   start/end heading;
    -   whether it is one of the four destination lanes.
3.  Group lanes into:
    -   main driving lanes;
    -   connectors;
    -   parking access lanes;
    -   parking-space destination geometry;
    -   reverse-direction counterparts.
4.  Determine which short segments should be merged into longer Lanelets
    and which should remain separate due to curvature or junction
    topology.
5.  Record the chosen semantic interpretation before coding the
    exporter.

**Exit criteria:** a documented lane classification and confirmed
left/right convention.

### Phase 2 --- Build a geometry extractor

Create a new script, not an overwrite of existing scripts. It should: -
Read the active MetaDrive map/network. - Iterate the selected graph
entries. - Sample each lane centerline and both boundaries. - Use
adaptive or sufficiently dense sampling for `CircularLane` geometry. -
Record graph key, class, length, width, headings, and sampled points. -
Extract the four parking-space polygons or enough source geometry to
derive them. - Preserve source IDs and relationships.

Suggested intermediate format: JSON.

**Exit criteria:** JSON can be loaded independently and contains enough
geometry to reconstruct the selected road and parking geometry.

### Phase 3 --- Convert geometry to Lanelet2 primitives

-   Create OSM nodes and ways for left/right boundaries.
-   Create Lanelet relations for drivable road segments.
-   Create Area relations for parking spaces where appropriate.
-   Ensure left/right ways are ordered consistently with the Lanelet2
    direction convention.
-   Avoid duplicate nodes/ways where shared boundaries are intended.
-   Keep IDs deterministic and unique.

**Exit criteria:** OSM loads and the number and geometry of
Lanelets/Areas match the documented classification.

### Phase 4 --- Convert topology

-   Translate MetaDrive directed connections into Lanelet2
    `following`/`previous` or shared-boundary adjacency where
    semantically correct.
-   Do not equate every `has_connection()` result with a valid Lanelet
    successor.
-   Check direction, endpoint proximity, and intended drivable
    continuity.
-   Model parking entry/exit access explicitly if the routing model
    requires it.

**Exit criteria:** intended route connectivity is present without
accidental connections or duplicate paths.

### Phase 5 --- Write and validate OSM

-   Write to a new file, e.g. `avp_parking_auto_v1.osm`.
-   Load it using Lanelet2.
-   Run validity checks.
-   Build a routing graph.
-   Query at least one route along the main road and routes to/from
    parking access locations.
-   Inspect the four parking Areas and ensure they do not overlap
    incorrectly with road surfaces.

**Exit criteria:** no unexpected validity errors; route tests match the
intended map design.

### Phase 6 --- Visualize and compare in RViz2

-   Adapt or reuse `map_visualizer.py` to load the new OSM.
-   Visualize Lanelet boundaries, centerlines, Lanelet surfaces, and
    parking Areas.
-   Compare the output against the MetaDrive top-down map.
-   Check coordinate alignment, orientation, parking-space dimensions,
    and connector curvature.
-   Keep the old V3 map available for comparison.

**Exit criteria:** the automatic Lanelet2 map visually matches the
source map and supports the intended AVP route queries.

------------------------------------------------------------------------

## 8. Current project risks / decisions to preserve

1.  **Do not overwrite known-good artifacts.** Keep V3 files intact;
    generate new versioned outputs.
2.  **Do not blindly convert 48 lanes into 48 Lanelets.** First classify
    and understand the topology.
3.  **Verify lateral sign before tagging boundaries.** The previous
    left/right labels may be ambiguous.
4.  **Separate parking-space geometry from drivable access geometry.** A
    parking Area is not automatically routable.
5.  **Do not infer physical gear behavior from the ROS message.**
    Current Park is a simulator software hold.
6.  **Keep MetaDrive and ROS 2 Python environments separate.** Use
    `env -u PYTHONPATH` for MetaDrive commands.
7.  **Keep `env.step()` on the MetaDrive main thread.**
8.  **Treat current Lanelet2 Germany/Vehicle configuration as a test
    setting only**, not as a completed local traffic-rule model.
9.  **No full route validation has yet been completed** for the V3 map.
10. The current active task is map extraction/conversion; do not jump
    into a new planner architecture until this task's scope and
    validation criteria are clear.

------------------------------------------------------------------------

## 9. Useful command reminders

### MetaDrive

``` bash
source ~/avp_ws/metadrive_env/bin/activate
cd ~
env -u PYTHONPATH python <script.py>
```

### ROS 2

``` bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

### Inspect current ROS 2 nodes/topics

``` bash
ros2 node list
ros2 topic list
ros2 topic echo --once /vehicle/state
```

### Start MetaDrive bridge

``` bash
source ~/avp_ws/metadrive_env/bin/activate
cd ~
env -u PYTHONPATH python ~/avp_metadrive_bridge.py
```

### Start ROS 2 bridge

``` bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run avp_bridge bridge_node
```

------------------------------------------------------------------------

## 10. How a future assistant should continue

At the beginning of a new conversation:

1.  Read this handoff document first.
2.  Ask for the latest command output or current file only if the next
    step depends on state that may have changed since this document was
    written.
3.  Continue from **Phase 1**, not from the beginning of the project.
4.  First resolve the lateral-sign diagnostic and classify the 48 lanes.
5.  Give one bounded step at a time: explain the purpose, provide the
    exact command/script, wait for the user's output, then interpret it
    before moving on.
6.  Do not assume a command succeeded unless the user supplies its
    output.
7.  Do not silently replace existing files or make broad changes. Use
    new versioned files and explain exactly what each script reads and
    writes.
8.  Clearly distinguish:
    -   facts verified by user-provided command output;
    -   design decisions;
    -   hypotheses that still need testing.
9.  Update this handoff document whenever a significant milestone is
    completed, a design decision changes, or a new issue is discovered.

**Immediate next step:** run the explicit lateral-sign diagnostic on a
known +X StraightLane, then classify all 48 lane graph entries before
writing the automatic exporter.

------------------------------------------------------------------------

# 11. Current project state update --- 2026-12-11

This section supersedes the earlier "Immediate next step" where the two
conflict. Sections 1--10 above are retained as the historical handoff
from 2026-12-04.

## 11.1 Current active focus

The active work has progressed beyond the initial API/semantic
inspection and the first automatic Lanelet2 OSM conversion.

The current focus is now:

**Generalize the existing MetaDrive `pg_map_file` → Lanelet2 OSM
conversion pipeline so it can support multiple procedural MetaDrive
maps, while preserving the validated current baseline and changing the
pipeline incrementally.**

The user selected the following scope and constraints:

-   Scope: multiple procedural MetaDrive maps (`pg_map_file`).
-   Preserve the existing baseline; do not rewrite the pipeline
    wholesale.
-   Work incrementally, validating each step before proceeding.
-   Phase 1 is infrastructure/configuration refactoring, not
    conversion-algorithm redesign.
-   Keep the `_03` run immutable. Use new output directories for
    experiments.
-   JSON configuration is preferred initially; use Python
    standard-library `json` and avoid adding dependencies.
-   Do not change geometry extraction, sampling, classification,
    parking-pair semantics, Lanelet2 model/topology, OSM export,
    routing, or BFS algorithms during Phase 1.
-   The user expects one bounded step at a time and will provide command
    output in chunks. Analyze each chunk before asking for more
    information or proposing another command.

## 11.2 Current environment details confirmed or corrected

-   Windows 11, WSL2, Ubuntu 24.04.5, ROS 2 Jazzy.
-   Physical RAM: 24 GB.
-   CPU: Intel Core i5-11400H.
-   GPU: NVIDIA RTX 3050 Laptop GPU, 4 GB.
-   WSL distro resides at `D:\WSL\Ubuntu-24.04`; project data is on D:,
    not C:.
-   WSL configuration: approximately 14 GB memory, 8 processors, 8 GB
    swap.
-   MetaDrive repository: `~/avp_ws/metadrive`.
-   MetaDrive virtual environment: `~/avp_ws/metadrive_env`.
-   MetaDrive package: `metadrive-simulator 0.4.3`, editable install.
-   ROS 2 system environment: source `/opt/ros/jazzy/setup.bash`.
-   Lanelet2 is available through ROS 2 Jazzy at
    `/opt/ros/jazzy/lib/python3.12/site-packages/lanelet2`.
-   MetaDrive venv uses Python 3.12 and has Shapely 2.2.0, NumPy 2.5.5;
    it can import Lanelet2.
-   System Python has NumPy 1.26.4 but no Shapely.
-   For MetaDrive scripts, continue to use the dedicated venv and
    `env -u PYTHONPATH` to avoid ROS environment contamination.
-   Avoid package installation or environment changes unless explicitly
    needed and approved.

## 11.3 Validated fine-conversion baseline

### Reference and run directories

-   Source/reference scripts and artifacts:
    `~/metadrive_lanelet2_pipeline_run_20261208_01`
-   Validated run directory:
    `~/metadrive_lanelet2_pipeline_run_20261208_03`
-   Run log:
    `~/metadrive_lanelet2_pipeline_run_20261208_03/pipeline.log`
-   OSM:
    `~/metadrive_lanelet2_pipeline_run_20261208_03/metadrive_lanelet2_candidate_fine.osm`
-   OSM SHA256:
    `9e9d60aff1f4e5a40f8ac03b35c058c724f8f998223df6cbff866ea01fe13f57`
-   Do not modify `_03`; use it as a read-only reference.

### Geometry and semantic model

-   Fine geometry sampling interval: 0.05 m.
-   Source MetaDrive graph entries: 48.
-   Lane classification:
    -   `MAIN_ROAD`: 8
    -   `PARKING_SPACE_LANE`: 8
    -   `ACCESS_CONNECTOR`: 32
-   Lanelet2 model:
    -   40 Lanelets.
    -   4 parking Areas.
    -   8 parking source lanes are mapped in pairs to 4 physical parking
        Areas; they are not exported as 8 Lanelets.
-   The model uses a 0.02 m parking-pair geometry tolerance.
-   The 4 parking Areas each have 2 incoming and 2 outgoing access
    relations.

### Authoritative topology

-   Original MetaDrive graph candidates: 54.
-   Accepted authoritative relations:
    -   Lanelet → Lanelet: 38.
    -   Lanelet → Area: 8.
    -   Area → Lanelet: 8.
-   Unmapped edges: 0.
-   Geometry-only candidates: 40, comprising 8 same-direction and 32
    opposite-direction candidates. These are not automatically promoted
    to authoritative topology.
-   The authoritative manifest validator reported 17/17 checks passing.
-   The routing adapter uses the authoritative manifest as a whitelist
    for Lanelet→Lanelet routing.

### OSM export and round-trip facts

-   OSM export contains:
    -   40 Lanelets.
    -   4 Areas.
    -   60 LineStrings.
    -   8,113 Points.
-   OSM file size: 1,312,199 bytes.
-   Geometry round-trip compared 9,992 boundary points.
-   Maximum coordinate error: `7.816957589411425e-07 m`.
-   Lanelet2 RoutingGraph validity errors: 0.
-   Source Lanelet IDs and Area IDs were preserved after reload.

### Routing adapter and BFS

-   Raw Lanelet2 RoutingGraph transitions: 46.
-   Authoritative Lanelet→Lanelet transitions: 38.
-   Extra geometric transitions excluded by the adapter: 8.
-   Missing authoritative transitions: 0.
-   Adapter checks reported:
    -   40 Lanelets.
    -   38 authoritative edges.
    -   46 raw RoutingGraph edges.
    -   8 excluded geometric edges.
    -   no missing authoritative edges.
    -   4 parking Areas, each with 2 entries and 2 exits.
-   BFS whitelist graph:
    -   40 nodes.
    -   38 edges.
-   BFS tests reported valid route found, route uses only authoritative
    edges, excluded edges are not accepted, and all authoritative edges
    are routable.

## 11.4 Important baseline caveat: Stage 6 reports REVIEW_REQUIRED

The `_03` log was inspected on 2026-12-11. The pipeline prints that all
10 stages completed, but this does **not** mean all validations passed.

Stage 6 (`export_metadrive_lanelet2_fine.py`) reported:

``` text
Expected Lanelet -> Lanelet edges: 38
Actual following edges: 46
Matched edges: 38
Missing edges: 0
Extra edges: 8

[PASS] lanelet_count_40
[PASS] area_count_4
[PASS] source_lane_ids_preserved
[PASS] source_area_ids_preserved
[PASS] geometry_round_trip_error_below_1mm
[PASS] routing_graph_no_validity_errors
[PASS] all_38_source_edges_matched
[FAIL] no_unexpected_following_edges

FINAL STATUS: REVIEW_REQUIRED
```

The eight extra transitions were printed in the log:

``` text
["-1P0_0_","1P2_0_",0] -> ["1P3_3_","1P3_4_",0]
["-1P0_0_","1P3_3_",0] -> ["1P2_0_","1P2_1_",0]
["1P1_6_","1P1_7_",0] -> ["1P4_9_","->>>",0]
["1P2_8_","1P2_9_",0] -> ["1P3_7_","1P0_0_",0]
["1P3_6_","1P3_7_",0] -> ["1P2_9_","1P0_0_",0]
["1P4_8_","1P4_9_",0] -> ["1P1_7_","->>>",0]
[">>>","1P1_3_",0] -> ["1P4_0_","1P4_1_",0]
[">>>","1P4_0_",0] -> ["1P1_3_","1P1_4_",0]
```

The exporter currently defines:

``` python
"no_unexpected_following_edges": len(extra_edges) == 0
```

Thus Stage 6 flags the eight extra geometric transitions, even though
all 38 source-authoritative transitions are present. The routing adapter
later treats the 8 extra transitions as excluded geometric edges and
validates successfully.

The exporter prints `FINAL STATUS: REVIEW_REQUIRED` but does not raise a
nonzero exit code for failed final checks. Consequently, the shell
orchestrator continues to Stage 7 and beyond. Stages 8, 9, and 10 pass,
and the shell reports all stages completed.

**Interpretation:** `_03` is a valuable geometry/OSM/topology baseline,
but it is not accurate to describe the run as 10/10 validation stages
passing. Stage 6 has a known failing check. Do not silently change the
check to PASS or discard the eight edges. In the future refactor, define
the intended validation contract explicitly: authoritative source edges
must all be present; raw geometric extras may be recorded and excluded
by the adapter if that is the accepted architecture. A genuine failure
must produce a nonzero exit code so the orchestrator can stop.

The `_03` OSM, manifest, and log remain immutable reference artifacts.

## 11.5 Pipeline source inventory and architecture audit

The source directory `_01` contains the existing scripts:

-   `run_pipeline.sh`
-   `export_metadrive_geometry_fine.py`
-   `analyze_metadrive_topology.py`
-   `classify_metadrive_lanes_fine.py`
-   `build_lanelet2_model_fine.py`
-   `build_metadrive_lanelet2_topology_fine.py`
-   `build_lanelet2_authoritative_topology_fine.py`
-   `export_metadrive_lanelet2_fine.py`
-   `validate_authoritative_topology_fine.py`
-   `lanelet2_routing_adapter_fine.py`
-   `test_lanelet2_routing_adapter_fine.py`

It also contains the fine JSON/OSM artifacts and several backup files.
`_03` contains output artifacts and `pipeline.log`, not the source
scripts.

The scripts have been reviewed. The following are the main
generalization constraints found:

  ---------------------------------------------------------------------
  Component                          Current design / issue to address
                                     later
  ---------------------------------- ----------------------------------
  `run_pipeline.sh`                  Has safe new-output-directory
                                     guards and 10-stage orchestration,
                                     but
                                     environment/repository/venv/ROS
                                     paths are machine-specific. Uses
                                     `HOME="$RUN_DIR"` to direct
                                     outputs.

  Geometry exporter                  Fixed map configuration, 0.05 m
                                     sampling interval, expected lane
                                     count 48, and HOME-relative output
                                     path. Extraction uses MetaDrive
                                     graph and lane geometry APIs.

  Topology analyzer                  Repeats the map configuration,
                                     expects 48 lanes, uses fixed
                                     endpoint/heading thresholds, and
                                     reinitializes MetaDrive to inspect
                                     the live graph.

  Classifier                         Uses hardcoded source lane IDs for
                                     8 main-road and 8 parking-space
                                     lanes; remaining 32 become broad
                                     `ACCESS_CONNECTOR`. This is not
                                     yet a generalized semantic
                                     classifier.

  Lanelet2 model builder             Hardcodes 4 parking pairs and
                                     expected counts 4 Areas / 40
                                     Lanelets / 8 parking source lanes
                                     / 48 total. Uses 0.02 m geometry
                                     tolerance.

  Topology candidate builder         Correctly separates
                                     Lanelet→Lanelet, Lanelet→Area,
                                     Area→Lanelet and geometry-only
                                     candidates. Needs duplicate
                                     source-ID/edge detection rather
                                     than silent dictionary overwrites.

  Authoritative manifest builder     Explicitly whitelists the three
                                     accepted relation groups, but has
                                     hardcoded map-profile counts and
                                     uses assertions.

  OSM exporter                       Uses shared Point/LineString
                                     caches, source IDs, Lanelet2
                                     write/reload, geometry round-trip,
                                     and RoutingGraph validation. Has
                                     hardcoded counts and currently
                                     fails
                                     `no_unexpected_following_edges`
                                     because raw graph has 8 geometric
                                     extras. It prints review status
                                     without failing the process.

  Manifest validator                 Independently compares the three
                                     relation groups and Area access
                                     counts; currently tied to the
                                     four-Area profile and does not
                                     fully validate all
                                     endpoints/duplicate edges.

  Routing adapter                    Correctly uses manifest whitelist
                                     for authoritative Lanelet routing
                                     and records 8 raw geometric extras
                                     as excluded; map counts and some
                                     structural assumptions are fixed.

  BFS test                           Tests whitelist routing and
                                     excluded edges; node/edge counts
                                     are hardcoded to the current map
                                     profile.
  ---------------------------------------------------------------------

Do not implement these generalizations all at once. The audit identifies
future work, not permission to redesign every algorithm in Phase 1.

## 11.6 Phase 1 refactor plan --- infrastructure only

The agreed Phase 1 scope is:

1.  Common JSON configuration schema and loader.
2.  Path management and explicit separation of
    source/config/input/output directories.
3.  Shared JSON read/write helpers, including atomic writes.
4.  Common metadata and validation foundations.
5.  Orchestrator accepts a config file and explicit output directory.
6.  First integration target: geometry exporter, preserving its
    extraction behavior.

Suggested initial JSON configuration (illustrative; validate schema
against actual MetaDrive API before implementation):

``` json
{
  "schema_version": 1,
  "map": {
    "name": "current_pg_map",
    "type": "pg_map_file",
    "config": [
      {"id": "I", "pre_block_socket_index": 0},
      {
        "id": "P",
        "pre_block_socket_index": 0,
        "one_side_vehicle_number": 2,
        "radius": 4,
        "length": 8
      }
    ],
    "lane_width": 3.5,
    "lane_num": 1,
    "exit_length": 30,
    "start_position": [0, 0]
  },
  "geometry": {
    "sampling_interval": 0.05
  },
  "lanelet2": {
    "coordinate_precision": 8,
    "projection": {
      "type": "local_cartesian",
      "origin": [0, 0, 0]
    },
    "traffic_rules": {
      "location": "de",
      "participant": "vehicle"
    }
  },
  "validation": {
    "strict_source_graph": true,
    "reject_unmapped_edges": true
  }
}
```

Possible common module responsibilities:

-   `load_config(...)`
-   `resolve_paths(...)`
-   `load_json(...)`
-   `save_json_atomic(...)`
-   required-key and type validation
-   unique-ID validation
-   common metadata construction
-   run-manifest creation

Potential future directory layout (do not move files until a migration
step is explicitly planned):

``` text
metadrive_lanelet2_pipeline/
  src/
  configs/
  runs/
```

### Phase 1 checkpoints

-   Checkpoint 0: freeze and record baseline hashes/artifacts.
-   Checkpoint 1: add and test config loader only.
-   Checkpoint 2: add and test common path/JSON/atomic-write utilities.
-   Checkpoint 3: refactor orchestrator to accept config and explicit
    output directory.
-   Checkpoint 4: integrate config into geometry exporter only.
-   Checkpoint 5: run compatibility checks against a new output
    directory and compare geometry output to baseline.

No changes to classification, model construction, topology semantics,
OSM export, adapter, or BFS in Phase 1.

## 11.7 Confirmed constraints and open questions

### Preserve

-   `_03` baseline and OSM hash.
-   Existing 48-source-lane extraction result and 0.05 m sampling for
    the current map.
-   The current semantic distinction: 8 parking source lanes map to 4
    physical parking Areas.
-   The authoritative topology manifest as the source of truth for
    routing whitelist.
-   Geometry-only candidates remain separate from authoritative
    connectivity.
-   Lanelet→Area and Area→Lanelet access relations remain distinct from
    Lanelet→Lanelet routing edges.
-   MetaDrive and ROS 2 Python environments remain isolated.

### Resolve in a later, explicitly scoped step

-   Define the generalized map-profile configuration without changing
    extraction semantics.
-   Decide how expected counts should be represented: map-specific
    expected profile, structural constraints, or optional strict checks.
-   Determine how the exporter should report raw RoutingGraph geometric
    extras while remaining consistent with the adapter whitelist.
-   Make exporter validation failures propagate as nonzero exit codes.
-   Replace hardcoded source IDs and parking pairs only in a later
    semantic-generalization phase, not Phase 1.
-   Decide whether Stage 2 should consume source graph metadata exported
    by Stage 1 rather than starting a second MetaDrive instance. This
    requires a separate design decision after the current pipeline
    dependencies are fully considered.
-   Keep geometry-only candidates out of authoritative topology unless
    separately justified and validated.

## 11.8 Continuation and handoff maintenance protocol

-   Continue in Vietnamese and work one bounded step at a time.
-   Analyze each supplied output before proposing the next command.
-   Distinguish verified facts, design decisions, and hypotheses.
-   Do not modify `_20261208_03` or the Phase 1 release snapshot.
-   Use a new run directory for every experiment.
-   Before code edits, identify exact files, intended behavior, and
    tests.
-   Do not claim all baseline checks passed: Stage 6 remains
    `REVIEW_REQUIRED`; Stages 8--10 passed.
-   Maintain this document as a **living handoff**, not an append-only
    transcript:
    1.  Update the current-state summary and active phase in place.
    2.  Keep completed-phase summaries short: objectives, key decisions,
        verified outcomes, unresolved caveats, and release location.
    3.  Do not record every shell command or repeated test output.
    4.  Move superseded implementation detail into a compact historical
        note or remove duplication when it is no longer needed.
    5.  Keep exact paths, hashes, counts, and failure conditions when
        they are needed to reproduce or audit a result.
    6.  Update the next actions only when the current milestone is
        verified.
-   Do not automatically resume with a command; follow the user's next
    instruction.

------------------------------------------------------------------------

## 12. Phase 1 release completion --- 2026-12-11

### 12.1 Release status

**Phase 1 infrastructure refactor and release snapshot are complete.**

-   Workspace: `~/metadrive_lanelet2_pipeline_v2`
-   Full integration run:
    `~/metadrive_lanelet2_pipeline_run_20261211_04`
-   Release snapshot: `~/metadrive_lanelet2_phase1_release_20261211`
-   Release notes: `RELEASE_NOTES.md`
-   Checksum manifest: `SHA256SUMS`
-   Release contents: 14 source files, 1 config, 7 artifacts, 1 pipeline
    log, 1 release-notes file.
-   Final checksum verification: **24/24 PASS**.

The Phase 1 release is the frozen reference for subsequent work. Do not
edit it in place. Create a new workspace/run/release version for later
phases.

### 12.2 Verified Phase 1 outcome

-   The orchestrator accepts an explicit output directory and optional
    configuration file.
-   Shared JSON configuration, path handling, atomic JSON writing, and
    validation foundations are integrated.
-   All 10 orchestrator stages returned exit code 0 in the full run.
-   Geometry/classification/model/topology data matched the prior
    single-map regression baseline, apart from expected timestamps and
    source-path metadata.
-   OSM SHA256 matched the established baseline:
    `9e9d60aff1f4e5a40f8ac03b35c058c724f8f998223df6cbff866ea01fe13f57`.

**Important caveat remains:** Stage 6 reports `REVIEW_REQUIRED` because
the raw Lanelet2 RoutingGraph contains 8 additional geometric
transitions beyond the 38 authoritative transitions. The adapter
excludes those 8; the authoritative topology validator, adapter, and BFS
tests passed. Do not describe Phase 1 as having every validation check
pass.

### 12.3 Phase 1 exit decision

Phase 1 is closed as an infrastructure/configuration refactor for the
current default `pg_map_file` map. It does **not** yet prove support for
multiple map configurations. That is the central objective of the next
phase.

------------------------------------------------------------------------

## 13. Roadmap for the remaining phases

The roadmap below is intentionally a high-level plan. Each phase will be
broken into small, verified checkpoints only when that phase begins.

### Phase 2 --- Map profiles and geometry generalization

**Objective:** Support more than the current default procedural map
without silently relying on fixed lane counts or fixed map dimensions.

Planned work: - Define a small, explicit map test matrix with distinct
`pg_map_file` configurations. - Identify which map parameters affect
graph structure and geometry. - Separate map-specific expectations from
general structural validation. - Generalize geometry export and topology
analysis inputs while preserving the existing extraction semantics where
possible. - Test each map in an isolated run directory.

Exit criteria: - At least two meaningfully different map configurations
complete geometry extraction. - No fixed `48`-lane assumption is
incorrectly applied to every map. - Geometry outputs are internally
consistent and reproducible.

### Phase 3 --- Semantic classification and Lanelet2 model generalization

**Objective:** Remove current-map-specific assumptions from lane
classification and model construction.

Planned work: - Replace hardcoded source lane IDs with validated,
configurable or geometry/topology-derived semantic rules. - Generalize
parking-space detection and pairing beyond four fixed pairs. - Validate
lane direction, shared boundaries, connector roles, and parking Area
access relationships. - Preserve the distinction between physical
parking Areas and drivable access Lanelets.

Exit criteria: - The supported map test matrix produces coherent
Lanelet/Area models. - No duplicate, missing, or silently overwritten
source IDs or semantic relationships. - Model validation is based on map
profile/structural invariants rather than fixed counts from the original
map.

### Phase 4 --- Topology, OSM, routing, and regression hardening

**Objective:** Make conversion correctness explicit and ensure failures
are detectable by the orchestrator.

Planned work: - Define the authoritative topology contract and the
treatment of raw geometric RoutingGraph extras. - Make genuine
exporter/validator failures return nonzero exit codes. - Validate all
authoritative edges, Area access relations, and unmapped edges for every
supported map. - Run OSM reload, geometry round-trip, RoutingGraph,
adapter, and route tests across the map matrix. - Produce a compact
automated regression report for each run.

Exit criteria: - Every supported map passes its declared validation
contract. - Unexpected topology is either rejected or explicitly
classified; it is never silently accepted. - Orchestrator exit status
accurately reflects validation failures. - Regression results are
reproducible from the saved configs and logs.

### Phase boundaries

-   Do not start Phase 3 until Phase 2 exit criteria are demonstrated.
-   Do not start Phase 4 until Phase 3 exit criteria are demonstrated.
-   Keep the Phase 1 release immutable throughout.
-   Any change to the scope or exit criteria must be recorded before
    implementation, not inferred after a test fails.

------------------------------------------------------------------------

## 14. Current handoff pointer

**Current status (updated 2026-12-17):** Phase 1–5 are complete within their documented scopes. Phase 6 identity-based exporter remediation has been implemented in an isolated prototype, validated on the M00–M08 exporter regression matrix, and exercised through a complete M00 end-to-end pipeline run. The Phase 6 release-candidate package has passed its checksum and artifact-integrity checks. The original `_20261208_03` baseline, Phase 1 release, Phase 3/4 evidence, and Phase 5 RCA release remain preserved.

**Latest technical state:** The identity-based exporter creates shared Lanelet2 Point identity only where authoritative Lanelet→Lanelet and Lanelet↔Area relations require it, instead of globally reusing points/linestrings by coordinate. The tested M00–M08 exports all report zero extra and zero missing Lanelet→Lanelet following edges, zero RoutingGraph validity errors, and geometry round-trip error below 1 µm. All nine exporter reports are PASS (10/10 checks each). The M00 end-to-end pipeline completed all 10 stages with final status PASS. See Section 19 for exact paths, hashes, and limits.

**Current project focus:** The automatic MetaDrive `pg_map_file` → Lanelet2 `.osm` conversion task is complete at prototype release-candidate level for the tested map matrix. The next workstream is AVP algorithm architecture and data-flow, reusing the existing MetaDrive ↔ ROS 2 bridge and Lanelet2 map. Production promotion of the Phase 6 prototype is a separate decision and has not occurred.

Continue in Vietnamese, one bounded step at a time. Treat user-provided terminal output as the evidence of execution; distinguish verified facts, design decisions, and hypotheses. Do not automatically begin the next task without the user's instruction.

------------------------------------------------------------------------

## 15. Phase 2 generalization and evidence completion --- 2026-12-16

### 15.1 Scope and approach

Phase 2 was completed in workspace:

`~/metadrive_lanelet2_pipeline_v2`

Run root:

`~/metadrive_phase2_runs`

The objective was to test and generalize the MetaDrive `pg_map_file` → Lanelet2 conversion pipeline across a controlled set of procedural map configurations. Work proceeded incrementally, preserving the Phase 1 release and the original `_20261208_03` baseline.

The Phase 2 work expanded beyond the initial high-level roadmap: it covered dynamic geometry extraction assumptions, lane classification, parking-pair/model construction, topology validation, OSM export checks, authoritative routing adapter, and BFS tests. Do not assume that the old roadmap's Phase 3 tasks are all still outstanding; use the verified results below as the current state.

### 15.2 Test matrix and primary evidence directories

Configuration files are in:

`~/metadrive_lanelet2_pipeline_v2/phase2_configs/`

| Test | Configuration / purpose | Primary run directory |
|---|---|---|
| M00 | Baseline `I → P` configuration | `M00_baseline_v2` |
| M01 | `one_side_vehicle_number=4` | `M01_parking_count_v2` |
| M02 | Parking radius changed to 5 | `M02_radius` |
| M03 | Parking length changed to 10 | `M03_length` |
| M04 | `lane_width=3.0` | `M04_lane_width` |
| M05 | `start_position=[10,-5]` | `M05_start_position` |
| M06 | Repeated parking blocks `I → P → P` | `M06_repeated_parking` |
| M07 | `exit_length=40` | `M07_exit_length` |
| M08 | Deterministic repeat of M00 in a fresh run | `M08_deterministic_repeat` |
| N01 | Invalid `lane_num=2`; expected MetaDrive rejection | `N01_invalid_lane_num` |
| N02 | Invalid FirstPGBlock socket index 1; expected rejection | `N02_invalid_socket` |

M00 and M01 legacy directories (`M00_baseline`, `M01_parking_count`) are historical/early runs, not the primary evidence runs.

### 15.3 Verified generalization results

**Geometry extraction**
- Removed the fixed 48-lane expectation; extraction now validates a non-empty lane set while retaining the existing sampling/extraction behavior.
- M00: 48 lanes; M01: 96; M02–M05 and M07: 48; M06 repeated-parking map: 92.
- M05 translation test with `start_position=[10,-5]` had maximum translation residual `7.944109290391274e-15`.
- M02 radius and M03 length configurations produced the expected changed parking geometry.
- M08 geometry JSON differs from M00 only in `metadata.generated_at_utc`.
- M07 proves the pipeline can process `exit_length=40`; no claim is made here that its geometry differs from M00 until a direct geometry comparison establishes that.

**Dynamic classification**
- Classifier no longer depends on the original hardcoded source lane IDs/counts; it derives configured parking-block prefixes and classifies source lane IDs dynamically.
- M00: MAIN_ROAD 8 / PARKING_SPACE_LANE 8 / ACCESS_CONNECTOR 32.
- M01: 8 / 16 / 72.
- M06: 12 / 16 / 64.
- M02–M05 and M07: 8 / 8 / 32.
- M00 lane-ID-to-role mapping matches the prior baseline.

**Lanelet2 model and parking Areas**
- Parking pairs are discovered dynamically from lane IDs ending in side indices `1` and `5`, grouped by parking prefix; both sides must exist.
- M00: 40 Lanelets + 4 Areas.
- M01: 80 Lanelets + 8 Areas.
- M06: 76 Lanelets + 8 Areas.
- M02–M05 and M07: 40 Lanelets + 4 Areas.
- Parking-pair geometry errors were 0 for the tested cases; the existing 0.02 m tolerance was preserved.
- The original distinction between physical parking Areas and drivable access Lanelets remains.

**Topology and authoritative manifest**
- Topology and authoritative-manifest validators now derive structural counts from input metadata rather than fixed baseline counts.
- M00/M02/M03/M04/M05/M07/M08: 38 Lanelet→Lanelet, 8 Lanelet→Area, 8 Area→Lanelet, 4 Areas, 0 unmapped.
- M01: 78 Lanelet→Lanelet, 16 Lanelet→Area, 16 Area→Lanelet, 8 Areas, 0 unmapped.
- M06: 74 Lanelet→Lanelet, 16 Lanelet→Area, 16 Area→Lanelet, 8 Areas, 0 unmapped.
- Each Area has exactly 2 incoming and 2 outgoing access relations.
- Authoritative topology validator: M00/M02/M03/M04/M05/M07/M08 = 17/17; M01/M06 = 25/25.

**OSM export**
- Exporter count checks are dynamic and derived from model/topology metadata.
- All tested OSM files reloaded successfully; RoutingGraph validity errors were 0; geometry round-trip maximum errors remained below 1 μm in the reported tests.
- The Stage 6 caveat in Section 15.4 remains unresolved and must not be hidden by the successful downstream adapter/BFS tests.

**Routing adapter and BFS**
- Adapter builds the Lanelet→Lanelet whitelist from authoritative topology and excludes raw geometric extras; missing authoritative transitions are treated as an error.
- M00/M02/M03/M04/M05/M07/M08: 40 Lanelets, 38 authoritative edges, raw graph 46, 8 extras excluded, 0 missing; adapter 7/7 PASS; BFS 6/6 PASS.
- M01: 80 Lanelets, 78 authoritative edges, raw graph 102, 24 extras excluded, 0 missing; adapter 7/7 PASS; BFS 6/6 PASS.
- M06: 76 Lanelets, 74 authoritative edges, raw graph 90, 16 extras excluded, 0 missing; adapter 7/7 PASS; BFS 6/6 PASS.
- All tested BFS graphs used only authoritative edges; excluded geometric edges were not accepted.

### 15.4 Phase 2 OSM exporter / RoutingGraph caveat (status subsequently addressed in Section 16)

The exporter Stage 6 still reports `REVIEW_REQUIRED` for the tested maps because the raw Lanelet2 RoutingGraph contains extra geometric `following()` transitions beyond the authoritative Lanelet→Lanelet edge set.

Examples:
- M00/M02/M03/M04/M05/M07/M08: expected 38, raw 46, matched 38, missing 0, extra 8.
- M01: expected 78, raw 102, matched 78, missing 0, extra 24.
- M06: expected 74, raw 90, matched 74, missing 0, extra 16.

The check `no_unexpected_following_edges` remains false when extras exist. The exporter reports `REVIEW_REQUIRED` but returns exit code 0, so the shell orchestrator continues. The adapter separately excludes the extra geometric transitions and validates the authoritative graph.

**Do not:**
- describe Stage 6 as fully PASS;
- relax or remove the zero-extra check just to make the status green;
- promote geometry-only candidates to authoritative topology without a separate justification and validation;
- infer that a valid RoutingGraph proves semantic correctness.

At the end of Phase 2, the intended contract and exit-status behavior had not yet been established. Phase 3 subsequently defined the contract and added duplicate-geometry correlation and orchestrator status handling; see Section 16. The underlying extra transitions still exist and the correlation does not prove the internal cause inside Lanelet2 RoutingGraph.

### 15.5 Negative tests and deterministic repeat

**M08 deterministic repeat**
- M08 config is byte-identical to M00.
- M08 OSM SHA256 is identical to the established baseline:
  `9e9d60aff1f4e5a40f8ac03b35c058c724f8f998223df6cbff866ea01fe13f57`
- M08 authoritative topology SHA256:
  `604f0904f53b52e47ff37da4f96d0676467921dd19a2570063cf9eab5ebc171d`
- Recursive JSON comparison found only expected volatile metadata/path differences between M00 and M08; authoritative topology and OSM were byte-identical.
- This establishes deterministic repeat for the tested M00 configuration, not a universal determinism proof for every map profile.

**Negative tests**
- N01 was rejected by MetaDrive with `AssertionError: Lane number of previous block must be 1 in each direction`.
- N02 was rejected with `ValueError: Socket of FirstPGBlock: index out of range 1`.
- Both exited with code 1 and produced no downstream conversion artifacts. These are expected rejection outcomes, not unexpected pipeline failures.

### 15.6 Reports and checksum evidence

Summary report:

`~/metadrive_lanelet2_pipeline_v2/PHASE2_TEST_SUMMARY.md`

Full inventory checksum manifest:

`~/metadrive_lanelet2_pipeline_v2/PHASE2_SHA256SUMS.txt`

Official release evidence checksum manifest:

`~/metadrive_lanelet2_pipeline_v2/PHASE2_RELEASE_SHA256SUMS.txt`

The official release manifest contains:
- 75 checksums for primary run evidence and logs across M00–M08 and N01–N02;
- 11 checksums for Phase 2 JSON configs;
- 1 checksum for `PHASE2_TEST_SUMMARY.md`;
- 3 comment/header lines;
- 90 total lines, of which 87 are checksum entries.

The release manifest verification reported every entry `OK`. It excludes the two legacy run directories. The full inventory manifest was also verified successfully and includes those legacy files.

### 15.7 Phase 2 exit assessment

**Phase 2 map generalization test matrix: completed.** The tested configurations demonstrate dynamic handling of varying lane counts, repeated parking blocks, parking dimensions, lane width, map translation, and the tested invalid MetaDrive configurations. Classification, model construction, authoritative topology, adapter, and BFS validations passed for the tested matrix.

This is not a claim of universal support for every possible `pg_map_file` block type or parameter combination. In particular:
- `ParkingLot` requires the previous block's positive lane count to be 1 in the tested MetaDrive implementation.
- `FirstPGBlock` accepts only socket index 0 in the tested configuration.
- The matrix covers the listed profiles only.
- Stage 6 remains `REVIEW_REQUIRED` because of extra raw geometric transitions.

### 15.8 Updated continuation instructions

1. Read Sections 11–17; Section 17 is the latest Phase 4 state and supersedes earlier next-step pointers where they conflict.
2. Keep `~/metadrive_lanelet2_pipeline_run_20261208_03` immutable.
3. Keep `~/metadrive_lanelet2_phase1_release_20261211` immutable.
4. Preserve the Phase 2 and Phase 3 summaries and checksum manifests; do not overwrite them without a reason.
5. Do not automatically resume implementation. Wait for the user's next instruction.
6. Work one bounded step at a time; ask for terminal output before assuming a step succeeded.
7. Do not claim support beyond the tested map matrix, and do not describe Stage 6 as PASS when extra edges remain.

------------------------------------------------------------------------

------------------------------------------------------------------------

## 16. Phase 3 validation contract, regression, and status handling --- 2026-12-16

### 16.1 Scope and workspace

Phase 3 was completed in the existing workspace:

`~/metadrive_lanelet2_pipeline_v2`

Phase 3 addressed the Stage 6 raw Lanelet2 RoutingGraph extra `following()` transitions and the mismatch between the exporter's validation status and the shell orchestrator's exit-status handling. The work did not redesign geometry extraction, classification, Lanelet2 model construction, authoritative topology, OSM geometry, routing-adapter whitelist behavior, or BFS.

Phase 3 work was organized as:
- P3-1: define the PASS / REVIEW_REQUIRED / FAIL validation contract.
- P3-2: audit duplicate geometry and correlate it with extra transitions.
- P3-3: record engineering decisions before implementation.
- P3-4: regression across M00-M08.
- P3-5: implement Stage 6 validation report and orchestrator status handling.

### 16.2 Agreed validation contract

**PASS** requires:
- Geometry round-trip within tolerance.
- Lanelet2 RoutingGraph validity errors = 0.
- Missing authoritative Lanelet→Lanelet edges = 0.
- Extra raw `following()` edges = 0.

**REVIEW_REQUIRED** applies when:
- Missing authoritative edges = 0.
- Extra edges > 0.
- Every extra edge is present in geometry-only candidates.
- Every extra edge is explained by confirmed duplicate geometry.

**FAIL** applies when any of the following occurs:
- An authoritative edge is missing.
- RoutingGraph validity errors > 0.
- Geometry round-trip exceeds tolerance.
- An extra edge is outside geometry-only candidates.
- An extra edge cannot be explained by duplicate geometry.

Duplicate geometry without extra edges is diagnostic only. The strict zero-extra-edge check remains in the report; it is not relaxed to force a PASS result.

### 16.3 Duplicate geometry audit and correlation

Duplicate Lanelet geometry was determined by comparing complete left and right boundaries, allowing:
- Forward or reverse point order.
- Direct or swapped left/right boundaries.
- Coordinate tolerance of `1e-6 m`.

Correlation checked both directions:
- Duplicate source Lanelets sharing the same `following()` target.
- Duplicate target Lanelets sharing the same `previous()` source.

Detailed audit on M00, M01 and M06:

| Map | Lanelets | Duplicate groups | Extra edges | Source matches | Target matches | Unexplained | Missing |
|---|---:|---:|---:|---:|---:|---:|---:|
| M00 | 40 | 8 | 8 | 4 | 4 | 0 | 0 |
| M01 | 80 | 20 | 24 | 12 | 12 | 0 | 0 |
| M06 | 76 | 16 | 16 | 8 | 8 | 0 | 0 |

The bidirectional correlation audit across M00-M08 found 96 extra edges in total; all 96 were explained by duplicate source or target geometry, with 0 unexplained and 0 missing authoritative edges.

This is a verified correlation, not proof of the internal implementation cause in Lanelet2 RoutingGraph. Do not merge or delete duplicate Lanelets based on this evidence alone.

### 16.4 Engineering decisions

The recorded decisions are in:

`~/metadrive_lanelet2_pipeline_v2/PHASE3_DECISION.md`

Decisions:
1. Do not merge or delete geometrically duplicate Lanelets.
2. Do not modify geometry extraction.
3. Do not modify authoritative topology.
4. Keep the exporter's strict zero-extra-edge validation.
5. Do not silently filter extra edges during OSM export.
6. Keep the routing adapter's authoritative-edge whitelist.
7. Classify maps with fully explained extra edges as REVIEW_REQUIRED.
8. Preserve the PASS and FAIL criteria in the validation contract.

### 16.5 Stage 6 exporter and orchestrator implementation

Two production files were modified:
- `export_metadrive_lanelet2_fine.py`
- `run_pipeline.sh`

The exporter now writes:

`metadrive_lanelet2_export_validation_fine.json`

The report includes status, individual checks, expected/actual/matched/missing/extra edge counts, geometry-only candidate correlation, duplicate group/member counts, duplicate-explained and unexplained extra counts, geometry round-trip error, and RoutingGraph validity errors.

Exporter exit behavior:
- PASS → exit code 0.
- REVIEW_REQUIRED → exit code 0.
- FAIL → nonzero exit code.

After Stage 6, the orchestrator requires the OSM and validation report, validates that report status is one of PASS / REVIEW_REQUIRED / FAIL, and then:
- PASS → continue, overall status remains PASS.
- REVIEW_REQUIRED → continue, overall status becomes REVIEW_REQUIRED.
- FAIL → stop.
- Invalid or unexpected status → stop.

The report is included in the expected pipeline artifact inventory.

### 16.6 M00-M08 Stage 6 regression

| Map | Lanelets | Areas | Expected edges | Actual following | Matched | Missing | Extra | Stage 6 status |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| M00 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M01 | 80 | 8 | 78 | 102 | 78 | 0 | 24 | REVIEW_REQUIRED |
| M02 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M03 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M04 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M05 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M06 | 76 | 8 | 74 | 90 | 74 | 0 | 16 | REVIEW_REQUIRED |
| M07 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |
| M08 | 40 | 4 | 38 | 46 | 38 | 0 | 8 | REVIEW_REQUIRED |

Across all nine maps:
- Missing authoritative edges = 0.
- RoutingGraph validity errors = 0.
- Geometry round-trip error < 1 mm.
- All 96 extra edges were duplicate-geometry-correlated.
- No unexplained extra edges were found.
- Every map remains REVIEW_REQUIRED because extra raw transitions exist and the strict zero-extra check remains false.

The M00, M08 and preserved baseline OSM files have the same SHA256:

`9e9d60aff1f4e5a40f8ac03b35c058c724f8f998223df6cbff866ea01fe13f57`

### 16.7 Full M00 orchestrator integration evidence

Full integration run:

`~/metadrive_phase3_runs/P3_5_orchestrator_M00_01`

Observed:
- All 10 pipeline stages completed.
- Stage 6 produced REVIEW_REQUIRED and the orchestrator continued.
- Stage 7 authoritative topology manifest generation completed.
- Stage 8 authoritative topology validation: 17/17 PASS.
- Stage 9 routing adapter validation: 7/7 PASS.
- Stage 10 BFS validation: 6/6 PASS.
- All expected artifacts and `pipeline.log` were present.

M00 Stage 6 report values:
- Lanelets: 40; Areas: 4.
- Expected edges: 38; actual following edges: 46.
- Matched: 38; missing: 0; extra: 8.
- Extra edges in geometry-only candidates: 8.
- Duplicate-explained extra edges: 8.
- Unexplained extra edges: 0.
- Extra edges outside geometry-only candidates: 0.
- Duplicate groups: 8; duplicate members: 16.
- Geometry points: 9,992.
- Maximum geometry error: `7.816957589411425e-07 m`.
- RoutingGraph validity errors: 0.
- `no_unexpected_following_edges` remains false; final status is REVIEW_REQUIRED.

Final orchestrator summary:
- All 10 stages returned exit code 0.
- Pipeline validation status: REVIEW_REQUIRED.
- All expected artifacts exist.

### 16.8 Status-handling harness and test limitation

The controlled status-handling harness passed all four cases:
- PASS → continue.
- REVIEW_REQUIRED → continue while retaining review status.
- FAIL → stop.
- Invalid status → stop.

This harness tested status parsing and branch behavior. It was not a full end-to-end pipeline run with a deliberately induced Stage 6 FAIL. Do not claim that such an induced-FAIL integration run has been completed.

### 16.9 Phase 3 source integrity and evidence package

Pre-patch backups were retained:
- `export_metadrive_lanelet2_fine.py.phase3_pre_validation_report`
- `run_pipeline.sh.phase3_pre_orchestrator_status`

Recorded SHA256 values:

| File | SHA256 |
|---|---|
| Exporter after P3-5 | `042278ed5ffdb00da841602c4eef0b77030726887aafb894233e3f5a0a3af1ff` |
| Exporter pre-patch backup | `cd3eb826ce74b6813f652359a73054f561b110fe47c9d065f4c89dee6dec73da` |
| Orchestrator after P3-5 | `cbad707ee4d017beba35b75a318955af10f7912778558fa9d58d886beea98c7d` |
| Orchestrator pre-patch backup | `bf67ff839dd32a31fbe0a2a8a8d70c7efa80d773714aaabd00fcddc443aab5e4` |

Phase 3 documents:
- `~/metadrive_lanelet2_pipeline_v2/PHASE3_DECISION.md`
- `~/metadrive_lanelet2_pipeline_v2/PHASE3_TEST_SUMMARY.md`
- `~/metadrive_lanelet2_pipeline_v2/PHASE3_RELEASE_SHA256SUMS.txt`

The Phase 3 release manifest contains 15 checksum entries: the decision document, test summary, two production sources, two pre-patch backups, and nine files from the full M00 integration run. All 15 checksum entries were verified OK.

The workspace is not a Git repository; source integrity is tracked with retained pre-patch backups and SHA256 hashes. The manifest records absolute `/home/duyhoang/...` paths for M00 integration evidence and is therefore tied to the current WSL path layout unless regenerated for relocation.

The M00 integration evidence directory contains nine files: geometry, classification, authoritative topology, candidate OSM, Stage 6 validation report, Lanelet2 model, topology candidates, topology report, and `pipeline.log`. Detailed per-map M00-M08 audit outputs were not all retained in that evidence directory; the summary records verified outcomes, but do not imply that every temporary audit log is part of the 15-entry manifest.

### 16.10 Phase 3 exit assessment and continuation

**Phase 3 implementation and planned regression checks are complete.** The validation contract is explicit, Stage 6 produces a machine-readable report, and orchestrator status handling distinguishes PASS / REVIEW_REQUIRED / FAIL. The strict zero-extra-edge condition and authoritative routing whitelist remain unchanged.

Important remaining caveats:
- The raw RoutingGraph extra transitions still exist; all tested maps remain REVIEW_REQUIRED.
- Duplicate-geometry correlation does not establish the internal Lanelet2 cause.
- A full end-to-end integration test deliberately inducing Stage 6 FAIL remains unperformed.
- Evidence for the full M00 integration run is checksummed; detailed M00-M08 audit artifacts are not all preserved in the M00 integration directory.

**Historical Phase 3 continuation instruction:** do not start another phase or modify source automatically. The latest continuation state is recorded in Section 17.

------------------------------------------------------------------------

## 17. Phase 4 independent OSM topology audit, integration regression, and release --- 2026-12-16

### 17.1 Scope and completion

Phase 4 was completed in workspace:

`~/metadrive_lanelet2_pipeline_v2`

Phase 4 extended the Phase 3 contract with independent post-reload auditing of Lanelet/Area identity and geometry, Lanelet-to-Lanelet RoutingGraph transitions, Lanelet-to-Area and Area-to-Lanelet endpoint access, adapter reference validation, and M00-M08 regression. It did not redesign geometry extraction, classification, model construction, authoritative topology, OSM geometry, or the adapter's authoritative-edge whitelist beyond the explicitly tested Area/Lanelet reference validation patch.

P4-0 through P4-6.5 completed. Final release integrity was verified on 2026-12-16:
- 52/52 Phase 4 checksum entries: OK.
- Phase 3 checksum manifest included and verified.
- Python syntax: PASS.
- `bash -n run_pipeline.sh`: PASS.
- Final result: `PHASE 4 RELEASE INTEGRITY` PASS.

### 17.2 Independent auditor and reports

New/updated audit and regression scripts:
- `audit_lanelet2_topology_fine.py`
- `regression_osm_audit_fine.py`
- `regression_geometry_roundtrip_fine.py`

The independent auditor reloads each OSM and checks object identity, Lanelet boundaries, Area outer rings, Lanelet-to-Lanelet RoutingGraph edges, and Area access endpoint contact. Area access is measured from the Lanelet centerline terminal point for Lanelet→Area and initial point for Area→Lanelet to the Area outer-boundary segments; tolerance is 1e-3 m. Duplicate Lanelet geometry comparison tolerance remains 1e-6 m.

All nine M00-M08 independent audit reports were created and regression-checked:

| Map | Lanelets | Areas | Expected L→L | Raw following | Extra | Unexplained | Area access |
|---|---:|---:|---:|---:|---:|---:|---|
| M00 | 40 | 4 | 38 | 46 | 8 | 0 | PASS |
| M01 | 80 | 8 | 78 | 102 | 24 | 0 | PASS |
| M02 | 40 | 4 | 38 | 46 | 8 | 0 | PASS |
| M03 | 40 | 4 | 38 | 46 | 8 | 0 | PASS |
| M04 | 40 | 4 | 38 | 46 | 8 | 0 | PASS |
| M05 | 40 | 4 | 38 | 46 | 8 | 0 | PASS |
| M06 | 76 | 8 | 74 | 90 | 16 | 0 | PASS |
| M07 | 40 | 4 | 38 | 46 | 8 | 0 | PASS |
| M08 | 40 | 4 | 38 | 46 | 8 | 0 | PASS |

Aggregate results:
- 9/9 independent auditor executions succeeded.
- 9/9 object identity and geometry audits passed.
- 9/9 Area access audits passed.
- 88 Lanelet→Area and 88 Area→Lanelet relations audited (176 directed Area-access relations total).
- 0 missing authoritative Lanelet→Lanelet edges.
- 0 RoutingGraph validity errors.
- 96 raw extra `following()` edges; all 96 correlated with duplicate geometry; 0 unexplained.
- Every map remains `REVIEW_REQUIRED` because the strict zero-extra-following-edge condition is not met.

The duplicate-geometry correlation is verified evidence of association, not proof of the internal cause inside Lanelet2 RoutingGraph. Do not merge/delete duplicate Lanelets or relax the strict zero-extra-edge check based on this correlation alone.

### 17.3 Geometry round-trip regression

The nine-map geometry regression passed 9/9:
- Maximum Lanelet coordinate error: `7.882299270382332e-07 m`.
- Maximum Area coordinate error: `7.36714668326e-07 m`.
- Maximum absolute Area difference: `7.56098313559e-06 m²`.
- Lanelet boundary points compared: 110,532.
- Normalized Area vertices compared: 14,488.
- Failures: 0.

The Area polygon validity implementation is a custom Python simple-ring check, not a GEOS/Shapely validity test.

### 17.4 Negative geometry tests and known exit-code limitation

Two temporary OSM copies were corrupted independently. The auditor correctly recorded `FAIL` for the Lanelet-boundary corruption and Area-boundary corruption; the original baseline OSM remained unchanged.

Known limitation: the independent auditor currently writes report status `FAIL` but returns process exit code 0 for these report-level failures. P4-3 verified report-level detection, not nonzero process-exit behavior. Do not claim this limitation was fixed in Phase 4.

### 17.5 Adapter and BFS integration

The adapter was patched to validate Area and Lanelet references in both `lanelet_to_area` and `area_to_lanelet` manifest relations against objects actually loaded from OSM. Four negative tests passed: unknown Area in either direction and unknown Lanelet in either direction were rejected.

After the patch, M00, M01, and M06 positive adapter/BFS tests passed. Full P4-5 M00-M08 regression also passed 9/9:
- Adapter status `ADAPTER_VALIDATED` on every map.
- BFS status `BFS_ROUTING_PASSED` on every map.
- Missing authoritative transitions: 0.
- Excluded geometric transitions incorrectly accepted: 0.
- Failed direct routes for authoritative edges: 0.
- Every Area had exactly two entries and two exits.

Additional routing coverage:
- Multi-hop shortest-path tests passed on M01 and M06.
- M00 unreachable ordered-pair test passed.
- These special multi-hop/unreachable tests were not performed on every M00-M08 map.
- P4-5 terminal output was observed interactively; a separate full-regression log file was not saved.

### 17.6 Key Phase 4 source change and backups

Production adapter modified:
- `lanelet2_routing_adapter_fine.py`
- Current SHA256: `ee20b694163f6aab42d42a6a7ed08aa4edb7f9b64cd723882a03b58edb7d91fc`
- Pre-patch backup: `lanelet2_routing_adapter_fine.py.phase4_pre_area_validation`
- Backup SHA256: `717ee8d924f7635c4adaff77d2dc12aed27647714cd4b40193f90c8bcdf132ea`

Other retained backups:
- `audit_lanelet2_topology_fine.py.phase4_pre_routing_audit` — `35896b4afae51e6a3bbfe9f4320d9f1a8f8ed723dc54df3e2158cbee2404ba4a`
- `audit_lanelet2_topology_fine.py.phase4_pre_area_access_audit` — `ce90fb1ff633ef080d164a90734df47543a4da6085694cd29811ce3c8ea0f2e4`
- `regression_osm_audit_fine.py.phase4_pre_schema_fix` — `338e09d51e0b4d47d10925564494542880da76bff3975d1bdc2ff5c3dccd27f7`

Phase 4 documentation:
- `PHASE4_TOPOLOGY_AUDIT_SPEC.md`
- `PHASE4_TEST_SUMMARY.md`
- `PHASE4_RELEASE_SHA256SUMS.txt`

Release manifest: 52 entries, all verified OK. It includes the Phase 3 documentation/manifest, Phase 4 spec and summary, current source/scripts, four backups, M00-M08 configs, and each map's OSM, authoritative topology, and independent Area-access audit report. The manifest itself is not self-hashed; its separately recorded SHA256 fingerprint is:

`325ba8cbcfcfc5a61064f114e3fc54d6d10c07a3c5ced76defcc2afbed8ed3aa`

### 17.7 Preserved decisions and limitations

1. Keep the strict zero-extra-following-edge validation condition.
2. Do not silently filter extra transitions in OSM export.
3. Keep geometry-only candidates out of authoritative topology.
4. Keep the adapter's authoritative-edge whitelist.
5. Do not merge/delete duplicate Lanelets based only on the observed correlation.
6. Keep Lanelet→Area and Area→Lanelet access separate from Lanelet→Lanelet RoutingGraph edges.
7. Do not claim universal support for all MetaDrive `pg_map_file` configurations; evidence covers M00-M08 and the documented negative tests.
8. The independent auditor's report-level FAIL currently does not propagate to a nonzero process exit code.
9. Multi-hop coverage was performed on M01/M06; unreachable-pair coverage on M00; the full M00-M08 run did not repeat those specialized tests.
10. The Phase 4 workspace is not a Git repository. Integrity is recorded through backups and SHA256 manifests. Some manifest paths are absolute and depend on the current WSL home-directory layout.

### 17.8 Phase 4 exit assessment

**Phase 4 is closed.** P4-0 through P4-6.5 passed within the declared engineering and regression scope. This does not mean the OSM exporter validation status is PASS. All M00-M08 maps remain `REVIEW_REQUIRED` under the unchanged Phase 3 contract. Phase 5 RCA findings and the current continuation state are recorded in Section 18.
------------------------------------------------------------------------

## 18. Phase 5 RCA completion and Phase 6 handoff --- 2026-12-17

### 18.1 Phase 5 scope and release status

Phase 5 was explicitly scoped as Root Cause Analysis only:
- Investigate H1 duplicate geometry first, then H2-H5.
- Use both M00-M08 real-map evidence and minimal OSM fixtures.
- Do not implement a production fix in Phase 5.
- Preserve directed-edge identity and distinguish observation from causality.
- Preserve the strict zero-extra-edge validation contract.

Phase 5 workspace:

`~/metadrive_lanelet2_phase5_rca`

Final release artifacts:
- `PHASE5_RCA_FINAL_REPORT.md`
- `PHASE5_RELEASE_SHA256SUMS.txt`

The final report was generated at 301 lines, 1,539 words and 10,997 bytes. The release manifest contains 79 checksum entries. Final verification reported all 79 entries `OK`, zero failures:

`[PASS] PHASE 5 RELEASE INTEGRITY VERIFIED`

Nested checksum audit before release reported 10 manifests verified, zero failed. The historical P5-3 original temporary OSM checksum manifest was explicitly skipped in that nested audit because the original `/tmp` fixture files had disappeared after a WSL temporary-storage reset. The P5-3 closure documents and P5-4 reconstructed fixtures were verified separately.

### 18.2 P5-1 real-map extra-edge inventory

Inventory directory:

`~/metadrive_lanelet2_phase5_rca/P5_1_edge_inventory`

Across M00-M08:
- Actual raw `following()` edges: 514.
- Authoritative Lanelet→Lanelet edges: 418.
- Matched authoritative edges: 418.
- Extra directed edges: 96.
- Missing authoritative edges: 0.
- RoutingGraph validity errors: 0 on all nine maps.
- All 96 extras had duplicate-partner replacement evidence and were associated with duplicate geometry.
- All 96 replacement transitions were authoritative directed edges.

The inventory preserves edge direction. Duplicate correlation is not, by itself, proof of the internal Lanelet2 cause.

### 18.3 H1 — Duplicate geometry

Verdict: **PARTIALLY SUPPORTED**.

Sub-verdicts:
- H1a: CONFIRMED WITHIN OBSERVED M00-M08 POPULATION — all 96 extra edges had at least one endpoint in a duplicate group.
- H1b: REJECTED WITHIN OBSERVED M00-M08 POPULATION — no extra edge connected two members of the same duplicate group.
- H1c: PARTIALLY SUPPORTED — fixtures F1/F4/F5 reproduced extra transitions with shared primitive identity; F2, with coincident geometry but distinct primitive identities, did not.
- H1d: NOT TESTED — no matched intervention changed only the duplicate condition on a real MetaDrive map.

The 96/96 real-map primitive inspection found shared duplicate LineString identities, ordered Point ID sequences and connection endpoint Point IDs. This is strong structural evidence, but real-map evidence remains observational. Duplicate geometry alone is not established as sufficient or as the sole cause.

Verdict artifact:

`P5_2_H1_verdict/P5_2_H1_VERDICT.md`

### 18.4 H2 — Boundary and endpoint identity

Verdict: **CONFIRMED WITHIN TESTED FIXTURE CONDITIONS**.

Real-map inspection found shared left and right connection endpoint Point IDs for all 96 extra edges. The controlled F6/F7 pair preserved tested physical geometry, attributes, LineString identities, source and target objects; only the duplicate Lanelet's two terminal Point references changed:
- F6: duplicate 203 did not follow 202.
- F7: duplicate 203 followed 202.
- Both graphs had zero validity errors.

This demonstrates that shared endpoint Point identity can enable the extra transition in the tested fixture. It does not prove this is the only cause of every real-map extra edge.

Verdict and evidence:
`P5_5_H2_endpoint_identity/H2_VERDICT.md`
`P5_5_H2_endpoint_identity/H2_SHA256SUMS.txt`

### 18.5 H3 — Direction and orientation

Verdict: **CONFIRMED WITHIN TESTED FIXTURE CONDITIONS**.

The matched F7/F8 experiment preserved physical geometry, primitive ID sets and attributes while reversing the duplicate Lanelet orientation:
- F7: duplicate 203 followed 202.
- F8: reversed duplicate 203 did not follow 202.
- Both graphs had zero validity errors.

This confirms an orientation effect within the tested fixture and Lanelet2 configuration. It does not establish that orientation alone explains all 96 real-map extras.

Verdict artifact:

`P5_5_H3_orientation/H3_VERDICT.md`

### 18.6 H4 — Lanelet attributes and traffic rules

Verdict: **PARTIALLY SUPPORTED**.

Controlled tests found:
- `one_way=yes` → `no`: extra transition remained.
- `participant:vehicle=yes` → `no`: duplicate Lanelet's vehicle transition disappeared.
- `subtype=road` → `crosswalk`: extra transition remained.
- `location=urban` → `rural`: extra transition remained.

For the same F7 OSM:
- `de/vehicle` allowed the tested Lanelets to pass and retained the extra transition.
- `de/pedestrian` and `de/bicycle` did not allow passage and produced no corresponding following transitions.

The attempted `us/vehicle` test was NOT TESTED because the installed Lanelet2 Locations enum exposed only Germany (`de`). Do not interpret this as a topology result.

Verdict artifact:

`P5_5_H4_attributes_rules/H4_VERDICT.md`

### 18.7 H5 — OSM representation and serialization

Verdict: **REJECTED WITHIN TESTED CONDITIONS** for the specific mechanisms tested; not a universal rejection of all possible OSM effects.

Tests covered:
- Lanelet2 OSM write/reload.
- The observed coordinate displacement.
- XML node/way/relation element ordering.
- XML tag ordering.
- Relation member ordering.
- XML whitespace/formatting.

The write/reload preserved tested Lanelet object IDs, attributes, LineString IDs, ordered Point IDs and graph topology. Raw XML comparison nevertheless found four of eight node coordinates changed, with maximum displacement approximately 0.0234306336 m. A matched F9/F10 coordinate-shift intervention did not change graph topology. XML ordering/tag/member/formatting interventions also did not change the tested graph.

Verdict and closure:
`P5_5_H5_closure/H5_VERDICT.md`
`P5_5_H5_closure/H5_TEST_MATRIX.md`
`P5_5_H5_closure/H5_CLOSURE_SHA256SUMS.txt`

### 18.8 Fixture provenance and recovery caveat

Original P5-3 fixture OSM files under `/tmp` disappeared after a WSL temporary-storage reset. Their original bytes were NOT recovered. P5-4 reconstructed F0-F5 from the recorded matrix and reproduced the behavioral patterns after serialization/reload, but the six reconstructed OSM files were not byte-identical to the originals.

Do not represent P5-4 reconstructed files as original P5-3 artifacts. Both closure records and the reconstructed fixture checksums were verified.

### 18.9 Overall RCA interpretation

The evidence supports multiple interacting factors:
1. Duplicate geometry is strongly correlated with the real-map extra-edge population.
2. Shared endpoint primitive identity can enable an extra transition in controlled fixture conditions.
3. Lanelet orientation can determine whether the tested shared-endpoint relationship produces that transition.
4. Participant permissions and traffic-rule evaluation can permit or suppress transitions in the tested fixture.
5. The tested coordinate shift and XML representation changes did not explain the extra transition.

The experiments do not establish one universal, necessary-and-sufficient cause for all 96 real-map extra edges. H2/H3 are causal within tested fixtures; H1 real-map evidence is observational; H4 is partial; H5 is limited to the specific interventions.

### 18.10 Decisions and non-goals carried forward

- Keep the strict zero-extra-following-edge validation condition.
- Do not silently filter extra transitions during OSM export.
- Keep geometry-only candidates out of authoritative topology.
- Keep the authoritative routing adapter whitelist.
- Do not merge/delete duplicate Lanelets based only on correlation.
- Keep Lanelet→Area and Area→Lanelet access distinct from Lanelet→Lanelet routing edges.
- Do not claim universal support for every MetaDrive `pg_map_file`; tested map population is M00-M08 plus documented negative tests.
- Do not modify the original `_20261208_03` baseline or Phase 1 release snapshot.
- Phase 5 made no production source change and implemented no fix.

### 18.11 Phase 5 exit assessment

**Phase 5 RCA is CLOSED.** Evidence, verdicts, limitations and release integrity are documented. The 79-entry release manifest was fully verified. The closure is an RCA completion, not a claim that the 96 extra edges have been eliminated or that M00-M08 now pass the strict zero-extra contract.

### 18.12 Historical Phase 6 proposal — superseded by Section 19

The project objective remains the reproducible automatic conversion:

`MetaDrive pg_map_file → geometry extraction → classification/model → authoritative topology → Lanelet2 OSM export → independent validation`

At the time this section was written, Phase 6 was proposed as RCA-driven remediation design beginning with P6-0 specification only. The subsequent approved prototype work and verified outcomes are recorded in Section 19; this subsection is retained as historical planning context.

P6-0 should define:
1. Candidate intervention layers: geometry extraction, primitive identity and endpoint construction, Lanelet orientation, OSM exporter, and validation/adapter boundaries.
2. Invariants: preserve authoritative directed topology, source IDs, Lanelet/Area semantics, geometry tolerances, Area access relations, and the strict zero-extra check.
3. A controlled experiment design that isolates one variable at a time and preserves matched controls.
4. Regression coverage for M00-M08, including OSM reload, geometry round-trip, RoutingGraph validity, authoritative-edge completeness, extra-edge classification, adapter and BFS.
5. Acceptance/rejection criteria and rollback/evidence requirements.
6. Explicit non-goals: no silent filtering, no unreviewed duplicate merge/delete, no promotion of geometry-only candidates, no weakening of validation to obtain PASS.

No remediation mechanism should be selected merely from correlation. The design must state which hypothesis it tests, why the intervention is justified, what must remain invariant, and what result would falsify it.

**Historical next action (superseded):** review and approve the P6-0 remediation design specification. This action was superseded by the Phase 6 work documented in Section 19.

### 18.13 Handoff operating protocol

- Continue in Vietnamese.
- Give one bounded step at a time and wait for terminal output.
- Before any source edit, name exact files, intended behavior, invariants and tests.
- Preserve baseline and release snapshots; use isolated run directories.
- Distinguish verified facts, design decisions and hypotheses.
- Do not invent paths, hashes, file contents or successful execution results.
- Treat the Phase 5 final report and 79-entry checksum manifest as the release authority for Phase 5.

------------------------------------------------------------------------

## 19. Phase 6 identity-based exporter remediation and release candidate --- 2026-12-17

### 19.1 Scope and implementation boundary

Phase 6 addressed the strict zero-extra-following-edge failure in the automatic MetaDrive `pg_map_file` → Lanelet2 OSM exporter.

The remediation was implemented only in an isolated prototype copy. The production workspace and original source snapshot were not modified.

- Remediation workspace: `~/metadrive_lanelet2_phase6_remediation`
- Original source backup: `~/metadrive_lanelet2_phase6_remediation/P6_1_0_source_backup/source_snapshot`
- Prototype: `~/metadrive_lanelet2_phase6_remediation/P6_1_1_prototype`
- Pre-patch exporter backup: `~/metadrive_lanelet2_phase6_remediation/P6_1_4D_pre_patch/export_metadrive_lanelet2_fine.py`
- Release candidate package: `~/metadrive_lanelet2_phase6_release_candidate_20261217`

The prototype differs from the original 18-file source snapshot in exactly one source file:
`export_metadrive_lanelet2_fine.py`.

Source integrity verified from user-provided terminal output:
- Original source snapshot: 18/18 checksums valid.
- Production workspace: 18/18 files unchanged against the source snapshot.
- Prototype: 17/18 files unchanged; exactly one intentional source change.
- Original production exporter SHA256:
  `042278ed5ffdb00da841602c4eef0b77030726887aafb894233e3f5a0a3af1ff`
- Prototype exporter SHA256:
  `42462de959d1c3e65f65e63c1b06ed835489267e147f0922df15ddeb17bc2bd4`

### 19.2 Remediation design

The prototype replaces global coordinate-based Point/LineString reuse with an authoritative endpoint identity model:

- A disjoint-set (union-find) structure represents required endpoint identity.
- Lanelet→Lanelet authoritative relations unify source-end and target-start endpoints on both boundaries.
- Lanelet→Area and Area→Lanelet authoritative relations unify the corresponding Lanelet endpoints with the matching Area polygon vertices.
- Each Lanelet boundary receives its own LineString; Point identity is shared only where the authoritative relation requires it.
- Area polygons are normalized clockwise and exported as closed rings.
- The exporter reloads the written OSM and validates source IDs, geometry round-trip, RoutingGraph validity, and exact authoritative following-edge correspondence.

The prototype does not filter edges after RoutingGraph construction, remove duplicate Lanelets, promote geometry-only candidates, or weaken the strict zero-extra check.

### 19.3 M00–M08 exporter regression

All nine saved Phase 2 fixture pairs (model and topology) were run through the prototype exporter in isolated output directories.

| Fixture | Lanelets | Areas | Expected L→L edges | Actual following edges | Extra | Missing | Export checks |
|---|---:|---:|---:|---:|---:|---:|---:|
| M00 | 40 | 4 | 38 | 38 | 0 | 0 | 10/10 PASS |
| M01 | 80 | 8 | 78 | 78 | 0 | 0 | 10/10 PASS |
| M02 | 40 | 4 | 38 | 38 | 0 | 0 | 10/10 PASS |
| M03 | 40 | 4 | 38 | 38 | 0 | 0 | 10/10 PASS |
| M04 | 40 | 4 | 38 | 38 | 0 | 0 | 10/10 PASS |
| M05 | 40 | 4 | 38 | 38 | 0 | 0 | 10/10 PASS |
| M06 | 76 | 8 | 74 | 74 | 0 | 0 | 10/10 PASS |
| M07 | 40 | 4 | 38 | 38 | 0 | 0 | 10/10 PASS |
| M08 | 40 | 4 | 38 | 38 | 0 | 0 | 10/10 PASS |

Across these nine exporter tests:
- 9/9 reports have `status=PASS`.
- 90/90 report checks are true.
- RoutingGraph validity errors: 0.
- Missing authoritative following edges: 0.
- Extra following edges: 0.
- Geometry round-trip maximum error: below 1 µm in every recorded test.
- M00 and M08 OSM files are byte-identical.

This is evidence for the tested M00–M08 matrix. It is not a proof of universal support for every possible MetaDrive `pg_map_file` configuration.

### 19.4 Independent Area validation

Independent post-reload Area audits verified:
- Area outer rings and expected point counts.
- Ring closure by shared first/last Point identity.
- Clockwise polygon orientation.
- Lanelet/Area endpoint Point identity for authoritative access relations.
- Exactly two incoming and two outgoing access relations per Area.
- OSM input hash unchanged by the audit.

Recorded audit results:
- M00 identity test: 31/31 PASS.
- M01: 55/55 PASS.
- M02: 31/31 PASS.
- M03: 29/29 PASS.
- M04: 29/29 PASS.
- M05: 29/29 PASS.
- M06: 55/55 PASS.
- M07: 29/29 PASS.
- M08: 29/29 PASS.

The M05, M07 and M08 audit scripts had a reused cosmetic heading that referred to another checkpoint; the tested output path and expected OSM hash corresponded to the actual fixture. The audit result counts and verified OSM hashes are retained as recorded evidence. Five scripts remained in `/tmp` at packaging time and were included in the release package; not every historical audit script was available for packaging.

### 19.5 Full end-to-end M00 pipeline

Full run directory:
`~/metadrive_lanelet2_phase6_remediation/P6_1_7_E2E_M00_01`

The prototype runner completed all 10 pipeline stages with exit code 0 and final:
`Pipeline validation status: PASS`.

Verified outcomes:
- Geometry extraction: 48 source lanes.
- Classification: 8 MAIN_ROAD, 8 PARKING_SPACE_LANE, 32 ACCESS_CONNECTOR.
- Model: 40 Lanelets and 4 Areas.
- Authoritative topology: 38 Lanelet→Lanelet, 8 Lanelet→Area, 8 Area→Lanelet, 0 unmapped.
- Exporter: 38 actual following edges, 38 expected, 0 extra, 0 missing, 0 RoutingGraph validity errors.
- Authoritative manifest validator: 17/17 PASS.
- Routing adapter: `ADAPTER_VALIDATED`, 0 excluded geometric transitions, 0 missing authoritative transitions.
- BFS: 40 nodes, 38 edges; all 38 authoritative edges directly routable; no invalid or incorrectly accepted transitions.

E2E M00 OSM:
`~/metadrive_lanelet2_phase6_remediation/P6_1_7_E2E_M00_01/metadrive_lanelet2_candidate_fine.osm`

E2E M00 OSM SHA256:
`2f71ff5f95ff553079a3af8890adc57573e0d9b83bc96be6e56dfb625affcc68`

E2E M00 validation report SHA256:
`ae5d472f513db569a4663f6733d9a6aa1d679f168002208e4506db52a1be38fd`

E2E M00 independent Area audit: 29/29 PASS. The audit confirmed four closed clockwise Area rings, Lanelet/Area endpoint Point identity, two incoming/two outgoing relations per Area, and unchanged OSM hash.

The E2E M00 OSM is byte-identical to the M08 deterministic-repeat OSM. The full 10-stage E2E run was performed on M00; M01–M08 were exporter regression tests, not separate full end-to-end runs.

### 19.6 Phase 6 release-candidate package and integrity

Release candidate:
`~/metadrive_lanelet2_phase6_release_candidate_20261217`

Package contents include the prototype source and patch, original source snapshot, pre-patch exporter backup, M00–M08 regression artifacts, M00 E2E artifacts and log, available Area audit scripts, and release report.

Verified package inventory:
- 94 files.
- Approximately 37 MB.
- `SHA256SUMS.txt`: 93 entries (the manifest does not hash itself).
- All 93 checksum entries verified `OK`.
- Critical artifacts present.
- Prototype exporter hash verified.
- E2E M00 OSM hash verified.
- All nine regression reports independently re-read and confirmed PASS, 10 checks each.

Package release report:
`PHASE6_RELEASE_REPORT.md`

Package manifest:
`SHA256SUMS.txt`

Final user-provided terminal result:
`[PASS] PHASE 6 RELEASE CANDIDATE INTEGRITY VERIFIED`

### 19.7 Phase 6 exit assessment and limits

**Phase 6 prototype remediation is CLOSED at Release Candidate status.** The automatic conversion pipeline is considered complete for the tested M00–M08 configuration matrix and the M00 full end-to-end run.

The following distinctions remain mandatory:
1. This is a verified prototype release candidate, not a production deployment.
2. Production source remains unchanged; no promotion or merge has occurred.
3. The results do not establish correctness for every possible MetaDrive `pg_map_file` configuration.
4. Full end-to-end execution was verified on M00; M00–M08 all received exporter-level regression testing.
5. Do not modify the original `_20261208_03` baseline or prior Phase 1–5 release snapshots.
6. Any production promotion must be separately approved, integrated in a controlled copy, and revalidated.

### 19.8 Next workstream — superseded by the DSU integration follow-up

The earlier plan to move directly to AVP algorithm architecture is temporarily deferred. A new map-conversion issue was found on NEW_MAP_02 after the initial prototype release-candidate work. The current active workstream and its verified state are recorded in Section 20. Do not begin AVP algorithm implementation until the user decides that the map-conversion integration work is complete or intentionally deferred.

### 19.9 Handoff operating protocol

- Continue in Vietnamese.
- Work one bounded step at a time and wait for terminal output when a command is needed.
- Read this handoff before proposing changes.
- Do not ask the user to repeat facts already recorded here.
- Distinguish verified facts, design decisions, and hypotheses.
- Do not modify production conversion source or promote the prototype without explicit approval.
- Do not reopen Phase 6 unless a new map/configuration or regression exposes a concrete issue.
- Do not automatically begin AVP implementation; first agree on the architecture/data-flow scope with the user.

------------------------------------------------------------------------

## 20. DSU point-identity builder integration sandbox — 2026-12-17

### 20.1 Why this follow-up was necessary

The earlier Phase 6 prototype release-candidate evidence did not close the NEW_MAP_02 case. The original NEW_MAP_02 conversion produced 76 Lanelet candidates and 8 Areas, but Lanelet2 RoutingGraph contained 16 extra `following()` edges beyond the 74 authoritative Lanelet→Lanelet edges. Stages 8–10 could validate the authoritative manifest/adapter/BFS while Stage 6 still remained `REVIEW_REQUIRED` because the raw RoutingGraph had those extra edges.

The decisive Lanelet2 behavior was confirmed from the installed Lanelet2 routing implementation: `geometry::follows(previous, next)` requires Point identity at both boundary endpoints:
- previous left-boundary last Point equals next left-boundary first Point;
- previous right-boundary last Point equals next right-boundary first Point.

Coordinate coincidence alone is not sufficient evidence of intended topology. Reusing Point IDs globally by rounded coordinates can therefore create unintended routing transitions. The remediation must encode identity from authoritative topology rather than merge every coincident coordinate.

### 20.2 DSU identity model and builder

Builder module:
`~/metadrive_lanelet2_phase6_remediation/DSU_BUILDER_EXPERIMENT/src/point_identity_builder.py`

Integrated sandbox copy:
`~/metadrive_lanelet2_phase6_remediation/PHASE6_DSU_INTEGRATION_SANDBOX/src/point_identity_builder.py`

Builder SHA256:
`b06c950e057a461cabd901eca54d5501a9f8d1ee5d50041888dd7dfa9da91332`

The pure-Python builder constructs deterministic Point identity components from model and authoritative topology:
- Lanelet→Lanelet: union both source end-boundary tokens with the corresponding target start-boundary tokens.
- Lanelet→Area and Area→Lanelet: union the Lanelet endpoint tokens with the unique matching Area polygon vertex.
- Area→Area: union only endpoints of explicitly detected reversed shared Area edges.
- Coincident geometry is not globally merged. Non-manifold, degenerate, same-direction duplicate, ambiguous, and self-overlapping Area edge conditions are rejected according to the builder's validation rules.
- Component coordinate consistency is checked against `IDENTITY_TOL = 1e-6 m`.
- Canonical identity selection and union behavior are deterministic.

Builder regression evidence:
- M00–M08 fixtures: 9/9 PASS.
- Determinism and reversed topology-order tests: PASS.
- Token coverage and identity integrity: PASS for all nine fixtures.
- Coordinate consistency: maximum within-component deviation recorded as `8.881784e-16 m`.
- Union-order independence: all nine output identity maps byte-identical under reversed input edge ordering.
- Paired-boundary topology signature test: 416/416 authoritative edges matched; 0 missing and 0 extra across M00–M08.
- Negative Area-edge tests: degenerate, same-direction, self-overlap and non-manifold rejection PASS. The ambiguous-reverse test encountered the higher-priority non-manifold rejection as expected for its constructed multi-owner case; no acceptance occurred.

NEW_MAP_02 builder output:
- 20,152 tokens; 19,296 identity components.
- 74 authoritative Lanelet→Lanelet edges.
- Two independent builds byte-identical, SHA256:
  `6af6cef7d878302b42a82ad62e697bc55ed7c2064ed697aa93f35e2e8bde62be`.

### 20.3 Integrated exporter candidate and sandbox boundary

Integration sandbox:
`~/metadrive_lanelet2_phase6_remediation/PHASE6_DSU_INTEGRATION_SANDBOX`

It contains a full copy of the production pipeline under `pipeline/`, the builder under `src/`, and isolated test outputs under `runs/`. The sandbox was initialized from the production pipeline; the five critical source/configuration files were checksum-verified against their original copies before integration edits.

Integrated exporter candidate:
`pipeline/export_metadrive_lanelet2_dsu_integration.py`

Candidate SHA256:
`f0c318496875746752cb8f8c205f0f8cc038554b1a4d888e0d32f7424f3861c1`

Sandbox orchestrator:
`pipeline/run_pipeline.sh`

Sandbox orchestrator SHA256 after patch:
`97030bbd42a9b7a677516300b00b7523a92ed9f5e307f168affa785aa5c15bfd`

The sandbox orchestrator has exactly two functional path changes: pre-flight exporter reference and Stage 6 exporter invocation now point to the DSU integration candidate. Its original backup is:
`pipeline/run_pipeline.pre_dsu_integration.sh`

Original orchestrator SHA256:
`cbad707ee4d017beba35b75a318955af10f7912778558fa9d58d886beea98c7d`

The integrated exporter builds the identity map from the current run's model/topology inputs (no static NEW_MAP_02 identity-map dependency), creates a unique LineString per Lanelet boundary, reuses Point3d objects only by DSU identity, preserves original Area vertex indices when normalizing polygon orientation, and verifies exact token consumption. Downstream OSM reload, geometry, RoutingGraph, edge-comparison and report checks remain in place.

The sandbox uses the same expected artifact filenames and report contract as the existing pipeline. Production workspace and Phase 6 release-candidate package remain unchanged. No promotion or merge has occurred.

### 20.4 Stage 6 exporter regression M00–M08

The integrated DSU exporter was run against all nine saved regression fixtures in isolated directories. Results:

| Fixture | Lanelets | Areas | DSU tokens | Unique Point identities | Expected L→L | Actual following | Missing | Extra | Result |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| M00 | 40 | 4 | 11,280 | 10,850 | 38 | 38 | 0 | 0 | PASS |
| M01 | 80 | 8 | 23,960 | 22,774 | 78 | 78 | 0 | 0 | PASS |
| M02 | 40 | 4 | 12,464 | 12,034 | 38 | 38 | 0 | 0 | PASS |
| M03 | 40 | 4 | 11,600 | 11,090 | 38 | 38 | 0 | 0 | PASS |
| M04 | 40 | 4 | 10,920 | 10,490 | 38 | 38 | 0 | 0 | PASS |
| M05 | 40 | 4 | 11,284 | 10,854 | 38 | 38 | 0 | 0 | PASS |
| M06 | 76 | 8 | 20,152 | 19,296 | 74 | 74 | 0 | 0 | PASS |
| M07 | 40 | 4 | 12,080 | 11,650 | 38 | 38 | 0 | 0 | PASS |
| M08 | 40 | 4 | 11,280 | 10,850 | 38 | 38 | 0 | 0 | PASS |

All nine exporter runs had zero RoutingGraph validity errors, zero missing authoritative edges, zero extra following edges, and all 10 exporter checks PASS. Aggregate authoritative Lanelet→Lanelet edges tested: 416.

### 20.5 Full end-to-end M00 integration run

Run directory:
`~/metadrive_lanelet2_phase6_remediation/PHASE6_DSU_INTEGRATION_SANDBOX/runs/M00_DSU_FULL_E2E_01`

All 10 pipeline stages returned exit code 0; final pipeline status `PASS`.

Key verified outcomes:
- Geometry: 48 source lanes.
- Model: 40 Lanelets, 4 Areas.
- Authoritative topology: 38 Lanelet→Lanelet, 8 Lanelet→Area, 8 Area→Lanelet, 0 unmapped.
- DSU token coverage: 11,280/11,280 consumed; 10,850 unique Point3d identities.
- RoutingGraph: 0 validity errors; expected 38, actual 38, missing 0, extra 0.
- Stage 8: 17/17 checks PASS.
- Stage 9: `ADAPTER_VALIDATED`, 0 excluded geometric transitions, 0 missing authoritative transitions.
- Stage 10: 40 nodes, 38 edges; all authoritative edges routable.
- Final: `All 10 stages returned exit code 0`; `Pipeline validation status: PASS`.

OSM SHA256:
`058683f29fd66559fd9220d9479fb88111e58447982994e8670471871eeb3f56`

Validation report SHA256:
`eb5bfc490b2c1e8c19087be162b44e6606a46f4b6fdc58b9fdfe4c73baa14bd3`

### 20.6 Full end-to-end NEW_MAP_02 integration run

Run directory:
`~/metadrive_lanelet2_phase6_remediation/PHASE6_DSU_INTEGRATION_SANDBOX/runs/NEW_MAP_02_DSU_FULL_E2E_01`

Evidence source: user-provided terminal output file `Kết quả chạy lệnh 10.txt` (43,006 bytes), read and reviewed on 2026-12-17.

All 10 pipeline stages returned exit code 0; final pipeline status `PASS`.

Key verified outcomes:
- Geometry extraction: 92 source lanes.
- Classification: 12 MAIN_ROAD, 16 PARKING_SPACE_LANE, 64 ACCESS_CONNECTOR.
- Model: 76 Lanelets, 8 Areas; 16 parking source lanes.
- Authoritative topology: 74 Lanelet→Lanelet, 16 Lanelet→Area, 16 Area→Lanelet, 0 unmapped.
- DSU token coverage: 20,152/20,152 consumed; 19,296 unique Point3d identities.
- OSM: 76 Lanelets, 8 Areas, 160 LineStrings, 19,296 Points; 3,107,098 bytes.
- Geometry round-trip: 17,576 boundary points compared; maximum error `7.801529474202983e-07 m`.
- RoutingGraph: 0 validity errors; expected 74, actual 74, matched 74, missing 0, extra 0.
- Stage 8: 25/25 checks PASS.
- Stage 9: `ADAPTER_VALIDATED`; 74 authoritative and 74 raw transitions; 0 excluded geometric transitions; 0 missing authoritative transitions; each of eight Areas has two incoming and two outgoing access relations.
- Stage 10: 76 nodes, 74 edges; all 74 authoritative edges directly routable; 0 invalid transitions and 0 failed direct routes.
- Final: `All 10 stages returned exit code 0`; `Pipeline validation status: PASS`; all expected artifacts exist.

The 16 extra raw following edges that caused the original NEW_MAP_02 Stage 6 `REVIEW_REQUIRED` result are absent in this DSU integration run. This is the first full-pipeline NEW_MAP_02 PASS recorded in this handoff.

The user-provided output file did not include SHA256 values for this E2E OSM/report. Do not invent them; calculate them from the run directory if they are needed later.

### 20.7 Current verified state and limitations

As of this update:
- Integrated DSU exporter Stage 6 regression: M00–M08, 9/9 PASS.
- Integrated DSU full E2E: M00 PASS and NEW_MAP_02 PASS.
- NEW_MAP_02's former 16 unexpected raw following edges are eliminated without filtering RoutingGraph edges or weakening the strict zero-extra check.
- Geometry round-trip remains below 1 mm.
- Authoritative topology, Area access, adapter and BFS checks pass in both full E2E runs.
- Production pipeline source is unchanged.
- Phase 6 release-candidate package is unchanged.
- The DSU integration sandbox is a validated candidate, not yet a production integration or a new release candidate.

The evidence covers M00–M08 at exporter level and M00/NEW_MAP_02 at full E2E level. It does not establish universal correctness for every possible MetaDrive `pg_map_file` configuration. M01 and M06 have exporter-level coverage but have not yet received full 10-stage E2E runs using this integrated sandbox candidate.

### 20.8 Forward plan — controlled, gated progression

Proceed in the following order. Each step is a separate checkpoint; inspect its output before moving to the next step.

1. **Extend full E2E coverage in the sandbox only.** Run full 10-stage E2E for M01 (larger parking-count case) and M06 (repeated parking-block case). Keep outputs in new, uniquely named directories. Do not rerun or overwrite M00/NEW_MAP_02 evidence.
2. **Audit the completed E2E artifacts.** Independently inspect Stage 6 reports, authoritative topology manifests, adapter/BFS reports, Area rings/access identity, OSM reload counts, and geometry round-trip. Compute and record OSM/report SHA256 values for M00, NEW_MAP_02, M01 and M06. Check deterministic repeatability where practical.
3. **Run targeted negative/failure-path checks.** Confirm malformed or inconsistent topology/geometry fails closed; confirm no Stage 6 `REVIEW_REQUIRED` is silently converted to PASS; preserve strict zero-extra and all existing validation checks. Do not weaken checks to obtain PASS.
4. **Prepare a production-integration proposal before editing production.** Specify exact files to add/change, import/package strategy for the builder, output/report compatibility, backup/rollback, expected diffs, and complete regression matrix. The integration must build identities from each run's model/topology; it must not depend on a static identity map or a path into the experiment directory.
5. **Wait for explicit user approval before production changes.** Until approval, keep all edits in the sandbox. Do not alter `~/metadrive_lanelet2_pipeline_v2`, the original `_20261208_03` baseline, Phase 1–5 release snapshots, or `~/metadrive_lanelet2_phase6_release_candidate_20261217`.
6. **After approval, integrate into a separate controlled copy first.** Preserve the original production source and create pre-change backups/checksums. Apply the approved minimal patch, then run M00–M08 Stage 6 regression plus full E2E M00, NEW_MAP_02, M01 and M06. Verify all expected artifacts and hashes before proposing release promotion.
7. **Promote only after a separate release decision.** Build a new versioned release candidate with source, test evidence, reports and checksum manifest. Do not overwrite the existing Phase 6 release-candidate package.
8. **Only after map-conversion integration is accepted, resume AVP algorithm architecture.** Define interfaces and data flow for parking-space goal representation, route planning over authoritative Lanelet topology, parking manoeuvre/path generation, trajectory representation, coordinate frames/state, and trajectory tracking/control. Do not assume those algorithms are already implemented.

### 20.9 Handoff operating protocol — current

- Continue in Vietnamese; use one bounded command/action per turn and wait for its output.
- Read the latest handoff state before proposing further work; do not ask the user to repeat recorded facts.
- Clearly label verified results, hypotheses and proposed actions.
- Use isolated sandbox directories for every new run; never overwrite completed evidence.
- Do not modify production source or any release package without explicit user approval.
- Do not claim universal map support based on the tested fixtures.
- Do not jump to AVP algorithm implementation while the user is still pursuing the controlled map-conversion integration.
- When a test output is supplied as a file, read the file before drawing conclusions.
- Maintain this document as a living handoff: update current state and forward plan in place; retain exact paths, hashes, counts and failure conditions that are needed for reproducibility; avoid appending raw terminal transcripts.



------------------------------------------------------------------------

## 21. Planning Foundation and direct-map planning workstream — 2026-12-22

### 21.1 Current status and scope (authoritative continuation pointer)

PP01.09 implementation is approved (100%). PP01 is 95% pending PP01.10 document approval and closure evidence. PP02 has not started. This document is the TH-R01–TH-R03 review candidate, not a claim that TH-R04 has passed. The active objective is planning-only AVP: start pose to parking slot with correct position and orientation, visualize the geometric path in RViz2, then support departure to a requested pickup pose. Forward parking first; reverse parking and unparking later. Transition to Autoware after the planning PoC, rather than continue MetaDrive integration. Use a directly authored Lanelet2 map; do not resume the MetaDrive-to-OSM conversion pipeline for this workstream. Preserve all historical maps, DSU sandbox, production pipeline and release snapshots. Static occupied bays and fixed obstacles only; dynamic obstacles and closed-loop control are outside the current scope.

The 476 historical prototype assertions and 1495 persistent passing cases are different evidence sets, not 1971 unique requirements. The persistent baseline is approved; do not rerun it merely to update documentation. No complete parking algorithm, live mission execution, or collision-free trajectory has yet been demonstrated by the new packages.

### 21.2 Workspace and architecture

Canonical repository: `~/Automated-Valet-Parking`, ROS workspace `ros2_ws`. ROS 2 Jazzy, Ubuntu 24.04.5 WSL2, Python 3.12.3 (`/usr/bin/python3`), colcon, Lanelet2, RViz2. NumPy 1.26.4, SciPy 1.11.4, PyYAML 6.0.1, pytest 7.4.4, Shapely 2.0.3 were observed. The old `~/ros2_ws` and `~/avp_ws` are not the canonical planning workspace. `~/autoware` is a reference checkout (2.0.0, commit `6f91fff359e8af37bd97dcb116f412c7e167ac05`), not proof of a complete working Autoware build.

- `ros2_ws/src/avp_planning_core`: ament_python, ROS-independent models, configuration and Protocol contracts. No ROS runtime, MetaDrive or Lanelet2 imports required for core import.
- `ros2_ws/src/avp_planning`: ament_python integration, YAML resources, ROS conversion adapters. Dependency direction integration → core only. Both version 0.1.0, Apache-2.0. No fake executable or node.
- Preserve `avp_bridge`, `avp_interfaces`, `avp_map_visualizer` and legacy `planning/` implementation. Six legacy planning tests are outside the 1495 baseline and were not rerun.
- Core depends on PyYAML; integration declares core, rclpy, geometry_msgs, nav_msgs, builtin_interfaces. No avp_interfaces dependency yet.

### 21.3 Coordinate and vehicle contracts

Map: local ENU, metres/radians, yaw counterclockwise from +x, normalized to [-pi, pi). `base_link` is rear axle centre on ground, +x forward, +y left, +z up. Heading is vehicle orientation even in reverse. Dynamic map→base_link binding is deferred to PP03; no implicit TF or odom. RViz fixed frame map. Vehicle body centre is not the rear axle.

Sample vehicle parameters: wheel radius 0.383 m, wheel width 0.235 m, wheelbase 2.79 m, tread 1.64 m, front/rear overhang 1.0/1.1 m, left/right overhang 0.128/0.128 m, height 2.5 m, maximum steering 0.70 rad, safety margin 0.10 m. Physical length 4.89 m, width 1.896 m; rear-axle footprint x=[-1.10,3.79], y=±0.948; body centre offset x=1.345 m. Collision footprint x=[-1.20,3.89], y=±1.048. Minimum turning radius approximately 3.312405 m; maximum curvature 0.301895 /m.

Kinematic bicycle: kappa=tan(delta)/L; theta'=theta+s*kappa. Straight: x'=x+s*cos(theta), y'=y+s*sin(theta). Curved: x'=x+(sin(theta')-sin(theta))/kappa, y'=y+(cos(theta)-cos(theta'))/kappa. Signed s positive forward, negative reverse; positive steering left. These are approved contracts, not implemented motion propagation. Parking goal rear axle = desired body centre minus rotated body-centre offset.

### 21.4 Map, mission, collision and validation contracts

Separate Lanelet2 OSM geometry/topology from scenario YAML (scenario_id, map_id, parked_vehicles with obstacle_id/parking_id/parking_mode, fixed_obstacles). Road Lanelets, parking/maneuver Areas, entrance LineStrings and approach IDs. Forward goal inward yaw; reverse goal inward yaw+pi. Full collision footprint must fit. Static parked vehicles use physical footprint; apply safety margin to ego only. Occupancy prototype: overlap area >1e-9 m² occupied, boundary-only free, invalid unknown; reject occupied/unknown target. Drivable region is road/maneuver/authorized bay only; boundary coverage allowed, obstacle contact fails. No implicit polygon repair. Continuous conservative collision checking remains PP05; adaptive endpoint-envelope subdivision was proposed, not selected as production implementation.

MotionPolicy FORWARD_ONLY default; FORWARD_REVERSE and REVERSE_ONLY defined. Parking mission requires target parking ID and mode; unparking requires source ID and target pose. PlanningRequest and VehicleStateSnapshot remain deferred to PP03. Actual signed longitudinal speed must not be inferred from commanded gear. Legacy MetaDrive speed is unsigned norm and its position reference point is not verified equivalent to rear axle. No ROS mission schema or vehicle/mission adapters yet.

Mandatory validation: STRUCTURE, START_POSE, CONTINUITY, KINEMATICS, CURVATURE, MOTION_POLICY, ROUTE_COMPLIANCE, COLLISION, DRIVABLE_REGION, GOAL_ACCURACY, PARKING_FOOTPRINT (N/A only for unparking). Complete PASS required for success. Goal tolerance 0.10 m and 2 degrees; start drift 0.05 m and 1 degree, absolute start speed <=0.01 m/s. Constant-curvature residual tolerance 1e-6, curvature tolerance 1e-9. Validation must eventually bind request, map/scenario/config, start, resolved mission, route, transition, path and segments; current structural models do not enforce full provenance.

Latest Request Wins: one worker and at most one pending request; cooperative cancellation, serialized manager, immutable terminal states. Shared deadline 15 s including queue, search budget 10 s, no budget reset on retry. Publication gate checks active request/generation, hashes, start validity, cancellation/deadline, FINAL_VALIDATION state, successful nonempty validated path. Stale result must not clear newer result. ResultValidity separate from terminal history. These lifecycle/publication contracts are not implemented yet. Evaluation target success rate >=95%, mandatory checks 100%, successful total planning P95 <=10 s; no posthoc exclusions. Metrics include success, collision, kinematics, parking accuracy, planning time, path length and gear shifts.

### 21.5 Implemented common models

| Module | Main implemented types and constraints |
|---|---|
| geometry | Point2D, Pose2D, Polygon2D; finite exact numeric inputs, canonical yaw and positive zero; polygon structural only |
| vehicle | VehicleParameters, VehicleState; derived footprint/curvature; signed speed consistent with movement direction |
| path | PathPoint, PlanningPath; outgoing direction/curvature, first distance zero, increasing distances, final stationary with zero curvature; empty allowed |
| route | GlobalRoute, ReferencePath; nonzero integer lanelet IDs, no assumed pose-to-ID correspondence |
| obstacles / map_context | StaticObstacle, ParkingArea, DrivableRegion, MapMetadata, MapContext; unique IDs and reference checks |
| mission / planning_request | MissionRequest, ResolvedMission, RequestContext; lowercase SHA256 identity; actual PlanningRequest deferred |
| transition | TransitionCandidate; lower priority score preferred |
| validation | ValidationCheck, PathValidationResult; unique check IDs, complete mission-specific validation |
| metrics / diagnostics | PlanningMetrics, ModuleDiagnostic, CandidateDiagnostic, PlanningDiagnostics |
| planning_result | PlanningResultContext, PathSegmentInfo, PlanningResult; success requires validated nonempty path, metrics and contiguous segments; failure no final path, nonblank reason |

Enums and error contracts: 14 unique IntEnums, 93 members, 51 planning error codes; scopes SEARCH_BRANCH, CANDIDATE, REQUEST. Structural result validation is not geometric certification; route membership, segment semantics, transition geometry and metric identity remain later work.

### 21.6 Configuration

Six YAML files under `avp_planning/config`: vehicle_params.yaml, planning_constraints.yaml, hybrid_astar.yaml, validation.yaml, mission_execution.yaml, evaluation.yaml. Core `config/loader.py` provides individual load functions and `load_planning_configuration(config_directory)`; `config/fingerprint.py` provides planning_config_sha256 and evaluation_config_sha256. Safe YAML with duplicate/non-string key, merge, missing/unknown field and enum validation. YAML 1.1 boolean interpretation and resource limits remain caveats. Canonical JSON schema 1, sorted compact keys, ASCII, no NaN, SHA256, enum names; evaluation independent of planning fingerprint.

Hybrid A*: xy resolution 0.25 m, yaw 5 degrees, primitive 0.50 m, 5 steering samples, 100000 iterations, 10 s timeout, RS heuristic/expansion enabled by configuration only. Validation collision step 0.05 m. Configuration fingerprints:
- Planning: `7ca6a6a5b3319a6f57c799d00b5bbd00d3701cbf05edb294f7bb8623eba94e1d`
- Evaluation: `0b475603b9d255462cb85f5cddfb65127e738bd086d15cffe2bc88566e31c1e2`

### 21.7 Module interfaces (14 Protocols, 24 methods)

| Protocol | Methods |
|---|---|
| PlanningBudget | remaining_time_sec, remaining_iterations, consume_iteration, is_cancelled, is_exhausted |
| VehicleKinematics | propagate, sample_motion |
| CollisionChecker | check_pose, check_motion, check_path |
| MapRepository | get_map_context, get_lanelet_map, get_routing_graph |
| MissionResolver | resolve |
| GlobalRoutePlanner | plan |
| TransitionPoseGenerator | generate |
| HybridAStarPlanner | plan |
| ReedsSheppPlanner | distance, connect |
| RoadPathPlanner | plan |
| ParkingPlanner | plan |
| PathIntegrator | merge |
| PathValidator | validate |
| PlanningPipeline | plan |

Intermediate results: CollisionResult, GlobalPlanningResult, SearchResult. SearchResult success nonempty path, failure/cancel/timeout no path; global partial results diagnostic only. Repository owns map/graph, same version; mutation prohibition is contractual. Path merge shares boundary pose once with outgoing motion, no implicit connector. Shared budget across search/candidates. Protocols are interfaces, not runtime enforcement or algorithm implementations; six request-dependent interfaces await concrete PlanningRequest. Reeds–Shepp admissibility and analytic termination remain PP07.

### 21.8 ROS adapters and visualization

`geometry_adapter.py`: yaw_to_quaternion, quaternion_to_yaw, pose_to_pose2d, pose2d_to_pose. Exact ROS types, finite quaternion, norm and planar tilt tolerances 1e-6, canonical yaw; finite z discarded on conversion to 2D, z=0 on output. No TF/reference-point transform.

`path_adapter.py`: planning_path_to_ros_path(path, frame_id, stamp) produces nav_msgs/Path with ordered poses, preserved heading/cusps, independent header stamps, nonblank frame, signed int32 seconds and nanoseconds in [0,1e9). Empty input yields empty Path, not a clear command. `planning_result_adapter.py`: planning_result_to_ros_path(result, stamp) returns None for failure; success requires nonempty validated final path. Validates stamp even on failure. Uses private stamp validator from path adapter (known coupling). No publishing permission, ROS nodes, fabricated timing/velocity, or trajectory tracking. Preserve existing /avp/map_markers and /avp/vehicle_marker; /map PP02, /vehicle/state and /mission/goal PP03, /planning/status PP03–08, /planning/trajectory PP08–10 final type undecided. Existing vehicle marker body-centre approximation needs rear-axle offset correction later.

### 21.9 Regression, build and evidence register

Approved persistent baseline 1495/1495 (zero failed/errors/skipped), 28 modules, 429 static test functions; core 1376 cases (24 modules,393 functions), integration 119 (4 modules,36 functions). Prior 1380 identities preserved and 115 adapter cases added (71 geometry,33 path,11 result). 93 protected package fingerprints. `docs/validation/planning_regression_matrix.md` maps functions/modules, not complete contract-level coverage. 476 prototype assertions preserved but identity reconciliation incomplete. Build: isolated colcon build of two packages succeeded (exit 0, 2.69 s); subsequent BV and FR reviews reported PASS, 49 installed modules and six YAML files verified. No regression rerun during traceability/build/final review.

Evidence root `~/avp_planning_evidence/`; paths below are relative to it unless stated. Digests are recorded from prior reviewed checkpoints, not freshly computed on WSL by this document update.

| Checkpoint / relative path | SHA256 |
|---|---|
| geometry_models_xxj3mecz/geometry_verified.json | 233b59d9b75c90ad368c7a0be3026cf7719b66fa7cdd3940f3781e6d3dc7d47c |
| common_models_integration_qnnqw_e_/common_models_integration.json | 352dd97430dcca938786743d734591cb8038ca61ec02f8985d3b87c60dfa997d |
| configuration_verified_du5i20fh/configuration_verified.json | 8e7e00dbb315e63f11af5c8d02e67568a00053a4673c92e41837ed134de2e2b8 |
| module_interfaces_verified_7ij0jq_0/module_interfaces_verified.json | a454e9c8377eeb86c086b3b94bfd88b46a3a9d2f19e531c702dca23097491ae9 |
| ros_adapters_verified_vnhidrhq/ros_adapters_verified.json | 87bf40f919bb01806cae8d530e864fa935b5ce33d3849e94a4edcc9b225d2aca |
| ros_adapters_verified_vnhidrhq/persistent_regression.xml | 7db76883bd317a48a51268213abcc25aa66bf9bf14a5d5ae277544221c500fd5 |
| persistent_traceability_i1w8p5ww/traceability_verified.json | 20bbf65c6f10699737fb424ec1d4a6168b7438e9cc96e468a6d79ec9412d82b1 |
| planning_build_verified_ssiy668n/planning_build_verified.json | 4add5a7b9cca9e1e4073f3dc5f29e1cef3a5d3a4cb50912530e237736de6395b |
| planning_implementation_review_ujaso18g/planning_implementation_verified.json | fe4e0c427c271a6b1088ec6605f687c3ad706e1835924de0b63e6258e8817b92 |
| repository: docs/validation/planning_regression_matrix.md | 659453577493d3fb8cc48579b860de40da9efee64e100e1d605d716ed762397e |

Keep original evidence status fields immutable even when later formal approval is granted. Do not overwrite evidence or create a replacement baseline. Source package directories and docs/validation were untracked at the last recorded source review; no commit is implied. Metadata backups: cf_metadata_a1zyrgth, ra_geometry_metadata_k3aj3yna, ra_path_metadata_5srxl95j. Build/install/log under planning_build_verified_ssiy668n. Consult actual checkpoint JSON for full fingerprints and build workaround details.

### 21.10 Reproduction guide (only when necessary)

Use a clean shell with ROS Jazzy sourced; avoid stale overlays and source PYTHONPATH for installed verification. Existing verified install can be inspected without rebuilding. For a future authorized build use fresh external directories, not the existing evidence directory:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/Automated-Valet-Parking
E=$(mktemp -d "$HOME/avp_planning_evidence/rebuild_XXXXXX")
colcon --log-base "$E/log" build \
  --base-paths ros2_ws/src/avp_planning_core ros2_ws/src/avp_planning \
  --packages-select avp_planning_core avp_planning \
  --build-base "$E/build" --install-base "$E/install"
```

This is a generic reproduction command, not a claim to reproduce the exact BV-I01 workaround; inspect the approved build evidence before execution. Check exit code, installed module paths under the new install, ament package shares, six YAML hashes and loaded configuration fingerprints. Do not install dependencies or modify global environment without approval. For an authorized source regression only, use source PYTHONPATH pointing to the two packages and `/usr/bin/python3 -B -m pytest --import-mode=importlib -p no:cacheprovider -q` with both package test directories and a new JUnit XML path. Do not use this source environment for installed verification.

### 21.11 Issue register and limitations

| Issue | Disposition / next action |
|---|---|
| CF-I01/02 | Dependency/config installation verified by BV; closure proposed in BV review and carried forward with approved implementation. |
| PC-I01 | Historical pytest-repeat unbuilt egg warning; non-blocking. |
| PC-I02 / BV-I01 | Source editable import / build-environment workaround history; BV-I01 open, workaround verified, non-blocking. Consult BV checkpoint for exact disposition and workaround before rebuilding. |
| CF-I03 / RA-I01 | Earlier verification logic / quaternion fixture corrected. |
| CG-I02 | Polygon geometry validation deferred PP02/05. |
| CG-I10 | Element truthiness leaf issue, open non-blocking. |
| CM-I01/02/04 | Gear semantics, request/snapshot and lifecycle details deferred PP03. |
| CM-I03 | Validation provenance and binding deferred PP04/08. |
| CM-I05 | OPEN – PARTIALLY TRACED, non-blocking; prototype identity reconciliation incomplete; tiny-angle test absolute tolerance may accept zero and equality cannot distinguish negative zero. Actual candidate code passed 84 diagnostic checks; assertion tightening proposed for PP05, not approved as a change. |
| RA-I02 | Vehicle/mission adapters and signed speed/reference point/frame/gear/mission schema/TF binding deferred PP03. |

No claim of full contract coverage, actual collision validation, production readiness or universal map correctness. The exact final issue-register wording should be checked against the FR checkpoint during TH-R04; no new issue closure is authorized by this document alone.

### 21.12 Roadmap and next action

| Milestone | Scope |
|---|---|
| PP01.10 | Review this document, approve, record closure evidence; no build/regression required |
| PP02 | Direct Lanelet2 map, parking/maneuver geometry, scenario and occupancy, routing/visualization |
| PP03 | Vehicle state, mission, request binding, TF and lifecycle |
| PP04 | Global route and reference path |
| PP05 | Vehicle kinematics and collision checking |
| PP06 | Hybrid A* |
| PP07 | Reeds–Shepp heuristic/analytic connection |
| PP08 | Forward parking integration and RViz2 |
| PP09 | Reverse parking and unparking |
| PP10 | Evaluation and Autoware preparation |

After TH-R04 approval, begin PP02 with direct map design and existing map inventory; do not assume a new map or its geometry is already approved. Preserve the existing maps and historical exporter. Prioritize actual algorithm/function development, not repetitive verification. Use targeted checks when errors or contract risks arise. Provide one focused executable batch at a time, review actual terminal output, distinguish proposal from verified result, and obtain approval before scope/architecture changes or production edits. Update handoff at meaningful milestones, avoiding duplicated history.

### 21.13 Document provenance and review boundary

This update preserves the entire original handoff byte-for-byte as an embedded historical section, with a new continuation pointer and Section 21. The source SHA256 is `ab6d3711b1a34c42d56d399af7b13dd052e9db2bd6a09dbe301e92183c93f37e`. The latest BV/FR digests are transcribed from prior reviewed conversation results; their JSON bytes are not attached to this update. No WSL filesystem access, source edits, build, regression, or closure evidence creation was performed in preparing this document. TH-R04 must record the approved document digest and reconcile any disputed checkpoint wording before PP01 is marked 100%.


---

## 22. Direct Lanelet2 Map Design & Implementation — PP02.01 / PP02.02

### 22.1 Current milestone status (2026-12-22)

This section supersedes the pending-status statements in Section 21, without changing historical evidence. PP01 was formally approved by the user and is closed (100%). PP02.01 design is approved. PP02.02 map creation has passed its technical acceptance and closure evidence checks; formal approval remains pending. PP02.03 is not yet authorized for implementation.

PP01 closure evidence: `~/avp_planning_evidence/planning_foundation_closure_edl0dk91/planning_foundation_closure.json`, SHA256 `ddb691e080824950cba7084457316f006caf7ac30c4af90d3d50a31fe703c53d`. Historical pending-approval fields remain immutable.

### 22.2 Map design reference

The approved design uses a direct Lanelet2 map, not a conversion of MetaDrive. The following is the design-level geometry; consult the approved design artifact and actual OSM for authoritative implementation details.

- Local Cartesian ENU, metres, radians, map frame; nominal extent x=0..34, y=0..20. Projection origin latitude/longitude/altitude 0/0/0.
- Twelve perpendicular bays, 3 x 6 m; north row P01–P06 x=8..26, y=14..20; south row P07–P12 x=8..26, y=0..6. Each successive bay advances 3 m in x.
- Main aisle y=6..14, eastbound centre y=8, westbound centre y=12. End maneuver regions x=0..8 and x=26..34.
- Ten directed road lanelets, split at x=0,8,14,20,26,34. Eastbound chain 101→102→103→104→105; westbound chain 205→204→203→202→201. No invented U-turn or opposite-direction routing edge.
- Parking Areas 1001–1012; entrance at y=14 (north) or y=6 (south), endpoints ordered by increasing x; inward heading +pi/2 or -pi/2 respectively. Maneuver Areas 2001–2003. Custom avp: semantics are PoC conventions, not a claim of native Autoware compatibility.
- Approach candidate IDs by bay pair: P01/P02/P07/P08: 101,102,202,203; P03/P04/P09/P10: 102,103,203,204; P05/P06/P11/P12: 103,104,204,205. Association is not proof of maneuver feasibility.
- Default rear-axle start (4,8,0), target P03, pickup (29,8,0). Goal rear-axle position derived from bay body centre minus rotated vehicle body-centre offset (1.345 m). Nominal P03 forward goal (15.5,15.655,pi/2). Goal derivation belongs to subsequent parking geometry/mission implementation, not hardcoded OSM poses.
- Mission drivable region: union of road and maneuver geometry and authorized target/source bay only; other bays excluded. Boundary coverage allowed; obstacle contact invalid. Static scenario separate from map.

### 22.3 Implementation and acceptance evidence

MG-R01 generator implementation and MG-R02 generation/loading completed. MG-R03.2 terminal output reports PASS. The three approved artifacts are `avp_parking_v1_design.md`, `generate_avp_parking_v1.py`, and `avp_parking_v1.osm`. Their snapshots matched 3/3. Use the closure JSON for exact repository paths, artifact hashes, earlier evidence references, acceptance criteria definitions and routing cases; these individual values were not supplied in the closure terminal excerpt used for this update.

| Closure check | Recorded result |
|---|---|
| Artifact snapshots | 3/3 MATCH |
| Acceptance criteria | 12/12 PASS |
| Protected package fingerprints | 93/93 reused |
| Persistent regression | 1495/1495 reused |
| Historical maps | 6/6 preserved |
| Routing cases | 7/7 reused |
| MG-I01 | RESOLVED |
| Functional checks rerun | NO |
| Existing evidence overwritten | NO |
| Formal approval at checkpoint | PENDING |

Evidence directory: `~/avp_planning_evidence/lanelet_map_verified_xj960ac0`.

Checkpoint: `lanelet_map_verified.json`.

SHA256: `bffb85a9778acb6b695862b7d58ac8baf0b366554c446c65e1a11d22f0e867e5`.

The terminal output is the source of these results; the checkpoint JSON and map artifact bytes were not attached to this document update. MG-I01 is recorded as resolved without inventing its root cause or fix. Reused checks are not newly executed tests. Do not replace this checkpoint or regenerate the approved map for routine handoff verification.

### 22.4 Reproduction and preservation

For read-only evidence inspection on the user's WSL machine:

```bash
E="$HOME/avp_planning_evidence/lanelet_map_verified_xj960ac0"
sha256sum "$E/lanelet_map_verified.json"
/usr/bin/python3 -m json.tool "$E/lanelet_map_verified.json"
```

Compare the digest with Section 22.3. Inspect the recorded generator invocation and artifact paths before any authorized reproduction. Use ROS Jazzy and the matching Lanelet2 projector/traffic rules; use a new output/evidence location if regeneration is authorized. Preserve the six historical maps, PP01 packages, regression baseline, and previous handoff versions. No WSL command was executed by the assistant for this document update.

### 22.5 Remaining PP02 work and next development step

| Milestone | Status / scope |
|---|---|
| PP02.01 | Approved map design |
| PP02.02 | Technical acceptance PASS; formal approval pending |
| PP02.03 | Parking geometry: extract Areas and entrances, validate geometry and associations, derive inward yaw and rear-axle goal; use existing ParkingArea/Polygon2D contracts |
| PP02.04 | Static obstacles and scenario loading/occupancy |
| PP02.05 | Concrete MapRepository and MapContext assembly |
| PP02.06 | RViz2 map visualization |
| PP02.07 | Integration and closure |

PP02.03 should begin only after PP02.02 formal approval. Inspect the existing model interfaces and approved map artifact before proposing the first implementation batch. Reuse PP01 contracts; do not change them or the approved map without explicit approval. Keep CG-I02 geometry validation and later PP05 collision responsibilities distinct. Prioritize actual functional implementation with focused checks, rather than repeating the closed regression/acceptance suite.

### 22.6 Limitations and document provenance

Map acceptance does not prove forward/reverse parking reachability, collision-free trajectories, kinematic feasibility, pickup reachability or Autoware integration. No new algorithm or architecture decision is authorized by this update. PP02.02 remains pending formal approval even after this document is prepared.

Source handoff SHA256: `558baacdb25797485eef2acef217fa4d57a8c61bb3394c012b476c3cb808e12d`. The complete source bytes are retained unchanged as the prefix of this new version. Section 22 is appended in English to match the existing technical handoff. Detailed map artifact hashes and exact MG-I01 correction must be recovered from the authoritative closure evidence when needed; they are not independently verified here. The updated document must be archived on WSL by the user before claiming repository-side handoff update completion.


---

## 23. Parking Geometry — PP02.03 (2026-12-22)

### 23.1 Latest continuation point and approval boundary

**Read Section 23 first for the current project state.** It supersedes obsolete continuation pointers, pending statuses and next-task descriptions in the preserved historical Sections 1–22 and document header.

PP01 Planning Foundation, PP02.01 Parking Map Design, and PP02.02 Lanelet2 Map Creation are formally approved and closed at 100%. MG-R03.3 archived the map-review handoff without overwriting PP01; the user subsequently approved MG-R03.4. MG-I01 is resolved. PP02.03 Parking Geometry is technically verified, with PG-R01–PG-R03 functional execution PASS, PG-R04.1 authorized dependency changes and dependency resolution PASS, and PG-R04.2 persistent testing and evidence checkpoint PASS. This version is the PG-R04.3 handoff review candidate, not an already archived or formally approved milestone. PG-R04.4 remains pending user approval. The next implementation milestone after closure is PP02.04 Static Obstacles & Scenario.

Continue prioritizing functional algorithm development. Reuse verified evidence rather than repeating accepted checks. Perform focused checks for new functionality and unexpected failures; never fabricate results, bypass failed tests, or change approved contracts without approval. The direct Lanelet2 map remains the active map; the historical MetaDrive conversion and prototype work remain preserved, not the current planning architecture.

### 23.2 Approved map context carried forward

Official artifact: `simulation/maps/avp_parking_v1/avp_parking_v1.osm`, 28,988 bytes; map ID avp_parking_v1, version 1.0.0, Local Cartesian, nominal 34 × 20 m, two opposing rows of six perpendicular 3 × 6 m bays and an 8 m aisle. The loaded map contains 54 points, 75 LineStrings, ten road lanelets, twelve parking Areas and three maneuver Areas. The accepted projection round-trip had a maximum point error of 7.253449694704853e-07 m against a 0.001 m tolerance. Seven directed routing cases passed, with no unexpected lane-change links. The approved topology and approach associations are specified in Section 22.2; these are not reachability guarantees for the parking maneuver.

| Approved artifact (repository-relative) | SHA256 |
|---|---|
| docs/design/avp_parking_v1_design.md | 9d22aeb53a9c7e14dc229d863f0c8f216d646123a8db66b8f37dc12c25a2937d |
| scripts/map_generation/generate_avp_parking_v1.py | e8d2159037cb05299eb6b85f3aeb73a1eb2c0b8db3be635fabc5350537c44b60 |
| simulation/maps/avp_parking_v1/avp_parking_v1.osm | 0c4136f70b76b74298aa9ff99ece7c126b84361da3982c55d39ab3652497f567 |

MG-I01 arose in the smoke-check script because Lanelet2 AttributeMap did not expose dict.get; membership and indexed access corrected the check without modifying the generator. MG-R02 subsequently passed OSM load-back, geometry and RoutingGraph verification. MG-C12 passed for the six Git-tracked historical OSM files, compared against HEAD e221ddcbaca14aff157cc935de60929fa331012b; the new map was added separately. No map generation, geometry or routing check was rerun for the PG-R04.2 checkpoint.

### 23.3 Implemented parking geometry contracts (PG-R01)

New modules are under `ros2_ws/src/avp_planning_core/avp_planning_core/`; the existing common models and module-interface architecture remain in use.

- `map/parking_geometry.py`: `compute_parking_center(boundary)` returns the geometric centre as Point2D; `compute_parking_inward_yaw(boundary, entrance)` derives the inward heading from the entrance edge and interior. Accepted parking geometry is a valid nondegenerate rectangle (four distinct vertices, optional explicit ring closure, no holes), not an arbitrary polygon. Rectangle/entrance validation uses geometric checks and tolerances; malformed input is rejected rather than repaired silently. The orientation uses a normal to the entrance directed toward the centre; canonical yaw follows Pose2D. Input entrance ordering does not determine the inward heading.
- `map/parking_area_extractor.py`: `extract_parking_area(area)` and `extract_parking_areas(lanelet_map)` convert actual Lanelet2 parking Areas to the existing ParkingArea contract. Read the connected closed boundary and entrance geometry from the map, retain the parking identifier, native Area ID and approach lanelet associations. Require unique parking IDs, consistent entrance tags, a valid two-point entrance, valid approach associations and referenced lanelets. Non-parking Areas are not interpreted as parking bays. Lanelet2-specific typing is deferred where appropriate; the extractor does not import an unrelated ROS node or generate placeholders.

Recorded PG-R01 result: 12/12 parking Areas extracted (P01–P12, IDs 1001–1012), entrance order independence 12/12, P03 reference geometry PASS. North row centres x=9.5,12.5,15.5,18.5,21.5,24.5 with y approximately 17 and inward yaw +90 degrees; south row uses the same x values, y approximately 3 and inward yaw −90 degrees. Small projection round-trip variations are retained, not snapped to nominal coordinates. For P03 the extracted centre is (15.500000107062474, 17.000000431494424), inward yaw 1.5707963268002672 rad, and approach IDs (102,103,203,204). No global geometry-validity or occupancy claim is implied by the rectangle-specific extractor.

### 23.4 Rear-axle goal pose (PG-R02)

`map/parking_goal.py` implements `compute_parking_goal_pose(parking_area, vehicle_params, parking_mode)` using the existing ParkingArea, VehicleParameters, ParkingMode and Pose2D contracts. Pose represents the rear axle, not the vehicle body centre. Use the centre C of the extracted rectangle, body-centre offset d=(dx,dy) in vehicle coordinates, and the desired heading theta. Forward parking uses inward yaw; reverse parking uses inward yaw + pi, normalized by Pose2D. The rear-axle goal is C − R(theta)d:

- x_goal = Cx − dx*cos(theta) + dy*sin(theta)
- y_goal = Cy − dx*sin(theta) − dy*cos(theta)

The algorithm uses both body offset components, not a hardcoded bay or fixed vehicle dimension. Default vehicle values remain as approved in PP01: physical length 4.89 m, width 1.896 m, body-centre offset (1.345,0) m, safety margin 0.10 m.

| Reference | Mode | Nominal rear-axle goal (x, y, yaw) |
|---|---|---|
| P03 | FORWARD | (15.5, 15.655, +pi/2) |
| P03 | REVERSE | (15.5, 18.345, −pi/2) |
| P09 | FORWARD | (15.5, 4.345, −pi/2) |
| P09 | REVERSE | (15.5, 1.655, +pi/2) |

Recorded PG-R02 result: 24/24 goal poses, 24/24 body-centre reconstructions, 12/12 paired forward/reverse headings and 4/4 reference poses. Maximum centre-reconstruction error 4.440892098500626e-16 m. Valid geometry and consistent inward yaw are input preconditions. A goal pose alone does not establish footprint containment, target vacancy or trajectory feasibility.

### 23.5 Vehicle footprint and parking containment (PG-R03)

`kinematics/vehicle_footprint.py` provides `compute_vehicle_footprint(pose, vehicle_params, include_safety_margin=...)` (use the actual keyword interface). Construct a rectangular footprint in rear-axle coordinates from length, width and body-centre offsets; expand by safety margin on every side when requested; rotate by pose yaw and translate to the rear-axle position. Return Polygon2D in the map frame. Reuse this geometry in later collision checking rather than duplicating vehicle dimensions.

| Envelope | Length × width (m) | Local x range (m) | Local y range (m) |
|---|---|---|---|
| Physical | 4.89 × 1.896 | −1.10 to 3.79 | −0.948 to 0.948 |
| With safety margin | 5.09 × 2.096 | −1.20 to 3.89 | −1.048 to 1.048 |

`map/parking_footprint.py` provides `validate_parking_footprint(parking_area, pose, vehicle_params)`. Test whether the complete safety footprint is covered by the validated parking rectangle (including its boundary); use Shapely geometry, not only the vehicle centre or a bounding-box approximation. Exact boundary contact with a parking-area boundary is allowed for containment. This is distinct from contact with a static obstacle, which must be handled under the collision contract. Invalid geometry is not repaired implicitly.

Recorded execution:
- local physical/safety bounds PASS;
- 24/24 forward/reverse goal footprint containment PASS;
- four invalid cases rejected: lateral and longitudinal displacement, perpendicular vehicle orientation and pose completely outside the bay;
- exact boundary contact accepted in the controlled fixture;
- minimum observed goal clearance 0.45199952557948875 m.

The above establishes stationary geometric fit for the tested map and configuration, not moving collision freedom. No occupancy, motion collision, drivable-region union or swept-footprint validation was executed.

### 23.6 Dependency resolution and authorized metadata updates (PG-R04.1)

ROS 2 Jazzy / system Python 3.12.3 environment. Shapely 2.0.3 imported from /usr/lib/python3/dist-packages/shapely; Lanelet2 imported from /opt/ros/jazzy/lib/python3.12/site-packages/lanelet2. Rosdep resolved python3-shapely, and lanelet2_python was already available under the approved ROS underlay. The user approved two metadata updates with backups; dependencies were not installed again. The original PP01 source/evidence records were not overwritten.

Within `ros2_ws/src/avp_planning_core/`, package.xml now includes exec dependencies python3-yaml, python3-shapely and lanelet2_python; setup.py lists setuptools, PyYAML and Shapely in install_requires. Lanelet2 remains the ROS-distributed dependency (not an invented PyPI installation). The updated dependency check reported all system dependencies satisfied, retaining the prior approved ament_python rosdep workaround (BV-I01). Core remains separate from ROS messaging, rclpy and MetaDrive; the map functionality now has an explicit Lanelet2 dependency. No architecture inversion is introduced.

| Metadata file | Approved pre-change SHA256 | Approved post-change SHA256 |
|---|---|---|
| package.xml | df425d1b0d748e9aeec45ac9ff071858a808ccc03bd56e3c109e7a0b7896b6c9 | 6c2086c2a723541418f693478c46e5197ee9c4e806d374c38f48764d165b18b1 |
| setup.py | 72a32cdb2740c063ff651c46e429df1872d331ce34d4216cc6f8654d15b1fdb4 | 38e18f192fb0eaae3cb216874c6a943d14205a0ec7fe46cde084a71f5d7e94e6 |

Metadata checkpoint and both before/after snapshots are preserved (Section 23.8). PG-R04.1 did not modify algorithm modules or run a package rebuild. The earlier installed-package evidence predates these additions; a future scoped integration build must verify the new source and dependencies when needed. Do not interpret the PP01 build as proof of the newly installed PP02.03 modules.

### 23.7 Algorithm and persistent-test artifact register (PG-R04.2)

All digests below matched the reviewed PG-R04.2 evidence-checkpoint output. Paths are relative to `ros2_ws/src/avp_planning_core/`.

| New algorithm artifact | SHA256 |
|---|---|
| avp_planning_core/map/parking_geometry.py | e4afd7e48222900ef3c15b7d4ac0617c3ef75d63c2dd3757266017b0a0543449 |
| avp_planning_core/map/parking_area_extractor.py | e001d5002214508575eeca2e24f65a2765b2ce6b10a8d6f54709f87199c82cdb |
| avp_planning_core/map/parking_goal.py | b6274bbadb05e4bf2edfcb4509cf4c2308a5e6453db6708727a50232621e52da |
| avp_planning_core/kinematics/vehicle_footprint.py | dc05f7bc9194c47dcc4e02f820f5ab260b38006b68b22d51bf82c26609d618fa |
| avp_planning_core/map/parking_footprint.py | 10b0ee2f51f68892fcdc8615dd6b6c80000c3ad920d2e314fe6d841bb99dcc12 |

| New persistent test artifact | SHA256 |
|---|---|
| test/unit/test_parking_geometry.py | fdc5564dde088d72659f37995d7813f7fd15c05009ea35376b8cd0ac9f642656 |
| test/unit/test_parking_area_extractor.py | 4e26f91eb19baaa83d4bc77d0c2a8a2ee7664be235c91d32b34c74cc0f7e7bbe |
| test/unit/test_parking_goal.py | a7d5d1afa7ae4137b187f37167bbffc354703b1a394cb09a68247728a3f85e5d |
| test/unit/test_vehicle_footprint.py | 8084cee22c4bc82f1e35480fc518a22ef818ff1ea539c30d0439c321e56d95dd |
| test/unit/test_parking_footprint.py | db55fd6ccb9cd2ca6534f5a9e33c2391269ff102c5c0f8b2f1bef700b9449f23 |

The five new persistent modules ran once: 93 passed in 0.24 s, pytest exit code 0, log-capture exit code 0. Checkpoint review confirmed 93/93 unique test identities, zero failures/errors/skips, 5/5 algorithm hashes, 5/5 test hashes, 2/2 authorized metadata changes and 2/2 historical checkpoint references.

| Evidence inventory | Result |
|---|---|
| PP01 approved persistent baseline | 1495/1495 PASS (historical, reused) |
| PP02.03 new targeted persistent tests | 93/93 PASS (executed separately) |
| Expected cumulative persistent inventory | 1588 cases across 33 test modules |
| Unified 1588-case regression | NOT EXECUTED |
| New full combined regression baseline | NOT CREATED |
| Existing prototype tests | 476 historical tests preserved; traceability limitations remain |

The cumulative count is arithmetic over separate verified inventories, not a new execution claim. The 93 PP01 package fingerprints are historical; at least the two metadata fingerprints have authorized new values. The PG-R04.2 review did not rerun the full PP01 fingerprint inventory or replace the PP01 baseline. Keep the previous regression matrix intact; extend traceability in a later appropriate update based on actual coverage, not inferred contract identity.

### 23.8 Evidence register and preservation

Evidence paths below are relative to `/home/duyhoang/avp_planning_evidence/` on WSL unless specified otherwise.

| Evidence | SHA256 |
|---|---|
| planning_foundation_closure_edl0dk91/planning_foundation_closure.json | ddb691e080824950cba7084457316f006caf7ac30c4af90d3d50a31fe703c53d |
| lanelet_map_verified_xj960ac0/lanelet_map_verified.json | bffb85a9778acb6b695862b7d58ac8baf0b366554c446c65e1a11d22f0e867e5 |
| parking_geometry_metadata_7gj265xc/metadata_update.json | e76ac1323ba786b30e21c32f895606fc77b1e309cf281e3450ba99918c75bef5 |
| parking_geometry_tests_myvU92Li/parking_geometry_tests.xml | 344cf181f0a612e02fa2cdd9e0a57afcddea1e7b2e9bb1d7ef25d6f29e0243ba |
| parking_geometry_tests_myvU92Li/pytest_output.log | 64d3d2127fc7c522368804e19861b9387a7458c43a46be1dfe2ee2c4c685e074 |
| parking_geometry_verified_0bly6s0x/parking_geometry_verified.json | 5b682a7cbe36aefd82fa85d63687b6f7203e8d4ab8a4f58aa20cc2e48464f6fb |

The final PG-R04.2 checkpoint is the authoritative machine-readable review reference. Its pending formal approval and handoff-update states describe the original checkpoint and must remain unchanged. Formal disposition is recorded in the subsequent approval, not by rewriting the original checkpoint. Preserve preceding artifacts, evidence directories, map snapshots, PP01 regression XML and both earlier handoff versions. No archived proof of combined regression or updated build is asserted. No previous evidence was overwritten in the reported PG-R04.2 work.

### 23.9 Issues, boundaries and deferred implementation

- MG-I01: RESOLVED and formally closed during map creation.
- PG-I01: dependency resolution and metadata integration passed at PG-R04.1; record the source-level resolution in the formal closure. Fresh installed-package verification remains deferred.
- PG-I02: private geometry-helper coupling (`_parking_polygon` used by parking_footprint) is a non-blocking review item for PP05; no refactor is authorized by this handoff alone.
- PG-I03: manually constructed ParkingArea inputs must satisfy the validated boundary/entrance/inward-yaw consistency precondition for goal calculation. The map extractor provides that consistency for the supported map; do not claim blanket validation of arbitrary constructed objects.
- CG-I02: rectangular parking geometry is addressed in the tested scope, but general polygon validity, holes, region unions and collision-related geometry remain open/deferred within PP02/PP05.
- Preserve the existing issue/deferred register in Sections 21–22 and the PP01 closure, including CM-I05 partial traceability, BV-I01 workaround, RA-I02 and PP03 request/state/mission binding. Do not close unrelated issues.

No dynamic obstacles, geometric occupancy, concrete MapRepository, route planner, motion propagation, Hybrid A*, Reeds–Shepp, mission lifecycle, path integrator, path publication or RViz2 execution was implemented or verified by PP02.03. The results are PoC geometry evidence, not real-world parking safety or production readiness. Forward parking remains the first end-to-end algorithm target; reverse parking and unparking remain later milestones.

### 23.10 Roadmap and next development step

| Milestone | Latest disposition |
|---|---|
| PP01 | COMPLETED & APPROVED (100%) |
| PP02.01 | COMPLETED & APPROVED (100%) |
| PP02.02 | COMPLETED & APPROVED (100%) |
| PP02.03 | Technical implementation and targeted testing PASS; PG-R04.3 handoff review/archival and PG-R04.4 formal approval pending |
| PP02.04 | Static Obstacles & Scenario — next |
| PP02.05 | Concrete MapRepository and MapContext assembly |
| PP02.06 | RViz2 map visualization |
| PP02.07 | Integration and closure |
| PP03–PP10 | Existing roadmap in Section 21 and PP01 closure remains authoritative |

After formal PP02.03 closure, inspect the actual obstacle, occupancy, MapContext, configuration and scenario contracts before authoring PP02.04. Use the official map and extracted ParkingArea records. Proposed implementation focus for the next review (not an already approved new schema):

1. Establish a separate static-scenario artifact, tied to the approved map identity/version and configuration as required by existing contracts. Use strict YAML validation; reject malformed entries, unknown or duplicate identifiers and inconsistent map/scenario references.
2. Derive each parked vehicle's rear-axle pose using the existing goal calculation with its declared parking mode. Use the existing vehicle-footprint function with physical dimensions for parked obstacle geometry, avoiding accidental double-application of a safety margin. Validate fixed obstacles using the declared geometry contract rather than fabricating geometry.
3. Determine parking occupancy from actual obstacle geometry and bay intersections, not solely from a parking ID association. Review numerical tolerance, boundary-only contact and UNKNOWN/error handling against the approved ParkingOccupancy contract before implementation. Keep stationary occupancy separate from later motion collision checking; keep the official OSM unchanged.
4. Execute only focused new checks covering scenario loading, parked/fixed obstacles, occupancy and invalid inputs; record new persistent tests and evidence. Do not rerun the accepted map or PP01 test inventory unless relevant code changes or an actual integration issue warrant it.

This is the proposed next functional work sequence. Confirm actual source signatures, existing scenario contracts and any numerical/policy decisions at the next step; do not introduce a second map model, placeholder request type, duplicate footprint implementation or an assumed ROS message schema.

### 23.11 Document provenance and review boundary

The preceding 136,367 bytes are an exact copy of the supplied map-review handoff, SHA256 `ef50b6d505af415e4cb9145198cd6d3f5f2a24d5899e2d7583d363b3a3828936`. Section 23 is appended in English to match the existing technical handoff; historical status text and header are intentionally unchanged. Use this section as the latest continuation pointer. Recorded WSL fingerprints, execution results and issue dispositions come from the reviewed terminal outputs and approved conversation decisions; no direct WSL filesystem access, source modification, build, test rerun or checkpoint rewrite was performed to prepare this document. The user must review and archive the new version under docs/handoff without overwriting the earlier files, then approve PG-R04.4 before PP02.03 is marked 100% and PP02.04 starts.

---

## 24. PP02.04 — Static Obstacles & Scenario (2026-12-22)

### 24.1 Scope and milestone disposition

PP02.03 was formally approved after archival of Section 23. PP02.04 adds a separate static scenario, physical obstacle generation and geometric parking occupancy to the approved Lanelet2 map and parking geometry. SO-R01 through SO-R04.2c have passed the reported technical review; SO-R04.3 document archival and SO-R04.4 formal approval remain pending. The authoritative latest execution checkpoint is listed in Section 24.9. Do not interpret the historical pending states in earlier sections as current blockers.

### 24.2 Architecture and data contracts

New modules under `ros2_ws/src/avp_planning_core/avp_planning_core/`:

| Module | Responsibility |
|---|---|
| models/scenario.py | Immutable scenario specification and identifier validation |
| config/scenario_loader.py | Strict YAML loading and raw scenario fingerprint |
| map/static_obstacle_generator.py | Physical parked-vehicle and fixed obstacle generation |
| map/parking_occupancy.py | Geometry-based parking occupancy |

Approved design contracts (consult actual source for implementation details before integration): frozen, slotted `ParkedVehicleSpec(obstacle_id, parking_id, parking_mode)`, `FixedObstacleSpec(obstacle_id, boundary)`, and `ScenarioConfig(scenario_id, map_id, parked_vehicles, fixed_obstacles, scenario_sha256)`. Collections are tuples. IDs must be nonblank; obstacle IDs must be unique across both collections, and parked vehicle parking IDs must be unique. Reuse existing `ParkingMode`, `Polygon2D`, `StaticObstacle`, `ObstacleType`, `ParkingOccupancy`, and `VehicleParameters`; do not create parallel types.

### 24.3 Scenario loader

Approved interface: `load_scenario(path: str | Path) -> ScenarioConfig`. Root keys are exactly `scenario_id`, `map_id`, `parked_vehicles`, `fixed_obstacles`. Parked entries require `obstacle_id`, `parking_id`, `parking_mode`; fixed entries require `obstacle_id`, `boundary` (list of ENU coordinate pairs in meters). Empty collections are valid; missing collections are not. Enum names are FORWARD and REVERSE. The SHA256 is derived from the raw bytes parsed, not from reserialized YAML, and is not a YAML field. Strict parsing rejects unknown/missing/duplicate keys, malformed entries, invalid types and inconsistent identifiers. Structural polygon validation belongs to the model/loader; geometric validity belongs to the generator. Use the existing configuration error contract and strict YAML facilities rather than weakening existing validation.

### 24.4 Default scenario

Artifact: `simulation/maps/avp_parking_v1/scenarios/default.yaml`. Map ID `avp_parking_v1`; scenario ID `avp_parking_v1_default`. Approved default occupancy:

| Bay | Parked mode (approved design) | Occupancy |
|---|---|---|
| P02 | FORWARD | OCCUPIED |
| P04 | REVERSE | OCCUPIED |
| P08 | FORWARD | OCCUPIED |
| P11 | REVERSE | OCCUPIED |
| P01, P03, P05, P06, P07, P09, P10, P12 | None | FREE |

Fixed obstacles: empty by default. Target P03 remains free. Start (4,8,0) and pickup (29,8,0) are unchanged. OSM geometry is independent of scenario occupancy.

### 24.5 Static obstacle generation

Approved interface: `generate_static_obstacles(scenario, parking_areas, vehicle_params, *, map_id) -> tuple[StaticObstacle, ...]`. Validate map identity and parking references. For each parked vehicle, reuse `compute_parking_goal_pose` with its declared mode, then `compute_vehicle_footprint(..., include_safety_margin=False)`. The pose is rear-axle referenced. The physical footprint must be covered by the parking polygon; invalid geometry or unknown references are rejected. Fixed obstacles use their declared physical polygons after geometric validation. Do not inflate obstacles with the ego safety margin or silently substitute an empty scenario on failure. Later collision checking is responsible for ego safety clearance.

### 24.6 Occupancy algorithm

Approved interface: `compute_parking_occupancy(parking_area, static_obstacles) -> ParkingOccupancy`. Use actual polygon intersection area, not merely the obstacle's parking ID. Positive overlap above 1e-9 m² constitutes OCCUPIED; boundary-only contact is FREE. Invalid geometry yields UNKNOWN under the approved conservative policy. Fixed obstacles may overlap multiple bays. Inspect actual implementation for invalid-input precedence and exact exception handling before integrating. Occupancy is not a motion collision test: boundary contact policy here does not authorize ego-obstacle contact. PP03 must reject occupied or unknown target bays.

### 24.7 Functional results

Reported default scenario: 12 parking areas, four physical parked obstacles, eight free bays, zero unknown bays, zero fixed obstacles, P03 FREE. Physical footprint area per parked vehicle 9.27144 m²; total 37.08576 m²; reported minimum physical parking clearance 0.552 m. No ego safety margin applied to parked obstacles. These results do not establish feasibility of a collision-free parking trajectory. SO-R04.2c reports all twelve acceptance criteria passed.

### 24.8 Persistent test inventory

| Module (under test/unit/) | Passed |
|---|---:|
| test_scenario.py | 24 |
| test_scenario_loader.py | 44 |
| test_static_obstacle_generator.py | 24 |
| test_parking_occupancy.py | 42 |
| Total | 134 |

134 unique test identities, zero failures/errors/skips. SO-R04.2c reused execution evidence, not a rerun. Cumulative historical inventory: PP01 1495 + PP02.03 93 + PP02.04 134 = 1722 cases across 37 modules. No combined 1722-case regression execution or replacement baseline is asserted.

### 24.9 Evidence and fingerprints

Authoritative WSL checkpoint:

`/home/duyhoang/avp_planning_evidence/static_obstacles_verified_6278ogwd/static_obstacles_verified.json`

SHA256: `9bd285fd72b2d6299f2a19e90258c7363a7574e1e2e7f6f753e8d375c717b6ee`.

SO-R04.2c reports 4/4 implementation fingerprints, default scenario fingerprint, 4/4 persistent test fingerprints, 2/2 execution evidence fingerprints (JUnit XML and log), 3/3 historical checkpoint references (foundation, lanelet map, parking geometry), and 4/4 preserved inputs (OSM, package.xml, setup.py, geometry-review handoff) MATCH. The checkpoint is the authoritative reference for individual fingerprints and execution evidence paths; the full JSON was not supplied for this document update, so missing individual hashes and paths are not reconstructed. Preserve its pending approval/handoff state as historical evidence.

### 24.10 Acceptance review

The following summarizes the approved acceptance scope; the final terminal checkpoint reports 12/12 PASS collectively. Refer to the checkpoint for exact criterion wording and evidence mapping.

| ID | Scope |
|---|---|
| SO-C01 | Valid scenario loading |
| SO-C02 | Invalid scenario rejection |
| SO-C03 | Scenario fingerprint |
| SO-C04 | Forward/reverse parked generation |
| SO-C05 | Physical footprint without ego margin |
| SO-C06 | Fixed obstacle generation |
| SO-C07 | Unknown parking/map mismatch rejection |
| SO-C08 | FREE occupancy |
| SO-C09 | OCCUPIED occupancy |
| SO-C10 | UNKNOWN occupancy |
| SO-C11 | Boundary-only contact FREE |
| SO-C12 | Persistent tests and evidence |

### 24.11 Issues and limitations

SO-R04.2c reports two open non-blocking issues and zero blocking issues. Exact issue IDs and descriptions are not present in the supplied final terminal summary; retrieve them from the checkpoint and preceding review before resolving or refactoring either issue. Preserve all earlier issue registers; no unrelated issue is closed here. No dynamic obstacle support, concrete MapRepository, mission integration, collision-free trajectory, or installed-package verification is claimed by this update.

### 24.12 Preservation

The final checkpoint review modified no production source, overwrote no previous evidence, reran no existing regression or map verification, and rebuilt no workspace. It checked the specified preserved inputs and historical checkpoint references, not the entire historical source inventory. Keep all prior snapshots and the PP01 baseline immutable. No new dependency or metadata change is required by this document update.

### 24.13 Reproduction and continuation

Canonical repository: `/home/duyhoang/Automated-Valet-Parking`. To inspect the existing evidence without rerunning tests:

```bash
E="$HOME/avp_planning_evidence/static_obstacles_verified_6278ogwd/static_obstacles_verified.json"
sha256sum "$E"
/usr/bin/python3 -m json.tool "$E"
```

Only if a relevant change or defect warrants a new focused execution, use the source-level environment and explicit new test modules below. This is a reproduction recipe, not an execution claim. Create a fresh evidence directory; never overwrite the accepted run.

```bash
(
set -eo pipefail
cd "$HOME/Automated-Valet-Parking"
source /opt/ros/jazzy/setup.bash
P=ros2_ws/src/avp_planning_core
export PYTHONPATH="$PWD/$P:$PWD/ros2_ws/src/avp_planning${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
E=$(mktemp -d "$HOME/avp_planning_evidence/static_obstacles_reproduction_XXXXXXXX")
/usr/bin/python3 -B -m pytest --import-mode=importlib -p no:cacheprovider -q \
  "$P/test/unit/test_scenario.py" "$P/test/unit/test_scenario_loader.py" \
  "$P/test/unit/test_static_obstacle_generator.py" "$P/test/unit/test_parking_occupancy.py" \
  --junitxml="$E/tests.xml" | tee "$E/pytest_output.log"
)
```

### 24.14 Roadmap and next entry conditions

PP01 and PP02.01–03 are formally approved. PP02.04 technical review PASS, handoff archival and formal approval pending. PP02.05 is next after approval: inspect existing MapRepository protocol and actual source contracts; design concrete repository assembly of metadata, lanelet IDs, parking areas, road and maneuver regions, static obstacles, scenario ID and SHA256. Preserve Lanelet2 map/routing graph access and reject inconsistent map/scenario input. Do not implement a duplicate map model, change approved geometry or occupancy policy, or silently discard obstacles. PP02.06 RViz2 visualization and PP02.07 integration/closure follow. PP03–PP10 roadmap remains unchanged; forward parking is the first end-to-end planning target.

Document provenance: the preceding 156267 bytes are copied byte-for-byte from the geometry-review handoff, SHA256 `ac2787a701e944a9453864d1cfd3a3eec62508174c93e3a9b20586380d156661`. Section 24 is appended in English to match the historical document. The author did not access WSL directly or rerun tests. Approved design signatures are distinguished from reported execution results; individual missing evidence details and issue descriptions must be read from the checkpoint. Archive this version without overwriting the source and obtain formal approval before marking PP02.04 complete.


---

# 25. PP02.05 - MapRepository Implementation & Verification

## 25.1. Previous milestone approval
PP02.04 was formally CLOSED at 100% through SO-R04.4 (all six items approved). Its scenario models, strict loader, static obstacle generator, occupancy tolerance, 134 persistent tests and 12 acceptance criteria were accepted. Historical checkpoint status remains unchanged. Continue algorithm-focused development without redundant verification.

## 25.2. Approved scope
MR-R01.2: all seven design items approved. Load once and reuse map resources through the existing MapRepository protocol. No runtime reload, scenario switching or dynamic obstacles.

## 25.3. Implementation
- `map/drivable_region_extractor.py` (354 lines): `extract_road_region(lanelet_map)` and `extract_maneuver_region(lanelet_map)`. Select road lanelets and Areas tagged `avp:role=maneuver_area`; construct road polygons from left/right boundaries; require continuous closed Area rings and valid positive-area polygons. Geometric union preserves disconnected components and holes unless covered by another selected polygon. Reject empty or invalid geometry. No snapping, buffering or repair.
- `map/lanelet_map_repository.py` (246 lines): `LaneletMapRepository`, with `get_map_context()`, `get_lanelet_map()`, `get_routing_graph()`. Inputs: OSM path, scenario YAML path, VehicleParameters and caller metadata. LocalCartesian projection, Germany Vehicle traffic rules, raw OSM SHA256 before/after loading, existing parking/scenario/obstacle algorithms, stable resource identities. Consumers must not mutate native resources.

## 25.4. MapContext contract
Unchanged fields: metadata, lanelet_ids, parking_areas, road_region, maneuver_region, static_obstacles, scenario_id, scenario_sha256. Occupancy is computed separately. No mission-specific drivable region or path feasibility claim.

## 25.5. Drivable region functional execution
MR-R02.1 creation PASS; MR-R02.2 20/20 (actual map 10/10, synthetic 10/10). Road and maneuver each one valid Polygon without holes. Areas 272.000009934318 and 464.000020876943 m2. Parking interiors excluded 12/12 within functional area tolerance 1e-3 m2. Exact maneuver covers road False; road outside maneuver 3.421358166098e-10 m2; maximum parking overlap 1.478577341639e-10 m2. Synthetic union, MultiPolygon, holes, filtering and invalid geometry rejection PASS.

## 25.6. Repository implementation
MR-R03 creation PASS. One concrete class, three getters; existing algorithms reused; no package metadata changes.

## 25.7. Repository functional execution
MR-R04 26/26: initialization/metadata 6, context 8, routing 4, resource ownership 3, invalid inputs 5. Map avp_parking_v1 version 1.0.0, frame map, LocalCartesian origin (0,0,0), scenario avp_parking_v1_default. Ten road lanelets 101–105 and 201–205; twelve parking areas; four parked obstacles. OCCUPIED P02/P04/P08/P11; remaining eight FREE, zero UNKNOWN. P03 FREE is not proof of feasible trajectory. Routes 101→105 via 101,102,103,104,105; 205→201 via 205,204,203,202,201; 101→203 and 105→101 absent. Stable getters and invalid input rejection PASS.

## 25.8. Integration approval
MR-R05.1 all seven items approved: accept both functional runs, preserve production modules, defer MR-I01 to PP05, create persistent tests/evidence, preserve historical baseline without reruns, update handoff.

## 25.9. Persistent tests
MR-R05.2a/b PASS. test_drivable_region_extractor.py: 675 lines, 40 cases; test_lanelet_map_repository.py: 611 lines, 46 cases. 86/86 passed in 0.34 s, zero failures/errors/skipped, 86 unique identities, pytest and tee exit 0. Actual count corrects earlier estimate 81. Additional coverage: identical union, multiple holes, hole filling, disconnected/unclosed boundaries, empty/fixed scenarios, stable getters, unknown parking and map change detection using temporary OSM only.

Reproduction (future use only; not rerun here):

```bash
cd "$HOME/Automated-Valet-Parking"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD/ros2_ws/src/avp_planning_core${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
TEST="$PWD/ros2_ws/src/avp_planning_core/test/unit"
EVIDENCE=$(mktemp -d "$HOME/avp_planning_evidence/map_repository_reproduction_XXXXXXXX")
set -o pipefail
/usr/bin/python3 -B -m pytest --import-mode=importlib -p no:cacheprovider -q "$TEST/test_drivable_region_extractor.py" "$TEST/test_lanelet_map_repository.py" --junitxml="$EVIDENCE/map_repository_tests.xml" 2>&1 | tee "$EVIDENCE/pytest_output.log"
```

Cumulative separate-run inventory: 1495 + 93 + 134 + 86 = 1808 cases, 39 modules. Not a combined regression run.

## 25.10. Evidence checkpoint
MR-R05.2c PASS. Production 2/2, tests 2/2, execution evidence 2/2, selected baseline 5/5, historical checkpoints 4/4. Functional evidence reused from Terminal 46/46; persistent results from existing JUnit 86/86. No full historical source audit. Checkpoint remains immutable after approval.

Checkpoint: `/home/duyhoang/avp_planning_evidence/map_repository_verified_p30nm4ql/map_repository_verified.json`

SHA256: `ac9ba1f45fad188b43f607b53decb644f32042e50e7de72dcf9e0a22160d755a`

Status: `VERIFIED_PENDING_FORMAL_APPROVAL`

### 25.10.1. production_fingerprints

- `ros2_ws/src/avp_planning_core/avp_planning_core/map/drivable_region_extractor.py`: `a8f0028860237dab22c41b370fb802b5015d056324be76c07a9a00d405246441`
- `ros2_ws/src/avp_planning_core/avp_planning_core/map/lanelet_map_repository.py`: `1391d81c7efce18541bcba923ed72befcc95fd3f7d82b873fbb7a06f3b2f26a9`

### 25.10.2. persistent_test_fingerprints

- `ros2_ws/src/avp_planning_core/test/unit/test_drivable_region_extractor.py`: `ef2c4772d4a629d9e6c29be66203ab266c109d15d511b4423e89fec5ff1727d7`
- `ros2_ws/src/avp_planning_core/test/unit/test_lanelet_map_repository.py`: `1a4f9bc22cf6a0e9dd223d57e11ecdf3899594dc8e115a680f96ce9127032ade`

### 25.10.3. execution_evidence_fingerprints

- `/home/duyhoang/avp_planning_evidence/map_repository_tests_Zo8x7TNW/map_repository_tests.xml`: `70aeee8c76915db32f5a302ca6e39e88696b476bc41106a0e6db2422d2e85e69`
- `/home/duyhoang/avp_planning_evidence/map_repository_tests_Zo8x7TNW/pytest_output.log`: `273a60c966abe15e5078e881a3ea37e5a853f060c86fb782e39f44752a96ca5f`

### 25.10.4. preserved_input_fingerprints

- `docs/handoff/AVP_Planning_PoC_Technical_Handoff_2026-12-22_PP02_scenario_review.md`: `1649b84d53955a243fc4b49f81af4f585a28d1bf018965569d9629567298ecbf`
- `ros2_ws/src/avp_planning_core/package.xml`: `6c2086c2a723541418f693478c46e5197ee9c4e806d374c38f48764d165b18b1`
- `ros2_ws/src/avp_planning_core/setup.py`: `38e18f192fb0eaae3cb216874c6a943d14205a0ec7fe46cde084a71f5d7e94e6`
- `simulation/maps/avp_parking_v1/avp_parking_v1.osm`: `0c4136f70b76b74298aa9ff99ece7c126b84361da3982c55d39ab3652497f567`
- `simulation/maps/avp_parking_v1/scenarios/default.yaml`: `3552e45f91bb35a1853173fd1319a68786707cef26125240247c311ac06eb4af`

### 25.10.5. historical_checkpoint_fingerprints

- `/home/duyhoang/avp_planning_evidence/lanelet_map_verified_xj960ac0/lanelet_map_verified.json`: `bffb85a9778acb6b695862b7d58ac8baf0b366554c446c65e1a11d22f0e867e5`
- `/home/duyhoang/avp_planning_evidence/parking_geometry_verified_0bly6s0x/parking_geometry_verified.json`: `5b682a7cbe36aefd82fa85d63687b6f7203e8d4ab8a4f58aa20cc2e48464f6fb`
- `/home/duyhoang/avp_planning_evidence/planning_foundation_closure_edl0dk91/planning_foundation_closure.json`: `ddb691e080824950cba7084457316f006caf7ac30c4af90d3d50a31fe703c53d`
- `/home/duyhoang/avp_planning_evidence/static_obstacles_verified_6278ogwd/static_obstacles_verified.json`: `9bd285fd72b2d6299f2a19e90258c7363a7574e1e2e7f6f753e8d375c717b6ee`

## 25.11. Acceptance criteria

| ID | Criterion | Status | Evidence |
|---|---|---|---|
| MR-C01 | Load LaneletMap and RoutingGraph | PASS | MR-R04:A01, MR-R04:A02, MR-R04:C01-C04 |
| MR-C02 | Correct road lanelet identities | PASS | MR-R04:B01 |
| MR-C03 | Road region geometric union | PASS | MR-R02.2:A01-A02, MR-R02.2:B06 |
| MR-C04 | Maneuver region geometric union | PASS | MR-R02.2:A03-A04, MR-R02.2:B01 |
| MR-C05 | Parking interior exclusion within tolerance | PASS | MR-R02.2:A09 |
| MR-C06 | Polygon, MultiPolygon and hole preservation | PASS | MR-R02.2:B01-B03 |
| MR-C07 | Invalid geometry rejection | PASS | MR-R02.2:B07-B10 |
| MR-C08 | Map metadata and fingerprint | PASS | MR-R04:A03-A06 |
| MR-C09 | Parking and static obstacle integration | PASS | MR-R04:B02-B08 |
| MR-C10 | Map-scenario mismatch rejection | PASS | MR-R04:E05 |
| MR-C11 | Stable resource getters | PASS | MR-R04:D01-D03 |
| MR-C12 | Persistent tests and execution evidence | PASS | MR-R05.2a/b, JUnit XML: 86/86 |

Acceptance: 12/12 PASS.

## 25.12. Issue register

### MR-I01 - Numerical boundary discrepancy

- current_decision: Preserve original geometry; no snapping, buffering or geometry repair.
- exact_maneuver_covers_road: False
- functional_area_tolerance_m2: 0.001
- future_requirement: Construct the base drivable region using the actual union of road and maneuver regions.
- maximum_parking_maneuver_overlap_m2: 1.478577341639e-10
- resolution_stage: PP05
- road_outside_maneuver_m2: 3.421358166098e-10
- root_cause_confirmed: False
- status: OPEN_NON_BLOCKING

Blocking issues: 0; open non-blocking PP02.05 issues: 1. Future mission region must union actual road, maneuver and authorized parking geometry. Functional tolerance is not collision acceptance tolerance.

## 25.13. Design limitations
- LaneletMap and RoutingGraph are repository-owned native resources; consumers must not mutate them.
- MapContext is immutable, but native Lanelet2 resources are not guaranteed immutable.
- Before/after map fingerprints detect ordinary file changes but do not guarantee an atomic snapshot.
- Map ID and version are caller-supplied metadata, not independently authenticated OSM identities.
- Runtime map reload and scenario switching are outside the current scope.
- Functional area tolerance is not a production collision-checking tolerance.
- Parking occupancy is evaluated by a separate consumer and is not stored in MapContext.
- FREE parking occupancy does not establish kinematic or collision-free path feasibility.
- Map V1 routing chains remain disconnected; no U-turn connector or lane-change route is added.

Historical issues remain unchanged.

## 25.14. Baseline preservation
Two new production and two new test modules. Existing source/tests, OSM, scenario, configuration, package metadata and historical checkpoints preserved according to recorded execution evidence. No historical reruns or rebuild. Selected fingerprint verification only.

## 25.15. Completion status
MR-R01 APPROVED; MR-R02/R03/R04 PASS; MR-R05.1 APPROVED; MR-R05.2a/b/c PASS. MR-R05.3 snapshot generated, confirmation pending. MR-R05.4 PENDING. PP02.05 VERIFIED_PENDING_FORMAL_APPROVAL, not CLOSED.

## 25.16. Next milestone
After formal approval proceed to PP02.06 RViz2 Visualization. Proposed scope: road geometry/centerlines, road and maneuver regions, parking boundaries/IDs/entrances/inward orientation, static obstacles and occupancy. Consume verified repository in map frame without duplicating extraction. Detailed design pending. No mission resolver, Hybrid A*, Reeds-Shepp or collision implementation here.

End of Section 25.


---

## 26. PP02.06 — RViz2 Visualization: implementation review and handoff

### 26.1 Status and scope

The user formally approved MR-R05.4 and closed PP02.05 (MapRepository). PP02.06 was developed in `avp_planning` (approved option B) using the existing `avp_planning_core` interfaces and concrete map repository. The visualization implementation, runtime recovery, and focused persistent tests have passed. RV-R05.3 archives this review; RV-R05.4 formal PP02.06 approval remains pending. No prior handoff or evidence record is superseded or rewritten by this document. PP02.07 has not started.

The visualization boundary is static map and scenario rendering only. Planning Core, legacy packages, official map and default scenario have not been modified by the visualization implementation. Reuse the existing repository, geometry, and occupancy algorithms; do not introduce a second map data model or recompute planning geometry in periodic callbacks.

### 26.2 Algorithms and marker representation

- `visualization/polygon_triangulation.py`: deterministic polygon triangulation for filled marker surfaces, including concave polygons and interior holes. Reject invalid or zero-area geometry and use the approved 1e-9 m² visualization area tolerance for coverage/overlap. No repair of planning geometry is implied.
- `visualization/map_marker_builder.py`: converts MapContext and LaneletMap into MarkerArray; deterministic namespace/ID assignments, map frame, static timestamps, ADD markers, lanelet boundaries/centerlines/labels, road and maneuver regions, parking surfaces/boundaries/entrances/orientation/labels, and static obstacles. Parking colors reflect existing geometric occupancy; fixed outlines remain available when triangulation fails.
- `nodes/map_visualization_node.py`: loads the actual repository once, builds and caches one MarkerArray, then publishes immediately and periodically at 1 Hz on `/avp/planning/map_markers`. QoS is RELIABLE, TRANSIENT_LOCAL, KEEP_LAST depth 1. No periodic map reload or triangulation.
- `launch/map_visualization.launch.py` and `rviz/map_visualization.rviz`: installed launch and visualization configuration, fixed frame `map`, with all approved namespaces. Actual launch executable is `map_visualization_node`.

| Official map inventory | Count |
|---|---:|
| Road lanelets | 10 |
| Parking areas | 12 |
| Free parking areas | 8 |
| Occupied parking areas | 4 |
| Static obstacles | 4 |
| Markers | 112 |
| Namespaces | 14 |
| Fill markers | 18 |
| Triangles | 59 |

The occupied IDs remain P02, P04, P08 and P11; P03 is FREE. The 59 triangles comprise 12 road, 15 maneuver, 24 parking and 8 obstacle triangles. Namespace inventory:

| Namespace | Count |
|---|---:|
| lanelet_boundaries | 20 |
| lanelet_centerlines | 10 |
| lanelet_labels | 10 |
| maneuver_region | 1 |
| maneuver_region_outline | 1 |
| parking_boundaries | 12 |
| parking_entrances | 12 |
| parking_labels | 12 |
| parking_orientation | 12 |
| parking_surfaces | 12 |
| road_region | 1 |
| road_region_outline | 1 |
| static_obstacle_outlines | 4 |
| static_obstacles | 4 |

### 26.3 Functional evidence and recovery decisions

| Stage | Evidence reused |
|---|---|
| RV-R02.1b — triangulation | 14/14 PASS |
| RV-R02.3 — marker builder | 16/16 PASS |
| RV-R03.2 / RV-R03.2a/b — node | 13/13 consolidated PASS before periodic recovery |
| RV-R04.6c — cached periodic publishing | 8/8 PASS |
| RV-R04.6d — isolated two-package build | 2/2 PASS, installed patched node hash MATCH |
| RV-R04.6e — actual RViz2 execution | PASS; user confirmed namespace re-enable |

The 13 earlier node criteria included one-shot publication; the no-timer/single-publication behavior (A05/B05) was intentionally superseded by the approved 1 Hz policy. Do not interpret the 14+16+13+8 checks as a single current-version test execution or as 51 distinct contract requirements.

RV-I01: original in-memory color values differed from deserialized float32 values (342 color fields, maximum absolute difference 2.956390376951e-08). Deserialized source and received data were exactly equal. User approved wire-format comparison and closed RV-I01. No production repair was required.

RV-I04: individual namespaces could be hidden but not restored through checkbox re-enable while only one retained publication was sent. User approved cached MarkerArray periodic publication at 1 Hz, changing only the node. Initial publication and retained QoS were preserved. After the patch, functional testing received four publications, with one repository initialization and one marker-builder call; the user confirmed visual restoration of the namespaces in RViz2 and approved RV-I04 closure. The original node is preserved by the patch evidence. No fake TF transform was introduced.

RV-I03: deferred to PP03 by the user's RV-R04.6e approval. Static visualization in the fixed map frame is not proof of dynamic TF correctness. Any other historical issue disposition (including the duplicate-name/rosout warning raised during earlier invalid-initialization testing) remains as previously approved; the current test result does not automatically close unlisted issues.

### 26.4 Metadata and installed-package evidence

The approved integration package metadata was extended with `std_msgs`, `visualization_msgs`, `lanelet2_python`, `launch`, `launch_ros`, `rviz2`, and `rviz_default_plugins`, plus launch/RViz installation rules and the console entry point. Dependency checking passed. `setup.cfg`, legacy packages, and Planning Core were unchanged by this visualization work. Shapely is available through the Core dependency; direct declaration by `avp_planning` remains a metadata review item, not a change authorized by this handoff.

| Metadata file | Before SHA256 | After SHA256 |
|---|---|---|
| `avp_planning/package.xml` | `59f0d667b7997db5012d504ce41a281c78625841d22330742809b80dc4b92204` | `b563cfe13e2cbfb6ca9ea35541359dd6dafe2556f2d56a0eb3eb1576b00a2d27` |
| `avp_planning/setup.py` | `872bc11449c48cc75e5dcf18723a808ca620e81309fd84bf23cec5facad70cf9` | `9cac556742c9f4a9f7da2d65f9dae08e96e757dd5ca2c5681f790ecb419f6bce` |

Latest approved node source changed from `ac9bf4028782ffdffca4bce30448e157495853ba2613b9306a668cc9ac82b7f3` to `5d4735185cbb3e17fe271a13f5c0ec54c82b38958ea4673b72fafaea0bcec3b6`. The isolated build installed the patched node with the matching hash. Build warnings about byte-compiling being disabled did not prevent either package from building. Latest isolated build root: `evidence/rviz_periodic_build_9PuNQaY3`; actual execution evidence: `evidence/rviz_periodic_execution_KXYITj6O`. Earlier build and execution evidence remain preserved. These paths and results are from the reviewed terminal reports, not newly executed checks.

### 26.5 Persistent test inventory and traceability

| New persistent test module | Passed |
|---|---:|
| test_polygon_triangulation.py | 9 |
| test_map_marker_builder.py | 8 |
| test_map_visualization_node.py | 5 |
| Total | 22 |

The three new suites tested polygon coverage, invalid geometry, deterministic markers, namespace and triangle inventories, static headers, occupancy color inventory, outline fallback, QoS, retained transport, periodic cached publication, and invalid node initialization. The run completed in 2.79 seconds with exit code 0. There were 22 unique identities and zero failures, errors or skips. These results do not themselves test actual motion, every possible geometry, or RViz GUI behavior; the namespace re-enable result comes from the user's actual RViz observation.

| Milestone | Test modules | Passed cases |
|---|---:|---:|
| PP01 — Planning Foundation | 28 | 1495 |
| PP02.03 — Parking Geometry | 5 | 93 |
| PP02.04 — Static Obstacles & Scenario | 4 | 134 |
| PP02.05 — MapRepository | 2 | 86 |
| PP02.06 — Visualization | 3 | 22 |
| Cumulative separate-run inventory | 42 | 1830 |

The 1495/1495 PP01 regression baseline and 476 historical prototype tests remain preserved. The cumulative 1830 count combines independently executed inventories. No unified 1830-case regression or replacement PP01 baseline has been created. Preserve the existing regression matrix and CM-I05 disposition; do not infer complete prototype-to-persistent traceability from test counts.

### 26.6 Fingerprint and evidence register

The following registers are transcribed from the SHA256-verified RV-R05.2c checkpoint. Repository paths are relative to the project root; `evidence/` denotes `/home/duyhoang/avp_planning_evidence/`. The checkpoint verified 7/7 visualization artifacts, 3/3 persistent tests, 2/2 execution evidence artifacts, 4/4 metadata and patch artifacts, 5/5 historical checkpoint references, and 3/3 selected preserved inputs. This was not a fresh verification of all historical package files.

#### Production and visualization artifacts

| Artifact | SHA256 |
|---|---|
| `ros2_ws/src/avp_planning/avp_planning/visualization/__init__.py` | `85f1817fa586306bd6dee189c5293d31fb237c2d526369019a0487db21c1433a` |
| `ros2_ws/src/avp_planning/avp_planning/visualization/polygon_triangulation.py` | `5284115c4550e53d55501ec7db6c36d6cd87b6ebecb7372264793dbb7ea14482` |
| `ros2_ws/src/avp_planning/avp_planning/visualization/map_marker_builder.py` | `15be90acedba3e9aed0fa9b0dcf488aefca9481735d931553b3c1440e96b5669` |
| `ros2_ws/src/avp_planning/avp_planning/nodes/__init__.py` | `7fd9b8e58633437a684f492cce36ea7cf65fc03b7b1903af9188773d2bf7b8f2` |
| `ros2_ws/src/avp_planning/avp_planning/nodes/map_visualization_node.py` | `5d4735185cbb3e17fe271a13f5c0ec54c82b38958ea4673b72fafaea0bcec3b6` |
| `ros2_ws/src/avp_planning/launch/map_visualization.launch.py` | `5f1d84e370cae7b70c309a92bb068c3a0488b115251c015838a27acfdeac658e` |
| `ros2_ws/src/avp_planning/rviz/map_visualization.rviz` | `b9ff394dec2613f117e2adc4078e28ce2649ab07ee4d7be21c7259a0e854534e` |

#### Persistent test artifacts

| Artifact | SHA256 |
|---|---|
| `ros2_ws/src/avp_planning/test/unit/test_polygon_triangulation.py` | `dc791de08d16e89bea65a9dd3cac4184c60b98fd6cf7fd2705c520560f6bc3b6` |
| `ros2_ws/src/avp_planning/test/unit/test_map_marker_builder.py` | `448563eca0332a8617ebc5e855e995e9b8e3c9ee092a2c1b8febdf558b396066` |
| `ros2_ws/src/avp_planning/test/unit/test_map_visualization_node.py` | `22d4b717b6ee7c844fe400b1be368b1ffbdde93124d7c951eb356c24bde81bc2` |

#### Execution evidence

| Artifact | SHA256 |
|---|---|
| `evidence/rviz_persistent_tests_7vf_undm/rviz_persistent_tests.xml` | `d9d283c6fc2cc204f52c682ae368b8efd25cd2ae7cb51ee8262c5c2dd97eb297` |
| `evidence/rviz_persistent_tests_7vf_undm/pytest_output.log` | `6f977a3a809b1c6af8f5028da48dc2da84d599935219d29ffff6056d4a1ccf44` |

#### Metadata and approved patch evidence

| Artifact | SHA256 |
|---|---|
| `ros2_ws/src/avp_planning/package.xml` | `b563cfe13e2cbfb6ca9ea35541359dd6dafe2556f2d56a0eb3eb1576b00a2d27` |
| `ros2_ws/src/avp_planning/setup.py` | `9cac556742c9f4a9f7da2d65f9dae08e96e757dd5ca2c5681f790ecb419f6bce` |
| `evidence/rviz_metadata_okz0lkrk/metadata_update.json` | `859ccedbcf6682b8fadcfb71f4eeb99a963549304eff7fe751ddf804537a0371` |
| `evidence/rviz_periodic_patch_q2e_6zis/patch_report.json` | `3309c84a52c01b52043357eb922cd82a0be3fb27f497401d828e3851bffd30d0` |

#### Historical checkpoints

| Artifact | SHA256 |
|---|---|
| `evidence/planning_foundation_closure_edl0dk91/planning_foundation_closure.json` | `ddb691e080824950cba7084457316f006caf7ac30c4af90d3d50a31fe703c53d` |
| `evidence/lanelet_map_verified_xj960ac0/lanelet_map_verified.json` | `bffb85a9778acb6b695862b7d58ac8baf0b366554c446c65e1a11d22f0e867e5` |
| `evidence/parking_geometry_verified_0bly6s0x/parking_geometry_verified.json` | `5b682a7cbe36aefd82fa85d63687b6f7203e8d4ab8a4f58aa20cc2e48464f6fb` |
| `evidence/static_obstacles_verified_6278ogwd/static_obstacles_verified.json` | `9bd285fd72b2d6299f2a19e90258c7363a7574e1e2e7f6f753e8d375c717b6ee` |
| `evidence/map_repository_verified_p30nm4ql/map_repository_verified.json` | `ac9ba1f45fad188b43f607b53decb644f32042e50e7de72dcf9e0a22160d755a` |

#### Selected preserved inputs

| Artifact | SHA256 |
|---|---|
| `simulation/maps/avp_parking_v1/avp_parking_v1.osm` | `0c4136f70b76b74298aa9ff99ece7c126b84361da3982c55d39ab3652497f567` |
| `simulation/maps/avp_parking_v1/scenarios/default.yaml` | `3552e45f91bb35a1853173fd1319a68786707cef26125240247c311ac06eb4af` |
| `docs/handoff/AVP_Planning_PoC_Technical_Handoff_2026-12-22_PP02_repository_review.md` | `31b6882a714afb8f97bc3ff7f636bda9242e3dcd96ede6b491b684ee14b0dace` |

Final RV-R05.2c checkpoint: `evidence/rviz_visualization_verified_xncslwu7/rviz_visualization_verified.json`, SHA256 `fe49d70c804f3686939365a3b2a738a4783aad9029b3a8226b4ce33750db3699`. Its status remains `VERIFIED_PENDING_FORMAL_APPROVAL`; do not rewrite it to record subsequent approval.

### 26.7 Roadmap and approval boundary

| Milestone | Latest disposition |
|---|---|
| PP01 | COMPLETED & APPROVED (100%) |
| PP02.01 | COMPLETED & APPROVED (100%) |
| PP02.02 | COMPLETED & APPROVED (100%) |
| PP02.03 | COMPLETED & APPROVED (100%) |
| PP02.04 | COMPLETED & APPROVED (100%) |
| PP02.05 | COMPLETED & APPROVED (100%) |
| PP02.06 | Technical implementation and targeted tests PASS; RV-R05.4 formal approval pending |
| PP02.07 | Integration & Closure — not started |
| PP03–PP10 | Existing approved roadmap and deferred bindings remain authoritative |

After formal PP02.06 closure, review the actual PP02.07 acceptance criteria and reuse approved artifact, build, execution and test evidence. Choose only necessary integrated checks: do not automatically repeat all previously passed tests, builds, map generation or RViz execution. Any new full regression or metadata change must be justified by integration scope or a concrete identified gap. Continue prioritizing PP03 Mission/Request and subsequent AVP planning algorithms rather than adding visualization features.

No actual mission resolution, global-route planning, vehicle motion propagation, motion collision checking, Hybrid A*, Reeds–Shepp planning, integrated path publication, vehicle actuation, or real-world safety validation is claimed by PP02.06. Forward parking remains the first end-to-end algorithm target. Preserve all earlier contracts, issues and deferred items unless explicitly approved otherwise.

### 26.8 Document provenance

The preceding 178372 bytes are an exact copy of the previous repository-review handoff, SHA256 `31b6882a714afb8f97bc3ff7f636bda9242e3dcd96ede6b491b684ee14b0dace`. Section 26 is append-only and English to match the existing handoff. Historical status entries are intentionally unchanged; this section is the latest continuation pointer. Only the new handoff file is written. The original checkpoint and previous handoff remain unchanged. No actual tests, builds or additional runtime checks are performed by the update script. User review of the archived handoff and formal approval at RV-R05.4 are still required.


---

## 27. PP02 Integration & Closure Review (PP02.07)

### 27.1 Formal approvals and closure status

The user approved all six RV-R05.4 items, closing PP02.06 at 100%, and subsequently approved all five IC-R01/IC-R02 items. PP02.01–PP02.06 are CLOSED. IC-R01 and IC-R02 are approved consolidated reviews; IC-R03 passed. IC-R04 is the append-only handoff update. IC-R05 final approval remains pending. Earlier checkpoint statuses are immutable historical records, not current approval decisions.

### 27.2 Consolidated PP02 deliverables

| Milestone | Delivered capability | Status |
|---|---|---|
| PP02.01 | Parking Map V1 design | CLOSED |
| PP02.02 | Official Lanelet2 OSM, projection and routing graph | CLOSED |
| PP02.03 | Parking geometry, goal pose and vehicle footprint | CLOSED |
| PP02.04 | Scenario loader, static obstacles and occupancy | CLOSED |
| PP02.05 | LaneletMapRepository, MapContext and drivable regions | CLOSED |
| PP02.06 | Repository-backed RViz2 visualization | CLOSED |

The approved design and detailed evidence remain in earlier sections. No new production functionality is introduced by closure.

### 27.3 Final Map V1 inventory

Map `avp_parking_v1`, version `1.0.0`, LocalCartesian/ENU, frame `map`, dimensions 34 x 20 m. Ten road lanelets form two disconnected directed routing chains; no lane-change or U-turn connectors are provided. Twelve parking bays: eight FREE, four OCCUPIED (P02, P04, P08, P11), zero UNKNOWN in the default scenario. Four static parked-vehicle obstacles. Road region approximately 272 m²; maneuver region approximately 464 m². Default start rear-axle pose (4, 8, 0), target P03, pickup (29, 8, 0), as specified in the map design. These are design inputs, not demonstrated feasible trajectories.

Visualization: 112 markers, 14 namespaces, 59 fill triangles. Topic `/avp/planning/map_markers`; RELIABLE, TRANSIENT_LOCAL, KEEP_LAST depth 1. Initial publication followed by cached republishing at 1 Hz; repository and marker builder each execute once. Namespace recovery was manually confirmed and approved. Dynamic TF is not implemented in PP02.

### 27.4 Interface and algorithm readiness

- PP03: reuse MapContext, ParkingArea, occupancy and goal pose; implement vehicle state and mission resolution.
- PP04: reuse native LaneletMap, RoutingGraph and lanelet IDs for global route/path planning.
- PP05: reuse vehicle footprint, drivable regions and static obstacles for kinematics and collision checking.
- PP06–PP09: map and geometry inputs are available for Hybrid A*, Reeds–Shepp, forward parking, reverse parking and unparking; algorithms and feasibility remain unverified.
- PP10: Autoware integration readiness is partial; custom map tags do not establish native Autoware compatibility.

Existing interfaces to reuse: `get_map_context()`, `get_lanelet_map()`, `get_routing_graph()`, `compute_parking_goal_pose(parking_area, vehicle_params, parking_mode)`, `compute_vehicle_footprint(pose, vehicle_params, include_safety_margin=True)`, `compute_parking_occupancy(parking_area, static_obstacles)`. Native map and routing graph are mutable objects; consumers must not mutate repository-owned data. FREE occupancy does not imply path feasibility.

### 27.5 Persistent tests and evidence

| Milestone | Modules | Passed cases |
|---|---:|---:|
| PP01 | 28 | 1495 |
| PP02.03 | 5 | 93 |
| PP02.04 | 4 | 134 |
| PP02.05 | 2 | 86 |
| PP02.06 | 3 | 22 |
| Total | 42 | 1830 |

These are cumulative results from separate executions, not a combined regression. IC-R03 verified six historical checkpoint fingerprints and three selected input fingerprints (9/9). It did not reverify the entire historical source inventory. No tests or builds were repeated in IC-R03/IC-R04.

Closure checkpoint: `/home/duyhoang/avp_planning_evidence/pp02_closure_20i357w9/pp02_closure.json`

SHA256: `b5abb74e0e4274c0093c6316184c33687cc4bc8cf8ddda3b53b25af196a95c87`

| Historical reference | Path | SHA256 |
|---|---|---|
| PP01 | `/home/duyhoang/avp_planning_evidence/planning_foundation_closure_edl0dk91/planning_foundation_closure.json` | `ddb691e080824950cba7084457316f006caf7ac30c4af90d3d50a31fe703c53d` |
| PP02.02 | `/home/duyhoang/avp_planning_evidence/lanelet_map_verified_xj960ac0/lanelet_map_verified.json` | `bffb85a9778acb6b695862b7d58ac8baf0b366554c446c65e1a11d22f0e867e5` |
| PP02.03 | `/home/duyhoang/avp_planning_evidence/parking_geometry_verified_0bly6s0x/parking_geometry_verified.json` | `5b682a7cbe36aefd82fa85d63687b6f7203e8d4ab8a4f58aa20cc2e48464f6fb` |
| PP02.04 | `/home/duyhoang/avp_planning_evidence/static_obstacles_verified_6278ogwd/static_obstacles_verified.json` | `9bd285fd72b2d6299f2a19e90258c7363a7574e1e2e7f6f753e8d375c717b6ee` |
| PP02.05 | `/home/duyhoang/avp_planning_evidence/map_repository_verified_p30nm4ql/map_repository_verified.json` | `ac9ba1f45fad188b43f607b53decb644f32042e50e7de72dcf9e0a22160d755a` |
| PP02.06 | `/home/duyhoang/avp_planning_evidence/rviz_visualization_verified_xncslwu7/rviz_visualization_verified.json` | `fe49d70c804f3686939365a3b2a738a4783aad9029b3a8226b4ce33750db3699` |

### 27.6 Outstanding issues and limitations

| Issue | Disposition / review |
|---|---|
| PG-I02 | OPEN_NON_BLOCKING: private geometry helper coupling; PP05 |
| PG-I03 | OPEN_NON_BLOCKING: goal pose trusts inward yaw; mission/geometry integration |
| SO-I01 | OPEN_NON_BLOCKING: private YAML helper coupling; future refactoring |
| SO-I02 | OPEN_NON_BLOCKING: duplicate polygon validation; PP05 |
| MR-I01 | OPEN_NON_BLOCKING: small geometric boundary discrepancy; PP05 |
| RV-I02 | OPEN_NON_BLOCKING: duplicate node name warning in test; when required |
| RV-I03 | OPEN_NON_BLOCKING: no dynamic TF; deferred to PP03 |

RV-I01 (Float32 serialization) and RV-I04 (namespace recovery) are CLOSED. Unlisted historical issues retain their prior dispositions. MR-I01: exact maneuver.covers(road) was false, with road outside area approximately 3.42136e-10 m²; cause not proven. Map area test tolerance is not a production collision tolerance. No geometry repair or snapping was approved. No complete parking trajectory, combined regression, long-duration visualization stability or native Autoware compatibility is claimed. No known blocking issue within PP02 scope.

### 27.7 Closure acceptance criteria

| Criterion | Result |
|---|---|
| IC-C01 Official Map V1 Design & OSM | PASS (reused) |
| IC-C02 Lanelet2 Loading & Routing Graph | PASS (reused) |
| IC-C03 Parking Geometry & Goal Pose | PASS (reused) |
| IC-C04 Static Obstacles & Parking Occupancy | PASS (reused) |
| IC-C05 MapRepository & MapContext | PASS (reused) |
| IC-C06 Actual RViz2 Visualization | PASS (reused) |
| IC-C07 Interface & Persistent Evidence Readiness | PASS (approved review) |
| IC-C08 Closure Checkpoint & Technical Handoff | Pending successful IC-R04 output verification |

IC-R03 remains 7/8 in its immutable checkpoint. IC-C08 may be accepted at IC-R05 after successful handoff creation is confirmed. PP02 final formal approval remains pending.

### 27.8 PP03 implementation preparation

Proposed next phase: Vehicle State & Mission Management. First inspect existing PP01 models, protocols and integration adapters; reuse rather than duplicate. Maintain the rear-axle reference at base_link, map frame ENU, yaw in radians, and dynamic map -> base_link TF as previously agreed. Review mission input, parking occupancy and goal pose resolution, start pose and speed constraints, and mission-specific drivable region authorization. Other parking bays are excluded even if FREE. Preserve forward-first scope, later reverse/unparking support, and static-obstacle-only PoC. Detailed PP03 design and implementation order require review; this section does not authorize production changes or introduce a planner.

### 27.9 Document provenance

Previous handoff: `AVP_Planning_PoC_Technical_Handoff_2026-12-22_PP02_visualization_review.md`

Previous SHA256: `cce2516890c07cf719b2506e569f1cdccfb629ccab8bb99cd9914ef6b0909762`

Previous bytes: 193325. Sections 1–26 are preserved byte-for-byte. Section 27 is appended in a new file; no previous handoff or checkpoint is overwritten.


---

# 28. PP03 — Vehicle State & Mission Management: Closure Review

## 28.1 Milestone status and approval record

PP02.07 and all PP02 — Lanelet2 Map Development were formally approved at 100%.
PP03.01 detailed design (DS01–DS09), PP03.02 Vehicle State Management,
PP03.03 Vehicle TF & Visualization, PP03.04 Mission Resolver, and
PP03.05 Mission Integration were formally approved by the user.
PP03.06 Integration & Closure: IC-R04.2 evidence prepared; PP03 final formal
approval remains PENDING. PP04 implementation has not started in this closure.

## 28.2 Vehicle State Management

New ROS integration adapter and node reuse the existing Core VehicleState model.
Manual default rear-axle pose (4, 8, 0), stationary state, optional initialization,
validated map-frame /initialpose, invalid-input rejection, snapshot metadata and
reset/reinitialization. VS-T01–T10 passed. No live gear or localization source
is inferred.

## 28.3 Vehicle TF and Visualization

Repository-backed map remains unchanged. Vehicle state drives synchronized
map-to-base_link rear-axle TF and body, safety footprint and heading markers.
The configured timer period is 0.1 s; reset deletes vehicle markers.
VT-T01–T12 passed. The installed visualization was observed in RViz2.
The earlier setup.py anchor failure was corrected without modifying existing
map launch or RViz configuration.

## 28.4 Mission Resolver

ParkingMissionResolver implements the approved resolver protocol; structured
resolution error, known parking identity, occupancy, approach IDs and static
safety footprint containment are enforced. P03 forward rear-axle goal:
(15.500000107069697, 15.655000431494424, 1.5707963268002672).
P03 reverse geometric goal:
(15.50000010705525, 18.345000431494423, -1.5707963267895257).
Approach IDs: (102, 103, 203, 204); allowed parking: P03.
Eight free slots resolved in both orientations; four occupied slots rejected.
MS-T01–T12 passed. Unparking not implemented.

## 28.5 Mission Integration

The mission node reuses vehicle state, TF/markers, map repository, loaded
configuration and the parking resolver. Default request mission_001:
PARKING, P03, FORWARD; immutable intermediate inputs preserve the start
snapshot. Excessive positive/negative start speed, invalid requests, occupied
or missing slots and unsupported integrated modes are rejected.
MI-T01–T12 passed. Integrated reverse parking and unparking remain deferred.

## 28.6 Package and launch integration

Approved additions include vehicle and mission launch files, vehicle RViz
configuration, tf2_ros dependency and installed entry points. Prior PP02
map visualization source/launch/RViz fingerprints remain unchanged.
Two packages finished in the isolated integrated build (2.56 s reported);
byte-compilation-disabled warnings were observed. Installed executables and
launch arguments were inspected in IC-R03.1. No rebuild in IC-R04.2.

## 28.7 Installed runtime evidence

IC-R03.2 supplied output shows startup of map_visualization_node, mission_node
and rviz2; default mission resolved to P03 with the approved start and target
geometry. Map publishes 112 markers in 14 namespaces, cached at 1 Hz.
Evidence reused from the observed launch session, not a new runtime execution.
The screenshot/log do not establish every RViz display status or long-duration
operation. No executable vehicle trajectory or real vehicle safety certification.

## 28.8 Persistent tests and functional criteria

| Milestone | Passed pytest items | Test modules |
|---|---:|---:|
| PP01 | 1495 | 28 |
| PP02.03 | 93 | 5 |
| PP02.04 | 134 | 4 |
| PP02.05 | 86 | 2 |
| PP02.06 | 22 | 3 |
| PP03 | 4 | 4 |
| Cumulative separate-run inventory | 1834 | 46 |

PP03 JUnit: 4/4 unique pytest items passed; failures/errors/skipped: 0/0/0.
The four batch modules exercise 46 distinct functional criteria:
VS 10, VT 12, MS 12, MI 12. These 46 are not additional pytest items.
The four PP03 JUnit identities are:

- `test.unit.test_pp03_mission_integration_batch::test_pp03_mission_integration`
- `test.unit.test_pp03_mission_resolver_batch::test_pp03_mission_resolver`
- `test.unit.test_pp03_vehicle_state_batch::test_pp03_vehicle_state`
- `test.unit.test_pp03_vehicle_tf_batch::test_pp03_vehicle_tf`

PP01 1495/1495 baseline remains the last approved full Persistent Regression
in the supplied record; PP02 and PP03 results are separate runs.
476 Prototype Tests remain historical evidence, not part of 1834.
No new combined regression baseline or regression-matrix edit.

## 28.9 Fingerprint preservation and artifact inventory

28/28 fingerprints supplied in IC-R04.1 verified against actual files;
the separate PP02 closure checkpoint reference also verified (29 total).
Selected repository artifacts:

- `ros2_ws/src/avp_planning/avp_planning/adapters/vehicle_state_adapter.py`: `1fc3caa908ae0e8f453b66bf70fefd6474db551f7b638277af71b317e39311b6`
- `ros2_ws/src/avp_planning/avp_planning/nodes/vehicle_state_node.py`: `4376bb4463fac82988c25c6ccc607c91b9a8c44929dc0dbe10b0fb4af53fe363`
- `ros2_ws/src/avp_planning/avp_planning/visualization/vehicle_marker_builder.py`: `bf6d3edd0daf43592f103c5a556685fba1ccc6efe2043de0b2a35e7d6b795d0b`
- `ros2_ws/src/avp_planning/avp_planning/nodes/vehicle_visualization_node.py`: `d696289d1cdc354663b7906ced47b6381e2400c393ba24b7ac91f041c18d1a7d`
- `ros2_ws/src/avp_planning/avp_planning/nodes/mission_node.py`: `8b16a3b0bcac72d4f988c8ad0143478e4c1808d22f9c8446598150331c7cbac8`
- `ros2_ws/src/avp_planning_core/avp_planning_core/mission/resolution_error.py`: `3c644be3c40e466d56bf2da74eeea503f827c96d7f5f4f42619e8441db05fba7`
- `ros2_ws/src/avp_planning_core/avp_planning_core/mission/parking_mission_resolver.py`: `08e7f45e47396ebf81ac54755313f68c6ac12cd937710a210395c7357db6802a`
- `ros2_ws/src/avp_planning/launch/vehicle_visualization.launch.py`: `9e094776e13c2bc38dfea197bafafc51a37f3f1da32261b4a48b06ff0f73e9a7`
- `ros2_ws/src/avp_planning/launch/mission_integration.launch.py`: `3e6571dce02f24a861beea7b754dd955111dca02151d221c0cef236ba53ff2cd`
- `ros2_ws/src/avp_planning/rviz/vehicle_visualization.rviz`: `01cef278b6b5e398fa0e764f1b22986f0e492b7104035d6d5bf40f56b9c25319`
- `ros2_ws/src/avp_planning/setup.py`: `15e25ec7390838f1806131a68f9fe993e327a40c637f2cd8605c966801586859`
- `ros2_ws/src/avp_planning/package.xml`: `a03fa7a367d5557c770ccd108e9499c9efc655cde1e967563581a9aefb51e364`
- `ros2_ws/src/avp_planning/test/unit/test_pp03_mission_integration_batch.py`: `9366e5fbaa7c80a9ff549ced5c96f5dec33cfd7efa9d9e5d1aa824f062dc552f`
- `ros2_ws/src/avp_planning/test/unit/test_pp03_mission_resolver_batch.py`: `28e1f217ab9624ecda517147764e3a171def60d0cb5022c80a385785431bef9e`
- `ros2_ws/src/avp_planning/test/unit/test_pp03_vehicle_state_batch.py`: `95fb1b0fffa865316615d08877117c82b35e8f0b21c1dab6f9809d873bf63d26`
- `ros2_ws/src/avp_planning/test/unit/test_pp03_vehicle_tf_batch.py`: `c523101fda8eee8f21386fb9fda68b439cb0070dd870688bd5d6e6874bf85bca`
- `simulation/maps/avp_parking_v1/avp_parking_v1.osm`: `0c4136f70b76b74298aa9ff99ece7c126b84361da3982c55d39ab3652497f567`
- `simulation/maps/avp_parking_v1/scenarios/default.yaml`: `3552e45f91bb35a1853173fd1319a68786707cef26125240247c311ac06eb4af`
- `ros2_ws/src/avp_planning/avp_planning/nodes/map_visualization_node.py`: `5d4735185cbb3e17fe271a13f5c0ec54c82b38958ea4673b72fafaea0bcec3b6`
- `ros2_ws/src/avp_planning/launch/map_visualization.launch.py`: `5f1d84e370cae7b70c309a92bb068c3a0488b115251c015838a27acfdeac658e`
- `ros2_ws/src/avp_planning/rviz/map_visualization.rviz`: `b9ff394dec2613f117e2adc4078e28ce2649ab07ee4d7be21c7259a0e854534e`

Previous handoff: `docs/handoff/AVP_Planning_PoC_Technical_Handoff_2026-12-22_PP02_closure_review.md`; SHA256 `795cc6add82ef2cc3080c6670f58f9f89e20a1d5965ba448881742a82cbfc3f6`.
Its 201476 bytes are preserved verbatim as the prefix of this document.
This review does not claim exhaustive re-verification of every historical file.

## 28.10 Evidence and closure checkpoint

Historical PP02 checkpoint:
`/home/duyhoang/avp_planning_evidence/pp02_closure_20i357w9/pp02_closure.json`
SHA256: `b5abb74e0e4274c0093c6316184c33687cc4bc8cf8ddda3b53b25af196a95c87`.

PP03 closure checkpoint: `/home/duyhoang/avp_planning_evidence/pp03_closure_ma1_en7l/pp03_closure.json`
SHA256: `0134ad9b75863894c69888801205de45db0a521c15edfc4d66c201cb01901788`.

Existing execution files (reused):

- `/home/duyhoang/avp_planning_evidence/pp03_persistent_tests_79RnyAWF/pp03_persistent_tests.xml`: `65f38fbd2015164196dcc816fc55add7710c4494f78c7c9874b670670b994253`
- `/home/duyhoang/avp_planning_evidence/pp03_persistent_tests_79RnyAWF/persistent_output.log`: `dfb2c63a4d3f3b4adfcaea93c419a1962f5f75cb0935e66f25265041b5d085ba`
- `/home/duyhoang/avp_planning_evidence/pp03_integrated_build_ODXd0kwC/build_output.log`: `c4628ee95e1222733e6e869844607e79a41d891b25c075816bb1ec09b56f9eff`
- `/home/duyhoang/avp_planning_evidence/pp03_integrated_build_ODXd0kwC/executables.log`: `fd8b904f8227024d6197f2e702d8253bd64164c302fe5ea3ebfbcb7614563ea8`
- `/home/duyhoang/avp_planning_evidence/pp03_integrated_build_ODXd0kwC/launch_arguments.log`: `006e6bddb9b9208fbee16c3c2ef8fbebfd2979bde2d3417ab1dd5b54c0e9c1d8`
- `/home/duyhoang/avp_planning_evidence/pp03_integrated_runtime_LXxhLeoo/launch_output.log`: `6f3f4cffbd13232260801ff3a759aee2cbced27ba844139db7d76aebf92f414d`

## 28.11 Issues and deferred items

- **MI-I01 — OPEN_DEFERRED**: Complete PlanningRequest binding before dependent planner implementation (CM-I02); existing deferred contracts remain authoritative.
- **MI-I02 — RESOLVED_RUNTIME_VERIFIED**: Installed mission launch resolved default mission in observed runtime.
- **VT-I01 — RESOLVED**: Corrected setup.py entry-point anchor; approved integration subsequently built.
- **RV-I03 — RESOLVED_PP03_POC**: Vehicle TF and visualization implemented for manual PoC state; not a live localization binding.
- **RA-I02 — OPEN_DEFERRED**: Legacy speed/gear/reference semantics not established by manual PoC state.

All other issue dispositions and deferred items in preceding sections remain
authoritative; no implicit closure of remaining historical issues.

## 28.12 Runtime and verification limitations

- PoC manual stationary vehicle initialization; no live localization, legacy signed speed/gear binding, or freshness guarantee.
- TF and markers represent the rear axle state; timer configured at 10 Hz, not a measured timing guarantee; previously buffered TF may remain after reset.
- Resolver supports forward and reverse goal geometry; integrated runtime accepts forward parking only. Unparking deferred.
- Mission resolution at startup and explicit calls; initialpose updates vehicle state/TF but does not automatically dispatch or re-resolve a mission.
- Intermediate MissionInputs is not a completed PlanningRequest; no custom mission ROS schema, full mission lifecycle, or cancellation binding.
- Static occupancy and footprint containment do not establish motion feasibility, collision-free route, or planning success.
- Installed runtime launch and RViz were observed in the supplied session; no long-duration, all-display-status, default-launch-configuration, actual vehicle actuation or path-publication acceptance claimed.
- Historical baseline reused; no combined 1834-item regression, no complete prototype traceability claim.

## 28.13 Closure disposition and PP04 handoff

IC-R04.2 consolidates approved milestones, source hashes, persistent test
evidence, build and observed runtime. Previous handoff and checkpoints retained,
production and test source untouched. PP03.06 and PP03 final formal approval:
PENDING. Proposed next phase after approval: PP04 — Global Route & Road Path
Planning, beginning with actual contract review and completion of the deferred
PlanningRequest binding before dependent planning algorithms. Reuse the approved
LaneletMapRepository and RoutingGraph. No global-route, road-path, Hybrid A*,
Reeds–Shepp or collision-checking implementation is added here.


---

# 29. PP04 — Global Route & Road Path Planning: Closure Review

## 29.1 Approval and milestone status

PP03.06 and all PP03 were formally approved at 100% before PP04.
PP04.01 PlanningRequest and MI-I01, PP04.02 Start Lanelet Matching and LM-I01,
and PP04.03 Global Route Search were formally approved by the user.
PP04.04 Reference Path Generation accepted on RP-R03, PP04.05 Road Path Planning
accepted on RD-R03, and PP04.06 ROS2 Integration & RViz2 Visualization accepted
on PV-R03.2. PP04.07 closure evidence prepared; final PP04 approval PENDING.

## 29.2 PlanningRequest completion

Immutable request binds context, start state, resolved mission, map context,
configuration and state timestamp; map/scenario/config fingerprints enforced.
MissionNode.create_planning_request reuses current snapshot and existing mission
integration. PR-R04 passed 21 targeted pytest items. PR-R05 completed six deferred
Protocol type bindings and the authorized migration of one existing PlanningPipeline
test assertion with its identity retained. That historical item passed separately
and is not counted again. MI-I01 RESOLVED by formal approval; CM-I02 request-binding
scope resolved, remaining snapshot/lifecycle scope unchanged.

## 29.3 Start Lanelet Matching

Uses directed centerline projection, distance/heading thresholds and deterministic
selection. LM-I01 concerned four incorrect westbound test expectations (actual IDs
201–205 from west to east; travel order 205→201), not a production defect.
Original 24 PASS / 4 FAIL execution retained; corrected 28/28 PASS. Map and
matcher were not modified for the test correction. LM-I01 RESOLVED.

## 29.4 Global Route Planner

Native directed Lanelet2 RoutingGraph search from matched start lanelet to
eligible approach IDs, with explicit no-route/failure and budget handling.
17/17 targeted pytest items passed. Uses the approved repository; no cross-direction
connection is added. Reference generation and candidate-preserving adapter
were subsequently integrated.

## 29.5 Reference Path Generation

Actual Map V1 demonstration on eastbound and westbound route alternatives:

| Direction | Lanelet IDs | Length (m) | Poses |
|---|---|---:|---:|
| east | (101, 102) | 10.000000025 | 42 |
| east | (101, 102, 103) | 16.000000354 | 67 |
| west | (205, 204) | 9.999999646 | 42 |
| west | (205, 204, 203) | 15.999999975 | 67 |

Bent-centerline corner preservation and selected-route adapter: PASS.
Reference paths are sampled from directed geometry; no smoothing or continuous
kinematic certification. RP-R03 CSV/JSON retained; no new pytest items.

## 29.6 Transition Pose and Road Path Planning

Default rear axle start (4, 8, 0), target parking P03 FORWARD.
Goal rear axle (15.500000107069697, 15.655000431494424, 1.5707963268002672).
Route (101, 102) produced 14 transition candidates; route (101, 102, 103)
produced 26. Ranked total: 40 entries.
Selected route: (101, 102, 103); candidate: 101-102-103:20.
Transition: [14.0, 8.000000203034688, 2.176037009045435e-12]; priority score: 11.371375075770997.
Road path length: 10.000000000000 m; 42 poses.
Discrete footprint checks PASS in RD-R03; continuous_collision_certified=False.
Start and transition endpoints and stationary terminal sentinel recorded by demo.
No full parking maneuver. Existing demonstration evidence reused.

## 29.7 ROS2 integration and RViz2 demonstration

PP04 visualization reuses production request, repository, route, reference,
transition and road-path code with a discrete preview pose checker.
PV-R03.1 isolated build: 2/2 packages completed.
PV-R03.2 observed launch of map visualizer, planning visualization node and RViz2;
map publishers retained; preview selected the same route and candidate, length
10 m, 42 points, 40 candidates. User explicitly accepted PP04.06 on this evidence.
Dedicated preview topic: `/avp/planning/path_markers`, RELIABLE / TRANSIENT_LOCAL,
depth 1. Preview includes reference_paths, transition_candidates, selected_transition,
road_path, parking_goal and parking_goal_footprint. No real vehicle motion,
certified trajectory or continuous collision checking claimed.

## 29.8 Persistent inventory and verification scope

| Milestone | Passed pytest items | Modules |
|---|---:|---:|
| PP01 | 1495 | 28 |
| PP02.03 | 93 | 5 |
| PP02.04 | 134 | 4 |
| PP02.05 | 86 | 2 |
| PP02.06 | 22 | 3 |
| PP03 | 4 | 4 |
| PP04.01 | 21 | 1 |
| PP04.02 | 28 | 1 |
| PP04.03 | 17 | 1 |
| Cumulative separate-run inventory | 1900 | 49 |

PP04 adds 66 unique pytest items in 3 modules; 1 updated historical assertion
is not an additional item. PP03 46 functional criteria are represented by 4 batch
pytest items, not 46 additional items. The 476 Prototype Tests remain separate.
RP/RD/PV demonstrations are evidence, not additional pytest items.
Last approved full regression remains PP01 1495/1495. No combined regression
or new regression baseline is created here.

## 29.9 Evidence preservation and authorized changes

Preceding handoff: `docs/handoff/AVP_Planning_PoC_Technical_Handoff_2026-12-22_PP03_closure_review.md`, SHA256 `3422090cfce31b5d74a6182db8bce65098e9d47dcb7e69fa7ccec108825f94b3`.
Its 213461 bytes are preserved verbatim as the prefix of this file.
PP04 authorized source changes (PlanningRequest, MissionNode, the six Protocol
bindings, historical assertion, package metadata) are recorded in prior evidence;
they are not reverted to PP03 hashes. Selected existing sources and prior
execution files are matched to known hashes. No exhaustive historical file scan.
No production/test source, map, scenario or previous evidence modified here.

Historical checkpoint references:
- PP03: `/home/duyhoang/avp_planning_evidence/pp03_closure_ma1_en7l/pp03_closure.json` — `0134ad9b75863894c69888801205de45db0a521c15edfc4d66c201cb01901788`
- PP04.01: `/home/duyhoang/avp_planning_evidence/planning_request_verified_br_n0__c/planning_request_verified.json` — `16c571bb278be387e0020f393d5304cf9e4f3415103fea4644fe47337477b2a8`
- PP04.02: `/home/duyhoang/avp_planning_evidence/start_lanelet_verified_rpjq95a6/start_lanelet_verified.json` — `b9cb26df2c8e16a279525cf003d9358e0a064fa078e80dc7e91f6c130e2dc63e`
- PP04.03: `/home/duyhoang/avp_planning_evidence/global_route_verified_hv2h8de7/global_route_verified.json` — `979a3d23706b83fe7316c1e7b102fcf804145111e7708100ebf4eb30659848cc`

Previously recorded fingerprints matched (including authorized binding hashes
from the verified PR-R05 checkpoint):
- `/home/duyhoang/Automated-Valet-Parking/docs/handoff/AVP_Planning_PoC_Technical_Handoff_2026-12-22_PP03_closure_review.md`: `3422090cfce31b5d74a6182db8bce65098e9d47dcb7e69fa7ccec108825f94b3`
- `/home/duyhoang/avp_planning_evidence/pp03_closure_ma1_en7l/pp03_closure.json`: `0134ad9b75863894c69888801205de45db0a521c15edfc4d66c201cb01901788`
- `/home/duyhoang/avp_planning_evidence/planning_request_verified_br_n0__c/planning_request_verified.json`: `16c571bb278be387e0020f393d5304cf9e4f3415103fea4644fe47337477b2a8`
- `/home/duyhoang/avp_planning_evidence/start_lanelet_verified_rpjq95a6/start_lanelet_verified.json`: `b9cb26df2c8e16a279525cf003d9358e0a064fa078e80dc7e91f6c130e2dc63e`
- `/home/duyhoang/avp_planning_evidence/global_route_verified_hv2h8de7/global_route_verified.json`: `979a3d23706b83fe7316c1e7b102fcf804145111e7708100ebf4eb30659848cc`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/models/planning_request.py`: `0cc2f8775eacc2979487091b909dc0e16f499a187bf191374191e903faa15f44`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning/avp_planning/nodes/mission_node.py`: `d67390a9d0ac5026656c42462a0a99c83b262c3afe3695bdfb457292ec9e119a`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/global_planner/start_lanelet_matcher.py`: `df303184e4122958f3ffc1c982f4947ea872b482465fb2cec8f7feb01d21e9e8`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/global_planner/global_route_search.py`: `0f90abf8bfa224dd3376fd5fec8e0a3a8880e25f89813abf1b93f7546890c75d`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/global_planner/reference_path_generator.py`: `ff0158b4df59a1464b4484f49df128be0ed3828b8869d2688445b42f30b6bf49`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/global_planner/lanelet_global_route_planner.py`: `981198c67547e99b0a1d4cb28932fde85037fb5321aee2074e776c248233de71`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/lanelet_transition_generator.py`: `c178761df2d7927775eb5b1dd2f4ea08470e41748c3fdb96c4deccddfca86234`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/global_planner/reference_road_path_planner.py`: `fe8df229161742e29541d18757e2f567889374182c65d6080ed035c8e511c4ca`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning/avp_planning/visualization/preview_pose_checker.py`: `fd7b5298c1a4efdcad6c7618564a629b52f08acf35a70a4c36450815e9152740`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning/avp_planning/visualization/planning_marker_builder.py`: `92ba668355b69a18006560333c996216d8f0654eb953967b45ff638419773852`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning/avp_planning/nodes/planning_visualization_node.py`: `476a78af7116326f63787774e6775f65c567eb277b12a504a11048c5227d6170`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning/launch/planning_visualization.launch.py`: `607f5f59877af9d2fd7c808581b1bd1cc7b8bc0dbe6f8ea87fd6f4ee9c34b4c9`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning/rviz/planning_visualization.rviz`: `94501ed0eba996156d1c0ac12a3113e2d272b01cea72fb5b1bdde5276d890005`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning/setup.py`: `8f030ae5e3c2b25599bae884e94575912cffe1f9f2afa4b1475b0979de1e6e51`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning/package.xml`: `b21e711bf10f402d1d62b347c63e1bc2ba46bb88e83a179b05014c49a43a1390`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning/test/unit/test_pp04_planning_request.py`: `655567b7006260f04e928142ffe95663f0dd0d3716580e3f30c8a98e07cc96ca`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/test/unit/test_pp04_start_lanelet_matcher.py`: `ba07c8701048eb954e6909edc09c4ee49eeaac003d45e6cf24496f66bcfebb54`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/test/unit/test_pp04_global_route_search.py`: `e7c73cdf10b90058d938bb24833be385675e01f0153022f72698b78b4aba38e2`
- `/home/duyhoang/Automated-Valet-Parking/simulation/maps/avp_parking_v1/avp_parking_v1.osm`: `0c4136f70b76b74298aa9ff99ece7c126b84361da3982c55d39ab3652497f567`
- `/home/duyhoang/Automated-Valet-Parking/simulation/maps/avp_parking_v1/scenarios/default.yaml`: `3552e45f91bb35a1853173fd1319a68786707cef26125240247c311ac06eb4af`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning/avp_planning/nodes/map_visualization_node.py`: `5d4735185cbb3e17fe271a13f5c0ec54c82b38958ea4673b72fafaea0bcec3b6`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/global_planner/global_route_planner.py`: `2fdb8474d2ce3f2ea501c6cd371b14b72559f0b7c95747ce228a6fa162ef854e`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/global_planner/road_path_planner.py`: `ca235767d1796d7c762e841591ae36541573d81baeec952f55ebf2e861b21cec`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/parking_planner.py`: `0f82622df3be1b607585f09fd912c5d0d5b7419539f5fdb2219e3b3e0a24c0bb`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/parking_planner/transition_pose_generator.py`: `7fea1d10f4c73b3a027a86736c10dbabe55d715e41fb0398b1347cc7539acfdc`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/planning/planning_pipeline.py`: `78e1df3f916f25625f63d2468640558033fa13265dc29aa405d36a3d2e6c8a92`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/avp_planning_core/validation/path_validator.py`: `e1c71f267042ad427638aeab0417912e2898e74eb81e862fd5541bf47c46ae02`
- `/home/duyhoang/Automated-Valet-Parking/ros2_ws/src/avp_planning_core/test/unit/test_planning_pipeline.py`: `fc00ab6101e83692214e4bc302649dad3e818c055ba398a3c8adf72d11a7508d`
- `/home/duyhoang/avp_planning_evidence/planning_request_tests_X28uUWhQ/planning_request_tests.xml`: `d4984fedae51c0870ac708b7ac9e5eab2e12bedf6817821ba37bdb9caaa41dd4`
- `/home/duyhoang/avp_planning_evidence/planning_request_tests_X28uUWhQ/pytest_output.log`: `1683ef556022ef7ac5a675148daff9d2484dcaf4cdb9007e5aa0623d9f6c166e`
- `/home/duyhoang/avp_planning_evidence/start_lanelet_correction_452lANWu/correction.json`: `0f35fa932346860aa9a4414ff89d5b22c98ce8ee940c8cfd60729cf9df8c7d21`
- `/home/duyhoang/avp_planning_evidence/start_lanelet_correction_452lANWu/start_lanelet_tests.xml`: `4132bc0fa58b56ffb01457b79f997ed52f596e2f5d12576cefb9f3f044d16a61`
- `/home/duyhoang/avp_planning_evidence/start_lanelet_correction_452lANWu/pytest_output.log`: `d7331e88d67698ab045098edbb4386879aa1fb70ae6df4a6e7fd3ef00c2ff335`
- `/home/duyhoang/avp_planning_evidence/global_route_tests_yKEkzq5y/global_route_tests.xml`: `7c1bc225aec308ba3f032bd90a05328787bfe0bd02731c0c145532dd90ba934a`
- `/home/duyhoang/avp_planning_evidence/global_route_tests_yKEkzq5y/pytest_output.log`: `0657ca36f2a790b23543d059916376b7d3d9dbece3ec357708b0bab711c06a87`
- `/home/duyhoang/avp_planning_evidence/planning_request_verified_br_n0__c/updated_pipeline_assertion.xml`: `06052c5ded7be899d7f7c247c4baf34f6a1c718d3e6f1cd4365dbbf26a7845f6`
- `/home/duyhoang/avp_planning_evidence/planning_request_verified_br_n0__c/pytest_output.log`: `592117846ad7146ee0338b5e9dc4291662c58103d3e7daa2dfe35a3b1893a271`

## 29.10 Functional and runtime evidence archive

RP-R03, RD-R03 and PV-R03 existing artifacts were read only. Their hashes below
are captured at closure (not independent matches to previously supplied digests).
CSV inventories and JSON outcome, existing build and preview log are reconciled.
The user-provided RViz2 screenshot/session acceptance is recorded; no screenshot
file is manufactured by this script.

- `/home/duyhoang/avp_planning_evidence/reference_path_demo_57c2qgla/demo.json`: `a028647d89cf69d6ee80ef26e91758b26dccb462fcce554bdace0422fe4e01c4`
- `/home/duyhoang/avp_planning_evidence/reference_path_demo_57c2qgla/east_1.csv`: `8eb49ce8620f08866c929c408d06b316415fb048450d9f4ace11f3655375087a`
- `/home/duyhoang/avp_planning_evidence/reference_path_demo_57c2qgla/east_2.csv`: `eebecf86759a00fe9e0198ace3e06eb8a783d72b71f5f049840fcdb9c695caef`
- `/home/duyhoang/avp_planning_evidence/reference_path_demo_57c2qgla/west_1.csv`: `276ba8d9c00b679f6db14155fa9771025b49b38a8a399dc3672e13641623375b`
- `/home/duyhoang/avp_planning_evidence/reference_path_demo_57c2qgla/west_2.csv`: `77377a1e7b7e840091eaa7fb007a234b7c4cb8b0a7df992ac3ff81c81e329919`
- `/home/duyhoang/avp_planning_evidence/road_path_demo_z8122tgk/demo.json`: `8681adcb6521b12432bdf3334a8679a8fcbe9bb2cc4be989944be7cffc97dc70`
- `/home/duyhoang/avp_planning_evidence/road_path_demo_z8122tgk/reference_1.csv`: `8eb49ce8620f08866c929c408d06b316415fb048450d9f4ace11f3655375087a`
- `/home/duyhoang/avp_planning_evidence/road_path_demo_z8122tgk/reference_2.csv`: `eebecf86759a00fe9e0198ace3e06eb8a783d72b71f5f049840fcdb9c695caef`
- `/home/duyhoang/avp_planning_evidence/road_path_demo_z8122tgk/transitions.csv`: `a261f65d816733ece07a583c27f6821ad0f9e9af151b294e8e0d3bbda3bbde97`
- `/home/duyhoang/avp_planning_evidence/road_path_demo_z8122tgk/road_path.csv`: `1f075ea1aef42b7d78dae354af07a0d87dc25bc6cca9146d35b29eb5a6538641`
- `/home/duyhoang/avp_planning_evidence/road_path_demo_z8122tgk/goal.csv`: `ce8fb3b35bb59580bf114f1e9e96d3332b7e08532e2d669d878cf0be8ddc9bb8`
- `/home/duyhoang/avp_planning_evidence/planning_visualization_build_wE9EgSGH/build_output.log`: `9fd5c524a56bdb97705fc4f646e1120ac51c56cf524b4b7df9a89d7252081175`
- `/home/duyhoang/avp_planning_evidence/planning_visualization_runtime_9tjTE8LC/launch_output.log`: `da10a1f711eea1557e5828b054434dbff3f09706ac2b6f34f32848eb5af9c4a0`

Closure checkpoint: `/home/duyhoang/avp_planning_evidence/pp04_closure_cyyid3q1/pp04_closure.json`
SHA256: `5c6a7049c5dfecf50bcbee1e32dc0a9a51c06aa8adf62db3988ab57c20fe6c64`

## 29.11 Issues and deferred scopes

- MI-I01: RESOLVED, PP04.01 formal approval recorded.
- LM-I01: RESOLVED, PP04.02 formal approval recorded; original failed run preserved.
- CM-I02: PlanningRequest binding resolved; broader vehicle/lifecycle scope unchanged.
- CM-I03: validation context binding still deferred where not completed.
- RA-I02 and other earlier unresolved issues remain as previously recorded; no implicit closure.
- Full kinematics, general connector, continuous collision/motion validation,
  shared budget, Hybrid A*, Reeds-Shepp, parking maneuver and final publication
  validity gate remain roadmap items.

## 29.12 Runtime and verification limitations

- Scope is a simulation/visualization PoC, not a certified vehicle trajectory or physical vehicle control.
- Routing uses directed Lanelet2 topology; no unsupported cross-direction route is invented.
- Reference path follows sampled centerline geometry (nominal maximum spacing 0.25 m); no curvature-continuous smoothing guarantee.
- Road path in this demonstration is a straight centerline-aligned segment; general off-center connector and motion feasibility remain deferred.
- Transition candidates are ranked geometric/discrete-footprint previews, not certified parking maneuvers. The 40 entries include candidates from overlapping route alternatives.
- Preview footprint checks are discrete only; continuous_collision_certified=False. Production kinematics, collision/motion checking and shared planning budget remain later milestones.
- Startup preview and RViz2 display were observed; no automatic replan, per-namespace toggle recovery, long-duration operation or executable path publication acceptance claimed.
- Forward parking P03 is the integrated scenario; no Hybrid A*, Reeds-Shepp, full parking path, reverse parking, unparking or vehicle motion executed in PP04.
- Manual PoC vehicle state and existing mission/lifecycle limitations remain. Earlier open issues are not implicitly closed.
- No combined 1900-item regression, new full baseline, or complete prototype-to-persistent assertion traceability claim.

## 29.13 Closure disposition and PP05 handoff

PP04.01–PP04.06 CLOSED by user approvals. PP04.07 closure review complete
subject to final formal approval; PP04 final approval PENDING.
Next proposed phase: PP05 Vehicle Kinematics & Collision Checking, reusing
the approved map repository, footprint geometry, request, route/reference
and road path. Prioritize production vehicle kinematics and collision/motion
checking for the simulation; no PP05 implementation is started here.
No tests or build reexecuted. Existing evidence preserved.


# 30. PP05 - Vehicle Kinematics & Collision Checking Closure Review

## 30.1 Approval and scope
PP04 final formal approval was granted in chat. PP05.01–PP05.03 completed their functional demonstrations; PP05.04 runtime and visual acceptance are recorded. User agreed to proceed with CI-R04. Final PP05 formal approval remains pending.

## 30.2 Kinematic Bicycle
Production: `kinematic_bicycle.py`. Rear-axle pose, signed arc distance and constant steering; exact arc propagation with a straight/tiny-curvature limit. Wheelbase 2.79 m; steering limit 0.7 rad. Six forward/reverse/curved/tiny-steering demonstrations reused; no vehicle dynamics claim.

## 30.3 Collision geometry
Production: `collision_geometry.py`. Authorized road/maneuver/target parking union: approximately 482 m² in default P03 scenario; four static physical obstacles. Ego safety footprint containment and obstacle contact rejection; valid start and P03 goal, rejected occupied P02, unauthorized P01 and outside-map poses. Prior road CSV 42/42 discrete poses valid. Discrete checks alone do not certify motion.

## 30.4 Continuous collision checking
Production: `continuous_collision_checker.py`. Conservative expanded rectangular footprint, adaptive subdivision depth 12, maximum 100000 intervals per motion, nominal step 0.05 m. Approved road and forward/reverse curved motions valid. Outside, between-endpoint synthetic obstacle, inconsistent path and resource-limit cases fail closed. No dynamic-obstacle claim.

## 30.5 ROS2 integration
Additive `continuous_playback_node.py` and `continuous_visualization.launch.py`; only authorized setup.py console entry added. PP04 preview, map, scenario, original launch/RViz, package.xml and algorithm sources retained. Isolated build 2/2 successful; reused, not rebuilt at closure.

## 30.6 Default P03 demonstration
Route 101 -> 102 -> 103, 40 transition candidates, selected 101-102-103:20. Road Path 10 m, 42 poses, transition (14.0, 8.000000203, ~0 rad). Continuous static road check PASS. RViz2 shows the green road path, ego and static obstacles. P03 parking goal is not executed.

## 30.7 Playback and state separation
Configured 1 m/s, 10 Hz, 3 s delay; observed log wait 3.062 s and travel 10.000 s. End pose is transition, speed zero. Log reports planning input unchanged. Visualization only.

## 30.8 CI-I01 invalidation
Dedicated playback node does not commit simulated poses to planning input. New accepted initial pose clears the previous preview and playback state. After-completion RViz2 screenshots show the new pose and cleared road/goal/transition markers. Invalidation log found in archived runtime: True. Screenshot observation is from chat, not independently hashed in WSL. Mid-motion invalidation was not separately demonstrated. CI-I01 disposition: resolved for the implemented PoC scope, pending final approval.

## 30.9 Historical persistent inventory
PP04 closure inventory retained: 1900 pytest items / 49 modules, historical separate runs. PP05 adds zero persistent pytest items and zero modules. Functional demos and RViz2 observations are separate from this inventory. Closure does not rerun regressions or build.

## 30.10 Evidence and fingerprints
Historical checkpoint references and matching source/input fingerprints are recorded in the new JSON. Existing build and runtime logs have newly captured hashes, not previously independently matched. Original PP04 handoff retained byte-for-byte. Authorized setup.py before/after snapshots preserved.

- Checkpoint: `/home/duyhoang/avp_planning_evidence/pp05_closure_5_wdapu0/pp05_closure.json`
- SHA256: `ae07bd698cd6383a43e300429d831d69bdda74a29e63e1f5d104d55ecaddc0e7`
- Previous handoff SHA256: `e8238a0996e5c034da1aaa7058f227763b3c4c21e8914176a71db41521d42251`
- Runtime evidence: `/home/duyhoang/avp_planning_evidence/pp05_integrated_runtime_rD17vvHQ`
- Build evidence: `/home/duyhoang/avp_planning_evidence/pp05_integrated_build_jlgLqj6Z`

## 30.11 Remaining limitations and issues
- Simulation-only; no physical vehicle safety, actuator control, trajectory tracking or full parking certification.
- Static-scene conservative envelope for constant-steering arcs; bounded subdivision and floating-point geometry can reject feasible motion.
- A witnessed invalid pose is not an exact first-contact time; kinematic residual envelope is not a planned connector.
- Playback uses a separate derived pose at configured 1 m/s and 10 Hz; input snapshot remains the planning snapshot. Actual timer rate was not independently measured.
- Post-completion invalidation observed in RViz2 screenshots supplied in chat; mid-motion invalidation not separately demonstrated. No auto-replan.
- PP05 demonstrates only road travel to Transition Pose; no Hybrid A*, Reeds-Shepp, parking/unparking or full pipeline.
- No combined regression or new pytest items; previous inventory is historical separate-run evidence.
- Prior open issues remain unchanged unless explicitly resolved; static geometry refactors and historical traceability are not implicitly closed.

## 30.12 PP06 handoff
Next: Hybrid A* Search. Reuse concrete KinematicBicycle, ContinuousCollisionChecker, map repository, PlanningRequest, road path and transition candidates; retain request identity and forward-parking PoC scope until later approval. Search implementation and any shared planning-budget work are not performed by this closure.

## 30.13 Closure disposition
CI-R04 evidence verified, pending PP05 Final Formal Approval. No production edits, tests, algorithm reruns, build, or overwritten historical evidence. PP06 has not started.


# 31. PP06 - Hybrid A* Search Closure Review

## 31.1 Approval and scope
PP05 formal approval and HA-D01–HA-D08 design approval are recorded in the fingerprint-matched HA-R02 checkpoint from chat. PP06 demonstrates the forward-only Hybrid A* search engine on controlled reachable targets; full P03 parking is unresolved. HA-R05 runtime output and final screenshot supplied by the user support a limited-scope demonstration review. PP06 final formal approval is pending.

## 31.2 Search state and motion primitives
Added `motion_primitive.py` and `search_state.py`. Continuous rear-axle poses, 72 heading bins, 0.25 m XY resolution, 0.5 m forward primitives, five steering samples (+0.70, +0.35, 0, -0.35, -0.70 rad). The approved transition (14.0, 8.000000203, ~0 rad) has root key (56, 32, 0). HA-R02 produced five individually continuous-valid arcs. No reverse expansion or full parking conclusion.

## 31.3 Shared planning budget
Added `shared_planning_budget.py`. One request-wide deadline and shared iteration count for candidate retries. Overall timeout 15 s, local search window 10 s, maximum 100000 iterations. Virtual-clock demo verified shared remaining time, iteration exhaustion and cooperative cancellation. No hard real-time preemption.

## 31.4 Heuristic and path reconstruction
Initial `hybrid_astar_planner.py` contains arc-length cost and Euclidean goal-region lower bound max(0, distance - position tolerance). Position tolerance 0.10 m. HA-R04 appended the concrete engine while preserving the exact earlier file prefix. Search uses continuous-collision-checked kinematic primitives, discretized keys, priority queue, parent-linked reconstruction and final continuous path check before returning a successful path. Effective Reeds-Shepp flags false; approved configuration files unchanged.

## 31.5 Controlled reachable goals
| Case | Length (m) | Poses | Expanded | Search (s) | Position error (m) | Yaw error (deg) |
|---|---:|---:|---:|---:|---:|---:|
| straight_2m | 2.000 | 5 | 4 | 0.095 | 0.000000 | 0.000000 |
| curved_1m | 1.000 | 3 | 2 | 0.043 | 0.047764 | 1.152399 |

Both paths returned SUCCESS with continuous static path checks recorded. These independent controlled goals are not the final P03 parking target. No partial path returned for default P03 timeout.

## 31.6 Default P03 search
Default transition x=14.0 m, road y≈8.0 m, yaw≈0; actual rear-axle P03 goal (15.500000107, 15.655000431, π/2). HA-R04 expanded 1306 states in approximately 10.001 s and timed out. No claim of P03 infeasibility or successful parking.

## 31.7 Focused transition candidate experiment
HA-R04.1 retained the same map, configuration, production algorithms and safety policy. A diagnostic quarter-turn start x≈12.187595 m was used only to prioritize candidate exploration; not a production ranking policy. 25 unique candidates observed in the submitted terminal output; up to three tried using a common 10 s window, nominal 3 s cooperative per-attempt cap.

| Candidate | X (m) | Expanded | Time (s) | Result |
|---|---:|---:|---:|---|
| 101-102:16 | 12.000000 | 346 | 3.004 | TIMED_OUT |
| 101-102:15 | 11.500000 | 312 | 3.005 | TIMED_OUT |
| 101-102:14 | 11.000000 | 67 | 3.297 | TIMED_OUT |

Total 725 expanded; common budget remaining ≈0.468 s. The third call exceeded the nominal local cap because cancellation is cooperative. No successful P03 path, not proof of infeasibility. This experiment is not an exhaustive candidate search.

## 31.8 RViz2 demonstration
HA-R05 replayed the exact SHA256-matched HA-R04 CSV trajectories using production KinematicBicycle interpolation and existing map/vehicle marker builders. Both independent cases completed: straight 2 m and curved 1 m, with explicit reset between cases. Playback settings 1 m/s, 10 Hz and 3 s delay. The existing RViz configuration was reused directly from source. No search rerun, new production ROS node, workspace build or change to planning input. The user screenshot shows Global Status OK, curved_1m COMPLETE, map, car orientation, and P03 NO PATH WITHIN BUDGET. Screenshot observation is from chat, not independently hashed on WSL.

## 31.9 Historical inventory and preservation
Retain 1900 historical pytest items / 49 modules, accumulated across separate runs. PP06 adds zero pytest items/modules; functional demonstrations and RViz observation are separate. The HA-R03 planner source snapshot and append-only HA-R04 transition are confirmed. PP05 handoff is preserved byte-for-byte. All matched inputs and checkpoints listed in the closure JSON.

## 31.10 Evidence
- Closure checkpoint: `/home/duyhoang/avp_planning_evidence/pp06_closure_wc0i8nya/pp06_closure.json`
- SHA256: `6cc1594f911c8ce18fa00dc2108d3a2a689f8b89117b2a8749cabece7bab8a09`
- Previous handoff SHA256: `1baab05a83ebe3b5e054741237dc3831a4555a77832e96cb9fdf089374e4c9a0`
- HA-R04: `/home/duyhoang/avp_planning_evidence/hybrid_astar_search_ku4bwk_b/hybrid_astar_search_verified.json`
- HA-R04.1: `/home/duyhoang/avp_planning_evidence/hybrid_transition_demo_8rhgiwmu/p03_transition_demo.json`
- HA-R05: `/home/duyhoang/avp_planning_evidence/hybrid_rviz_demo_3zgkkbjy/hybrid_rviz_demo.json`

## 31.11 Open issue and runtime limitations
Proposed issue HA-I01: P03 forward parking path not found within scoped budget. OPEN; carry to PP07 for analytic connection/heuristic development, and later integration if needed. Not a blanket resolution or assurance that Reeds-Shepp will solve the scenario.

- Forward-only fixed-length 0.5 m motion primitives and discretized SE(2) search; no global optimality or completeness guarantee.
- Euclidean goal-region heuristic and arc-length cost; Reeds-Shepp heuristic and analytic expansion disabled locally, deferred to PP07.
- P03 not solved: default transition and three focused candidate attempts timed out. This is not proof of infeasibility.
- Shared budget and local caps are cooperative rather than hard real-time. The third 3 s attempt took 3.297 s; shared window remained positive at 0.468 s.
- HA-R05 replays two existing independent controlled paths, with no final parking path, no continuous road/parking merger, no final pipeline validation or complete mission publication.
- No physical vehicle control, dynamic obstacle validation, reverse parking, unparking or certification for real vehicles.
- Configured playback speed/rate/delay are 1 m/s, 10 Hz and 3 s; no independent timing measurement or auto-replan/state lifecycle demonstration in HA-R05.
- No new persistent pytest items, combined regression, build or regression baseline. Earlier unresolved issues remain unless explicitly closed.

## 31.12 PP07 handoff
Proposed next phase: Reeds-Shepp heuristic / analytic expansion. Preserve the forward-parking mission policy unless explicitly approved otherwise; reverse-capable mathematical connectors are not automatically approved executable maneuvers. Reuse shared budget, production search and continuous collision checking. Demonstrate numerically and integrate with Hybrid A*, then review actual P03 feasibility. Full end-to-end parking validation remains downstream.

## 31.13 Closure disposition
PP06 limited-scope closure evidence ready for formal approval. HA-R02–HA-R05 controlled demonstrations verified from existing evidence; P03 TIMEOUT remains an open limitation. PP06 final formal approval PENDING. No production edits, searches, tests, build, or overwritten historical evidence in this closure. PP07 not started by this script.
