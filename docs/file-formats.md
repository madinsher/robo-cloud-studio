# File formats

| Extension | Direction | Description |
|---|---|---|
| `.vbstation` / `.json` | open/save | Native station: serialized item tree + every mesh the tree references (geometry, colliders, robot links), self-contained: STL/OBJ/DAE as their original bytes (base64, with their parse scale), parsed-only geometry (RoboDK binary import, glTF, STEP/IGES, zip containers, API shapes) as packed `MeshData`; assets nobody references are not written. A saved imported station reopens in a fresh page with every mesh (`src/io/station-file.ts`, `tests/ui_station_file.test.ts`, e2e) |
| Webots project (`.wbt`, `.proto`, folder) | import | `File › Open folder…`, the file picker or a drag-and-drop of the folder: the whole project (worlds/, protos/, meshes/) goes to the native Webots importer (incl. saved-simulation `hidden` fields, JS template PROTOs, PBR materials, colliders, mobile & arm decomposition) and opens as a station |
| ROS package (folder with `package.xml`) | import | `File › Open folder…` or a drag-and-drop of the package folder: the package importer (launch / xacro / meshes) adds the robot to the open station in one undo step |
| `.urdf`, `.xacro` | import | Robots via built-in URDF/xacro processor (properties, macros, includes, if/unless, math, quoted literals). Meshes referenced by `package://` are resolved by file name from dropped STL/DAE files, or downloaded automatically when the package belongs to a known GitHub repository (see *Online robot library*) |
| `.stl` | import | Binary/ASCII meshes (mm). Also used as robot link meshes |
| `.obj` | import | Wavefront meshes (triangulated on load) |
| `.3ds` | import | Binary Autodesk 3D Studio meshes with material colours and opacity (`src/io/mesh/3ds.ts`); also used internally inside Visual Components / KUKA.Sim `.vcmx` / `.vcm` archives |
| `.glb`, `.gltf` | import/export | glTF 2.0: import flattens all meshes into one object (m → mm, Y-up → Z-up); export static scene (`Tools › Export scene as glTF`) or **animated** program simulation with keyframes on every link/tool/object for Blender (`Tools › Export animation as glTF`) |
| `.vcmx`, `.vcm` | import (native) | Visual Components / KUKA.Sim Pro layouts and components: native VCMD parser (`layout.rsc` / `component.rsc`), embedded `component.vcm` indexed by `VcId`, binary `.3ds` meshes with materials, feature transforms/switches/primitives, and articulated robot reconstruction (`Robot` with FK/IK and `MoveJ`/`MoveL` simulation; see `docs/interop.md`) |
| `.zip` | import (best effort) | Generic CAD/simulation zip bundles: standard meshes (STL/OBJ/DAE/glTF) are loaded and XML/JSON metadata scanned for names, transforms and joint hints (Webots `.wbt` and ROS `package.xml` zips route to their native importers) |
| URDF package (`.zip`) | export | `File › Export URDF package`: robot or whole station as `urdf/*.urdf` + `meshes/*.stl` (metres) + `package.xml` for ROS 2, Gazebo, MoveIt, Blender (Phobos) |
| `.py` (RoboDK post) | import | `Program › Import RoboDK post processors`: RoboDK source posts run in the browser (Pyodide, official robomath/robofileio, headless robodialogs); RoboDK's compiled posts run on the studio server with RoboDK's Python (`POST /posts/native/run`) |
| `.dae` | import | COLLADA meshes (triangles/polylist/polygons/tristrips, node transforms, `<unit>` scale, Y-up → Z-up). Standalone imports are converted to mm; URDF link meshes are kept in metres and scaled by the visual |
| `.dh` / `.json` with `dh` | import/export | Robot from a standard DH table: `theta, d, a, alpha, lower, upper[, prismatic, home]` per joint (mm/deg) |
| `.rdk`, `.robot`, `.tool`, `.sld` | import (native) | Native binary RoboDK decoder (`src/io/robodk/rdk_container.ts`, verified on all 107 RoboDK Library files without a RoboDK licence): frames, robots, tools, targets, programs, Python programs, objects with curves/points, meshes and collision maps. Optional lossless re-save through a local RoboDK installation (`python/rdk2vbs.py`, `POST /convert/rdk`) is also supported |
| `.src` / `.dat` | import/export | KUKA KRL |
| `.mod` / `.prg` | import/export | ABB RAPID |
| `.ls` | import/export | Fanuc TP (ASCII) |
| `.script` | import/export | Universal Robots URScript |
| `.JBI` | export | Yaskawa INFORM |
| `.pgx` | export | Stäubli VAL3 |
| `.drl` | export | Doosan DRL |
| `.py` | export | Mecademic Python, RoboDK API script (program or whole station), ROS 2 rclpy node |
| `.nc`, `.gcode`, `.ngc`, `.tap`, `.cnc`, `.gco` | import | NC / G-code (mm or inch, G0/G1/G2/G3, planes, F feeds, M3/M5 spindle, T tool changes, E extrusion for 3D printing) → object with rapid/cut curves + metadata; `Robot › Robot machining project` turns it into a program (speeds from feeds, spindle/extruder IO, approach/retract) |
| `.csv` / `.txt` | import/export | Targets (X,Y,Z,Rx,Ry,Rz[,joints]) in RoboDK / KUKA / Fanuc conventions; generic program CSV |
| `.json` | export | Program JSON (poses, quaternions, joints) and ROS 2 JointTrajectory |
| `.geojson` | import/export | Field boundaries (WGS84) → local mm polygons around a computed origin |
| `.png` | export | Viewport screenshot |

## Online robot library

`Add › Robot from online library (ROS-Industrial)…` downloads a robot description straight from GitHub
(`raw.githubusercontent.com`, CORS-enabled) and builds it in the browser:

1. the top-level xacro is fetched, `xacro:include` targets (`$(find pkg)/…`, `package://…`, relative paths) are
   resolved to the repository that hosts the package and fetched recursively — including includes whose file
   name is only known after macro expansion (the expansion is re-run until no include is missing);
2. the URDF is expanded with the built-in xacro processor and turned into a serial chain ending at the
   ROS-Industrial `tool0` frame (or `flange` / `tool_frame`), so the flange matches the vendor controller;
3. the visual meshes (`.stl`, `.dae`, `.obj`) are downloaded in parallel and registered under their
   `package://` URIs; COLLADA files keep their metre units.

Catalogue (`ONLINE_ROBOT_LIBRARY`, 91 robots): Fanuc (LR Mate 200i…200iD, M‑6iB, M‑10iA, M‑16iB, M‑20iA/iB,
M‑430iA, CR‑7iA, CR‑35iA, M‑710iC, M‑900iA/iB, R‑1000iA, R‑2000iC), ABB (IRB 120, 2400, 4400L, 5400, 6600, 6640),
KUKA (KR 3, KR 5 arc, KR 6/10 Agilus, KR 16, KR 120/150/210, LBR iiwa 14), Yaskawa Motoman (GP4…GP200R, HC10/HC20,
MH5…MH110, MA2010, SIA5/10/20), Stäubli (TX60, TX90, TX2‑60/90/90L, RX160), Universal Robots (UR3/5/10, UR3e/5e/10e),
Franka Emika Panda, Kinova Gen3 (6/7 axes) and Gen3 lite, Doosan (M0609…M1509, A0509/A0912, H2017/H2515).
Sources: `ros-industrial/{fanuc,abb,kuka_experimental,motoman,staubli_experimental,staubli,universal_robot}`,
`frankaemika/franka_ros`, `Kinovarobotics/ros_kortex`, `doosan-robotics/doosan-robot` (BSD/Apache licences).

The same resolver (`resolvePackageUri`) is used when a URDF dropped onto the viewport references
`package://` meshes of a known package — the missing meshes are fetched automatically.
Programmatic use: `fetchOnlineRobot(id, { assets })`, `fetchRobotFromUrl(url, …)` for any xacro/URDF URL.
