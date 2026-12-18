# Getting Started

**Robo Cloud Studio** runs directly in a modern browser (Chrome, Edge, Firefox) with no installation required.
An optional Node.js server adds the RoboDK-compatible Python / TCP API, CPython script execution, live robot
drivers (UR, ABB RWS, KUKA KVP, ROS 2), VDA 5050 over MQTT and vision inference endpoints.

## Running from source

Requirements: **Node.js 20+**.

```bash
npm install
npm run dev          # http://localhost:5173
```

Optional query parameters:

- `?demo=tutorial | orchard | pickplace | packing | welding | greenhouse | verticalbot` — load a ready-made station.
- `?server=ws://localhost:20500` — connect the browser tab to the local studio API server.

Switch the UI language at any time via **View › Language** (English / Русский).

## Running with the Python API server

```bash
# Terminal 1 — start the WebSocket / HTTP / TCP API server
npm run server

# Terminal 2 — run a RoboDK-compatible Python script against the studio
PYTHONPATH=python python python/examples/hello_studio.py
```

Open `http://localhost:5173/?server=ws://localhost:20500` in the browser to watch API calls drive the 3D scene live.
Without a browser tab connected, the server executes scripts against its own headless station.

## Opening projects from other simulators

Drag and drop files (or a whole project folder) directly onto the 3D viewport, or use **File › Open…**:

- **RoboDK**: `.rdk`, `.robot`, `.tool`, `.sld` (decoded natively in the browser without requiring a RoboDK licence).
- **Visual Components / KUKA.Sim Pro**: `.vcmx`, `.vcm`, `.3ds` (native VCMD `layout.rsc` / `component.rsc` parser, embedded `component.vcm` archives, binary `.3ds` meshes with materials, and articulated robot reconstruction).
- **Webots**: `.wbt`, `.proto`, or a full lab folder (`worlds/`, `protos/`, `meshes/`, including saved-simulation `hidden` fields).
- **ROS / CAD**: `.urdf`, `.xacro`, `.stl`, `.obj`, `.dae`, `.glb`, `.gltf`, `.step`, `.stp`.
- **Robot & NC programs**: KRL (`.src`/`.dat`), RAPID (`.mod`/`.prg`), Fanuc TP (`.ls`), URScript (`.script`), G-code (`.nc`/`.gcode`).

## Packaging a standalone student bundle

To build a self-contained ZIP archive (`release/robo-cloud-studio-student.zip`) that students can unpack and launch
with a double click (`Start-Studio.bat` / `Start-With-Python-API.bat` on Windows, `start-studio.sh` /
`start-with-api.sh` on macOS/Linux) without running `npm install`:

```bash
npm run pack:student
```

## Verification commands

```bash
npm run typecheck    # TypeScript check
npm test             # unit & integration test suite (Vitest)
npm run build        # production browser build in dist/
npm run build:server # bundled Node server in dist-server/
npm run scenarios    # 45 demo scenarios -> docs/scenario-results.md
```
