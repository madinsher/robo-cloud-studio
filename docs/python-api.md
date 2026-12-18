# Python API (RoboDK drop-in)

Robo Cloud Studio supports running Python control scripts in three modes:

1. **In-browser via Pyodide** (`src/api/runner_pyodide.ts`) — executes station Python programs (`ITEM_TYPE_PROGRAM_PYTHON`)
   and RoboDK Python post processors directly in the browser with no server required.
2. **Server-side CPython** (`src/api/runner_cpython.ts`) — executes station Python programs on the local Node server's
   Python interpreter with full filesystem and third-party package access.
3. **External Python client (RoboDK drop-in)** — `python/robodk` provides `robodk.robolink` and `robodk.robomath`
   modules that talk to the running studio server over WebSocket. Put `python/` first on `PYTHONPATH` and existing
   RoboDK scripts run against the studio (live in the browser when a tab is connected, headless otherwise).

```bash
npm run server                                   # ws://localhost:20500
# open http://localhost:5173/?server=ws://localhost:20500 to see API calls live (optional)
PYTHONPATH=python python python/examples/hello_studio.py
```

Environment: `STUDIO_URL=ws://host:20500` overrides the default (`Robolink(robodk_ip, port)` arguments are honoured).
No third-party dependency is required (`websocket-client` is used when installed).

## Example

```python
from robodk.robolink import *
from robodk.robomath import *

RDK = Robolink()
robot = RDK.Item('', ITEM_TYPE_ROBOT) or RDK.AddRobot('UR10e')
frame = RDK.AddFrame('Work frame')
frame.setPose(transl(600, 0, 300))
robot.setPoseFrame(frame)
tool = robot.AddTool(transl(0, 0, 120), 'Gripper')
robot.setPoseTool(tool)

prog = RDK.AddProgram('Pick', robot)
prog.setSpeed(300, 60)
home = RDK.AddTarget('Home', frame, robot); home.setAsJointTarget()
prog.MoveJ(home)
p = robot.Pose()
for i, (dx, dy) in enumerate([(0, 0), (150, 0), (150, 150), (0, 150)]):
    t = RDK.AddTarget('P%d' % i, frame, robot)
    t.setPose(p * transl(dx, dy, 0))
    prog.MoveL(t)
prog.setDO('Gripper', 1)
prog.RunInstruction('Done', INSTRUCTION_SHOW_MESSAGE)

valid, seconds, mm, ratio, msg = prog.Update()
ok, log, transfer_ok = prog.MakeProgram('C:/Temp', RUNMODE_MAKE_ROBOTPROG, 'ABB_RAPID_IRC5')   # writes C:/Temp/Pick.mod
print(log)
```

The legacy imports of older RoboDK scripts work too (`from robolink import *`, `from robodk import *`). Every
official constant, exception class and method signature is generated from RoboDK's own `robolink.py`
(`python/robodk/_generate_api.py`), so values such as `ROBOTCOM_*`, `MAKE_ROBOT_*`, `SPRAY_*` match RoboDK.
Transports, station Python programs, the RoboDK binary protocol (official `robodk` package unmodified) and the
Library compatibility results: `docs/api.md`.

## Studio extensions

- `RDK.AddRobot(name_or_library_id)` — add a robot from the built-in library (`UR5e`, `KUKA_KR6_R900`, …).
- `RDK.AddMobileRobot(name)` — add a mobile robot item.
- `RDK.App(path, *args)` — call an application function, e.g. `RDK.App('startWorld')`, `RDK.App('pauseWorld')`,
  `RDK.App('fleetManager', fleet_item)` (returns the manager; use `RDK.App('fleets.get', id)`), when a browser
  session is attached.
- Item type constants above 100 identify studio items: `ITEM_TYPE_MOBILE_ROBOT = 100`, components 101,
  fleets 102, maps 103, fields 104, missions 105.

## Exporting a real RoboDK station

Run `python/rdk_export.py` from RoboDK (Tools › Run Script). It writes `<station>.vbstation` plus STL meshes;
open the file in the studio. Robots are reconstructed from DH tables when available, otherwise matched to the
library by name; programs are rebuilt from the instruction list.

## Protocol

JSON-RPC over WebSocket. Request: `{"id": 1, "method": "MoveJ", "target": "<item id>", "params": [...]}`.
Items serialise as `{"$item": id, "name": ..., "type": ...}` (`"$item": null` = invalid item: calls on it raise
`InputError`), poses as `{"$pose": [[r0],[r1],[r2],[r3]]}` (row-major), other matrices as `{"$mat": rows}`, binary
data as `{"$bytes": base64}`; lists and dicts are decoded recursively. A request without `target` is a Robolink call.
Responses: `{"id": 1, "result": ...}` or `{"id": 1, "error": "message"}`. See `src/api/rpc.ts`.

## Running on the real robot (drivers)

The studio server hosts robot drivers (like RoboDK's drivers): `UR` (URScript over TCP 30002 + real-time joint
feedback on 30003), `ABB_RWS` (Robot Web Services over HTTP), `KUKA_KVP` (KUKAVARPROXY variables), `ROS2` (rosbridge + ros2_control joint trajectory controller, for any robot with a ROS 2 driver). From Python:

```python
RDK.setRunMode(RUNMODE_RUN_ROBOT)
robot.Connect('192.168.1.10', driver='UR')   # driver inferred from the robot name when omitted
robot.MoveJ(home)                             # simulated first, then sent to the controller and awaited
robot.setDO('1', True)
print(RDK.Driver('state', robot=robot.Name()))
```

Other languages: the server also listens on `port + 1` (20501) with newline-delimited JSON (relayed to the browser
like the WebSocket), used by the C# (`clients/csharp`), C++ (`clients/cpp`, Winsock or BSD sockets) and MATLAB
(`clients/matlab`) clients. With `STUDIO_RDK_PORT` set the server also speaks RoboDK's binary API protocol, so the
official RoboDK Python package and RoboDK's own C#/C++/MATLAB APIs connect unmodified (`docs/api.md`).
