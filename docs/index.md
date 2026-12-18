# Robo Cloud Studio documentation

**Robo Cloud Studio** is a browser-native platform for robot simulation, offline programming, and perception /
navigation / control engineering — in the class of **RoboDK**, **Visual Components / KUKA.Sim Pro** and **Webots**,
extended to **mobile robotics, fleets (VDA 5050), and agricultural robotics**. It runs in any modern browser without
installation and opens native projects from **RoboDK** (`.rdk`, `.robot`, `.tool`, `.sld`), **Visual Components /
KUKA.Sim Pro** (`.vcmx`, `.vcm`, `.3ds`), **Webots** (`.wbt`, `.proto`), and **ROS / ROS 2** (`.urdf`, `.xacro`).

Every page in this manual is built directly from the `docs/` folder of the
[madinsher/robo-cloud-studio](https://github.com/madinsher/robo-cloud-studio) repository and published on Read the Docs
(`https://robo-cloud-studio.readthedocs.io`).

```{admonition} Quick links
:class: tip
- New here? Start with {doc}`getting-started` and {doc}`architecture`.
- Opening projects from RoboDK, KUKA.Sim / Visual Components, Webots, ROS or Blender? See {doc}`file-formats`, {doc}`interop`, and {doc}`webots`.
- Scripting the studio in Python (Pyodide in-browser, CPython server, or external RoboDK drop-in client)? See {doc}`python-api` and {doc}`api`.
- Working with control design, machine vision, mobile fleets (VDA 5050) or agricultural robotics? See {doc}`control`, {doc}`vision`, {doc}`fleet-vda5050`, and {doc}`agriculture`.
```

```{toctree}
:maxdepth: 2
:caption: Overview & Core

getting-started
architecture
file-formats
kinematics
simulation
posts
```

```{toctree}
:maxdepth: 2
:caption: Interoperability & Simulators

interop
webots
ros
robodk-compatibility
robodk-coverage
robodk-file-format
robodk-library-compat
robodk-library-sim
```

```{toctree}
:maxdepth: 2
:caption: API & Python Scripting

python-api
api
```

```{toctree}
:maxdepth: 2
:caption: Control, Vision, Fleets & Agriculture

control
vision
fleet-vda5050
agriculture
murka-agro
murka-retail
```

```{toctree}
:maxdepth: 2
:caption: Verification & Reports

scenario-results
test-report
demo-simulation-fixes
```
