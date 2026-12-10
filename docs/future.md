# MMR ROS Graph — Future Roadmap & Remaining Work

Backlog of remaining verification tasks, feature additions, and polish items identified during team review.

---

## Priority Overview

| Priority | Item | Area |
| --- | --- | --- |
| **Done** | UI **Export YAML** button (`ros__parameters` dump from browser) | Parameters / Config |
| **P0** | Automated browser UI tests (Playwright / headless DOM gestures) | Verification |
| **P0** | Real Windows 10/11 & multi-host DDS (`ROS_LOCALHOST_ONLY=0`) verification | Verification |
| **P1** | Collapsible namespace groups & SVG export of group boxes + node badges | Canvas / UX |
| **P1** | `--host` CLI flag for trackside access to onboard vehicle PC | Networking |
| **P1** | Multi-topic live monitor slots & numeric mini-plot (`rqt_plot` parity) | Telemetry |
| **P2** | TF tree view (`/tf` & `/tf_static`) | Diagnostics |
| **P2** | Optional service caller / action goal / topic publisher (`rqt_service_caller` parity) | Interactive Control |
| **P2** | Split `static/app.js` into ES modules + `ament_*` lint integration | Maintainability |

---

## 1. Verification & Testing Gaps

- **Automated Browser / DOM Interaction Suite**:
  - Current Python unit tests (`test/test_graph.py`, `test/test_backend_and_server.py`) and the Node VM smoke test verify backend logic, HTTP/SSE endpoints, and `filteredGraphData()`/`portMap()` state logic.
  - Remaining: add headless browser tests (e.g., Playwright) covering node/group dragging, pan/zoom, `Ctrl+Space` sidebar slide and resize, `Ctrl+F` search, parameter form submission, and SVG file download.
- **Cross-Platform & Multi-Host Hardware Validation**:
  - **Windows 10/11**: Test native sourced ROS 2 Humble execution (`ros2 run mmr_ros_graph live_graph` / `py -3 live_graph`), `.bat`/`.exe` subprocess fallback behavior, and keyboard shortcut conflicts (`Ctrl+Space` IME handling).
  - **Multi-Machine Car Network (`ROS_LOCALHOST_ONLY=0`)**: Verify discovery and parameter RPC latency over Wi-Fi/Ethernet between a trackside laptop and an onboard vehicle PC (Orin/Jetson) on a shared `ROS_DOMAIN_ID`.
- **ROS 2 Linters & CI**:
  - Add `ament_flake8`, `ament_pep257`, and `ament_copyright` test dependencies to `package.xml` and run `colcon test` cleanly across CI on Ubuntu 22.04.

---

## 2. Feature Roadmap (Built-in ROS 2 & Node-RED Parity)

- **Browser YAML Parameter Export** *(Implemented in `feature/export-params-yaml`)*:
  - **Export YAML** button in the node **Parameters** header downloads current live node values in standard ROS 2 `node_id: { ros__parameters: ... }` YAML format (eliminating manual `ros2 param dump` steps after tuning).
- **TF Transform Tree (`/tf` & `/tf_static`)**:
  - Add a dedicated **TF** tab or overlay visualizing parent→child coordinate frame trees, publish rates, and stale transforms (`tf2_tools view_frames` parity).
- **Service Caller, Action Goal Sender, & Test Publisher**:
  - Optional interactive drawer (gated behind a safety toggle for bench vs. track testing) to invoke services like `/perception/calibrate_lidar` or `/control/emergency_stop`, send action goals, or publish test messages (`rqt_service_caller` / `rqt_publisher` parity).
- **Multi-Topic Live Watch & Time-Series Plot**:
  - Replace the single `_watch_sub` slot in `mmr_ros_graph/rclpy_backend.py` with a map of active topic subscriptions so multiple topics can be monitored simultaneously, plus a lightweight live sparkline/plot for numeric fields (`rqt_plot` parity).
- **Trackside Remote Bind (`--host`)**:
  - Add `--host` (defaulting safely to `127.0.0.1`) to `app.py` so engineers can optionally expose the visualizer from an onboard car computer on the pit LAN without SSH tunneling.

---

## 3. UI Polish & Code Maintainability

- **SVG Export Completeness**:
  - Update `exportSvgDiagram()` in `mmr_ros_graph/static/app.js` to also render `#groups` namespace container rectangles and node warning/error badges in the exported `.svg` file.
- **Collapsible Namespace Groups & Multi-Select**:
  - Add collapse/expand toggles on namespace group headers (aggregating external wires onto the collapsed group box when a subsystem has 15+ nodes) and `Shift+click`/box multi-select for moving arbitrary node sets.
- **Intra-Node Self-Loop Wires**:
  - Optionally draw self-loop arcs when a node publishes and subscribes to the same topic (`publisher === subscriber`, currently filtered out of canvas wires and shown only in the Selection panel).
- **Modularize `static/app.js`**:
  - Split `mmr_ros_graph/static/app.js` (~2,178 lines) into focused ES modules (`state.js`, `canvas.js`, `wires.js`, `inspector.js`, `console.js`) with zero external bundler dependencies, enabling direct JS unit testing.
- **Workspace Housekeeping**:
  - Keep standalone test playgrounds (`mmr_race_sim`, `mmr-dynamic-scene`) and the untouched v0.1 backup (`mmr graph copy`) separate from the core visualizer repository, or publish the playgrounds in a dedicated test-scenarios repo if the team wants them shared.
