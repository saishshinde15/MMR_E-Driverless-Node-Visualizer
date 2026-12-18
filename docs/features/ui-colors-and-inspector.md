# Feature: `ui-colors-and-inspector` (`V1.1`)

> **Branch:** `feature/ui-colors-and-inspector` (merged into `dev`, released in `main` tag `v1.1`)
>
> **Prepared by:** Saish Shinde (`saishshinde15`, `392180@studenti.unimore.it`)
>
> **Target Version:** `V1.1` (`1.1.0`)

[🇬🇧 English](#-english) | [🇮🇹 Italiano](#-italiano)

---

## 🇬🇧 English

### What This Feature Does & How It Is Implemented
1. **Visual Theme & Color Coding (`mmr_ros_graph/static/style.css`, `mmr_ros_graph/static/app.js`)**:
   - Uniform deep-slate node cards (`#1e293b`), soft-violet `/topic` badges (`#f3e8ff`), deterministic 6-color `WIRE_PALETTE` hashed per topic (`wireColorIndex`), distinct publisher (`Out`) and subscriber (`In`) port icons (`makePortIcon`), and hollow arrowheads on unconnected leaf stubs (`wireDefs`).
2. **Collapsible Canvas Legend (`mmr_ros_graph/static/index.html`, `mmr_ros_graph/static/app.js`)**:
   - Bottom-left **Legend** panel toggled with **`L`** summarizing node/topic semantics, directional port pins, active wire hues, QoS warnings (`#d97706`) and mismatches (`#c92a2a`), selected links (`#e07a2f`), and leaf stubs.
3. **In-Browser Interface Schema Inspector (`mmr_ros_graph/interfaces.py`, `mmr_ros_graph/server.py`, `GET /api/interface`)**:
   - Validates `pkg/kind/Name` interface strings (`parse_interface_name`), extracts fields and sample requests (`rosidl_runtime_py.utilities.get_interface`), and reads raw `.msg` / `.srv` / `.action` definitions (`ament_index_python`) directly inside the **Selection** sidebar.
4. **Interactive Service Caller (`mmr_ros_graph/params.py`, `mmr_ros_graph/rclpy_backend.py`, `POST /api/service/call`)**:
   - Non-blocking `AsyncServiceRunner` invokes target services via `start_call_service`, populating typed request fields via `set_message_fields`. The UI provides quick `Send true` / `Send false` buttons for `SetBool`, one-click triggers for `Trigger`, or a JSON payload editor.

### Verification
```bash
python3 -m unittest test.test_graph test.test_backend_and_server -v
```

---

## 🇮🇹 Italiano

### Cosa Fa e Come È Implementata
1. **Tema Visivo & Codifica Colori (`mmr_ros_graph/static/style.css`, `mmr_ros_graph/static/app.js`)**:
   - Schede nodo uniformi color ardesia scuro (`#1e293b`), pill `/topic` viola tenue (`#f3e8ff`), palette deterministica a 6 colori `WIRE_PALETTE` per topic (`wireColorIndex`), icone distinte per publisher (`Out`) e subscriber (`In`) (`makePortIcon`) e frecce vuote per i *leaf stub* (`wireDefs`).
2. **Legenda Richiudibile (`mmr_ros_graph/static/index.html`, `mmr_ros_graph/static/app.js`)**:
   - Pannello **Legend** in basso a sinistra attivabile con **`L`** con riepilogo di nodi, porte, colori dei collegamenti, warning QoS (`#d97706`), errori (`#c92a2a`), selezioni (`#e07a2f`) e *leaf stub*.
3. **Ispettore Schemi Interfacce (`mmr_ros_graph/interfaces.py`, `mmr_ros_graph/server.py`, `GET /api/interface`)**:
   - Valida `pkg/kind/Name` (`parse_interface_name`), estrae campi e richieste di esempio (`rosidl_runtime_py.utilities.get_interface`) e legge i file `.msg` / `.srv` / `.action` (`ament_index_python`) nella sidebar **Selection**.
4. **Chiamata Servizi Interattiva (`mmr_ros_graph/params.py`, `mmr_ros_graph/rclpy_backend.py`, `POST /api/service/call`)**:
   - `AsyncServiceRunner` non bloccante invoca i servizi tramite `start_call_service` popolando i campi con `set_message_fields`. La UI offre pulsanti rapidi `Send true` / `Send false` (`SetBool`), trigger immediati (`Trigger`) o editor JSON.

### Verifica
```bash
python3 -m unittest test.test_graph test.test_backend_and_server -v
```
