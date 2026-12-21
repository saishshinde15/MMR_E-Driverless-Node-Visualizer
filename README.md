# MMR E-Driverless Node Visualizer (`mmr_ros_graph`) — `dev` Branch

> **Development & Integration Branch (`dev`):** Active staging branch for **More Modena Racing (MMR)** E-Driverless where verified `feature/*` branches are integrated before release to `main`.
>
> **Current Integration Target:** Next release after `v1.1` (`1.1.0`) · **Upstream:** `main`

[🇬🇧 English](#-english-documentation) | [🇮🇹 Italiano](#-documentazione-in-italiano)

---

## 🇬🇧 English Documentation

Live browser view and diagnostic tool for a ROS 2 Humble system. Nodes appear as draggable cards with input/output ports, topics render as Bezier wires, and the interface updates continuously via Server-Sent Events (SSE) while nodes start, stop, or reconfigure.

### Why Use This Tool
- Zero Qt/XQuartz rendering freezes on macOS VM setups (`ros2-mac`).
- Stays continuously live via DDS discovery instead of manual `rqt_graph` refreshes.
- Uses Humble's native `rclpy.qos.qos_check_compatible` to flag silent/incompatible wires immediately.
- Combines graph visualization, node parameters, topic `Hz`/echo, services/actions, and `/rosout` logs in one lightweight browser app with no frontend build step.

### Prerequisites
- **ROS 2 Humble** with `rclpy`, `rcl_interfaces`, and `rosidl_runtime_py` (included in `ros-humble-desktop`).
- **Python 3.10+** (standard library HTTP/SSE server; no external Node/npm dependencies needed to run).

### Installation & Workspace Build

Clone the repository into your ROS 2 workspace `src/` folder and build with `colcon`:

```bash
cd ~/ros2_ws/src
git clone -b dev https://github.com/saishshinde15/MMR_E-Driverless-Node-Visualizer.git mmr-ros-graph
cd ..
colcon build --symlink-install --packages-select mmr_ros_graph
source install/setup.bash
```

*(Note: `--symlink-install` is recommended so static UI updates and edits take effect immediately. Building once inside the ROS 2 workspace is required on macOS/VM setups so `ros2 run mmr_ros_graph live_graph worker` is available. Omit `-b dev` only if you specifically want the older `v1.1` release on `main`.)*

### How to Run

#### Ubuntu / Linux (or Windows with ROS 2 sourced)
```bash
ros2 run mmr_ros_graph live_graph
```
Or directly from the repository folder:
```bash
python3 live_graph        # Linux / macOS
py -3 live_graph          # Windows
```

#### macOS (ROS 2 running inside Linux VM / Colima)
Run from the **Mac terminal** (not inside `ros-shell`) so the page opens in your Mac browser while communicating over stdio JSON-lines with a single warm `live_graph worker` inside the container:
```bash
cd ~/ROS2/projects/mmr-ros-graph
python3 live_graph
```

Open `http://127.0.0.1:8765/` (automatically opens in your default browser; falls back to a free port if `8765` is busy). Press `Ctrl-C` in the terminal to stop both the HTTP server and the ROS 2 worker cleanly without leaving orphan nodes.

#### CLI Options & Subcommands
| Flag / Command | Description |
| --- | --- |
| `serve` *(default)* | Start local web server and open live graph UI |
| `snapshot` | Print one JSON graph snapshot to stdout and exit (`0` if healthy) |
| `stream` | Stream newline-delimited JSON snapshots when the graph changes |
| `worker` | Persistent bidirectional stdio RPC + stream ROS 2 node |
| `--port 8765` | Preferred HTTP port |
| `--period 1.0` | Discovery polling cadence in seconds |
| `--no-browser` | Print URL without automatically opening a browser tab |

### Features & Controls

#### Contributing on `dev` (Development Workflow)
1. Branch off the latest `dev` using a descriptive feature name:
   ```bash
   git checkout dev && git pull origin dev
   git checkout -b feature/<feature-name>
   ```
2. Document your feature and who prepared it in that **feature branch's** `README.md`, and add a dedicated per-feature document under `docs/features/<feature-name>.md`.
3. Run tests (`python3 -m unittest -v` and `colcon test --packages-select mmr_ros_graph`) before opening a Pull Request into `dev`.
4. Once integrated changes on `dev` are verified together, merge `dev` → `main` via Pull Request and tag the release.

#### Integrated Changes on `dev` (Per-Feature Docs)
- **MMR E-Driverless Branding, Header Redesign & Canvas/Parameter Fixes** ([docs/features/mmr-branding-and-header.md](docs/features/mmr-branding-and-header.md)): Locally bundled official MoRe Modena Racing E-Driverless logo/classic mark/favicon (`/mmr-logo.png`, `/mmr-logo-classic.png`, `/mmr-favicon.png`, `/favicon.ico`), telemetry-style dark header with flat status chips and Italian tricolor accent stripe, **Tools → Branding & header** customization (`localStorage`), free 4-direction node/group dragging, and client-side `min`/`max` validation for numeric ROS parameters.
- **Cockpit Panel & Activity Rail (Option A)** ([docs/features/panel-activity-rail.md](docs/features/panel-activity-rail.md)): Vertical `54px` dark activity rail (`Inspect`, `Explore`, `Console`, `Health`, `Tools`), sub-tabbed `Inspector` (with `Locate` button, aligned empty state + live `GRAPH` summary), flat neutral styling, upgraded `Health` / `Console`, and consolidated `Tools` menu.
- **Browser `Export YAML` Download** ([docs/features/export-params-yaml.md](docs/features/export-params-yaml.md)): Download **all** live RAM parameters (`<ns>_<node>_params.yaml`, including `use_sim_time` / `qos_overrides.*` even when collapsed) with ROS 2 `.0` double formatting and dotted-key nesting (`--ros-args --params-file`), excluding unapplied drafts with an on-screen warning.
- **Manual Parameter Apply & Draft Preservation** ([docs/features/manual-parameter-apply.md](docs/features/manual-parameter-apply.md)): Parameter edits (including boolean checkboxes, sliders, and numeric/text inputs) stay local/pending in `paramDrafts` until **`Set`** or **`Apply All (N)`** is clicked, with **`Discard`** support and draft preservation across live SSE refreshes.
- **Visual Theme, Legend, Schema Inspector & Service Caller** ([docs/features/ui-colors-and-inspector.md](docs/features/ui-colors-and-inspector.md)): Uniform deep-slate node cards (`#1e293b`), soft-violet `/topic` pills, 6-color topic wires, Out/In port pins, collapsible **`L` Legend**, `/api/interface` schema viewer, and interactive `/api/service/call` executor.

#### Graph View Modes & Filters (`rqt_graph` parity)
- **View Mode selector**:
  - `Nodes & Topics (all)`: All nodes and topics, including clickable dashed stub wires for leaf topics (topics missing a publisher or subscriber).
  - `Nodes & Topics (active)`: Only active topics (at least 1 publisher and 1 subscriber) and connected nodes.
  - `Nodes only`: Direct node-to-node links with single ports and collapsed multi-topic counts.
- **Toggles**: `system` (`/rosout`, `/parameter_events`), `hide leaf`, `hide dead` (isolated nodes), and `group ns` (draggable namespace enclosures).

#### Node-RED-Style Canvas & Shortcuts
- **Drag & Snap**: Drag any node card (or namespace group header) freely; positions persist in browser `localStorage`. Hold `Shift` while dragging to snap to the 24px grid, or move a focused node with arrow keys.
- **Pan & Zoom**: Scroll wheel to zoom around cursor, drag empty canvas background to pan, or use the bottom-right toolbar (`−`, `100%`, `+`, `Fit`, `Layout` topological auto-arrange, `Map`).
- **Slide-in & Resizable Sidebar**: Click **Panel** (header), `×` (sidebar), `◀ Panel` (when collapsed), or press `Ctrl+Space` to slide the sidebar in/out. Drag the left border divider (`340px`–`720px`) to resize.
- **Shortcuts**:
  - `Ctrl+F` or `/`: Search nodes, topics, services, and actions
  - `Ctrl+Space`: Toggle inspector sidebar
  - `F`: Fit graph to viewport
  - `M`: Toggle minimap
  - `L`: Toggle visual legend
  - `+` / `-` / `0`: Zoom in / out / reset 100%
- **Hover Lineage & Export**: Hover over any node or wire to highlight connected paths; export the current graph via **Export JSON** or **Export SVG** inside **Tools**.

#### Workspace Panel Menus (Activity Rail)
1. **Inspect**:
   - **Node view** (`Overview` / `Pub/Sub` / `Services` / `Params`): Flat property table + **`Locate`** / **`Logs`** buttons, Pub/Sub with QoS details, interactive services (**Inspect / Call**) & actions, live **Parameters** editor (`Set` / `Apply All` / `Discard` / `Export YAML`), and collapsible equivalent ROS 2 CLI commands in `Overview`.
   - **Wire / Topic view** (`Overview` / `QoS` / `Schema` / `Monitor`): Summary, QoS comparison table, **Interface Schema** viewer, and **Monitor Live (Hz / Echo)**.
2. **Explore**: Searchable directory of `Nodes`, `Topics`, `Services`, and `Actions` grouped by namespace.
3. **Console**: Live `/rosout` log stream with severity tabs (`All`, `Info`, `Warn`, `Error`), text search, node dropdown (`Follow selected node`), `Pause`, `Export` (`mmr_rosout.log`), and `Clear`.
4. **Health**: Status strip (`errors`, `warnings`, `nodes`, `links`), category filters (`All`, `Errors`, `Warn`, `QoS`, `Dupes`), jump-to-target rows, and **Copy**.
5. **Tools**: Display filters (`system`, `hide leaf`, `hide dead`, `group ns`), **Branding & header** (title, car/session label, logo mark, accent color, canvas grid, tricolor strip, compact header), **Export JSON / SVG**, canvas actions (`Fit view`, `Auto layout`, `Minimap`, `Legend`, `Reset positions`), and keyboard shortcuts.

### Git Branching Workflow (Team Convention)
- `main`: Production / car-ready code (`v1.1` tagged releases).
- `dev`: Integration branch where verified features are merged via Pull Requests.
- `feature/<feature-name>`: Branched off `dev` for each feature, documented in that branch's `README.md` (with who prepared it) and in `docs/features/<feature-name>.md`, then merged back into `dev`.

### Using With Any Existing ROS 2 Project
Works out of the box with **any ongoing ROS 2 Humble project** with zero changes to that project's code (ROS 2 only — does not inspect ROS 1 graphs):
- **Matching DDS settings**: Match `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY` (`0` across Ethernet/Wi-Fi to a car PC, `1` for local-only dev), and `RMW_IMPLEMENTATION` with the running robot or simulation.
- **Custom `.msg` / `.srv` / `.action` types**: Node graph, wires, QoS checks, parameters, and `/rosout` work without extra setup. For **Monitor Live (Hz/echo)**, **Schema**, and **Service Call** on custom packages, source that project's workspace (`source <project_ws>/install/setup.bash`) in the environment running `live_graph` (or its `worker`).
- **Localhost binding (`127.0.0.1`)**: Run `live_graph` on the machine or VM connected to the robot's DDS network. To view it from another laptop on the pit network, forward the port over SSH (e.g., `ssh -L 8765:127.0.0.1:8765 user@car-pc`).
- **ROS 2 distros & parameter callbacks**: Built and tested on **ROS 2 Humble** (Iron/Jazzy are not yet verified). Live parameter writes work with any `rclpy` or `rclcpp` node exposing standard `rcl_interfaces` services; read-only flags and `min`/`max` ranges are enforced, and callbacks that refuse an update return `Rejected`.

### Important Operational Notes
See [docs/cases.md](docs/cases.md) for detailed explanations of common ROS 2 behaviors and [docs/future.md](docs/future.md) for the remaining backlog and future roadmap:
#### Saving & Reusing Parameter Changes (RAM vs. YAML)
Here is the full flow once you change and save parameters:

1. **You click `Set` or `Apply All` (`Saved`):**
   - The running node updates in **RAM right away** — if the node reads the parameter dynamically (like `publish_rate_hz` in `mmr_race_sim`), it reacts immediately while running.
   - If you **restart the node right now**, those changes are **lost** (back to startup defaults).
2. **To keep them permanently, click `Export YAML`:**
   - Your browser downloads `<ns>_<node>_params.yaml` containing all applied live RAM values (including system params like `use_sim_time`).
3. **Reuse that YAML next time you run the node:**
   - **Directly via CLI:**
     ```bash
     ros2 run <package> <executable> --ros-args --params-file <ns>_<node>_params.yaml
     ```
   - **Or in your repo/launch file:** Copy the values into your tracked config `.yaml` (or pass `parameters=['path/to/file.yaml']` in your `Node(...)` launch entry) and commit it to Git. *(Double-check `use_sim_time` first if moving a YAML exported from simulation onto the real car.)*

- **Also note (unapplied drafts):** **Yes**, changed values are included in the downloaded YAML if you applied them first (`Saved`); **No**, pending (`paramDrafts`) or `Rejected` edits are excluded with a warning until applied.
- **QoS `history: UNKNOWN / depth: 0`**: Normal Fast-DDS discovery behavior (DDS propagates `reliability`, `durability`, `liveliness`, `deadline`, and `lifespan`).
- **Domain & stale CLI cache**: Ensure `ROS_DOMAIN_ID` / `ROS_LOCALHOST_ONLY` match your target robot/sim (`ROS_LOCALHOST_ONLY=1` by default on Mac VM). Run `ros2 daemon stop` if stale closed nodes linger in `ros2 node list`.

### Running Tests
```bash
python3 -m unittest -v
```
Inside a sourced ROS 2 workspace:
```bash
colcon build --symlink-install --packages-select mmr_ros_graph
colcon test --packages-select mmr_ros_graph --event-handlers console_direct+
```

---

## 🇮🇹 Documentazione in Italiano

Interfaccia browser live e strumento di diagnostica per grafi **ROS 2 Humble**, sviluppata per il team **More Modena Racing (MMR) E-Driverless**. I nodi vengono mostrati come blocchi trascinabili con porte di ingresso/uscita, i topic come collegamenti Bezier e la pagina si aggiorna automaticamente via Server-Sent Events (SSE) mentre i nodi vengono avviati, fermati o riconfigurati.

### Perché Usare Questo Strumento
- Evita i blocchi grafici di Qt/XQuartz su macOS con VM Linux (`ros2-mac`).
- Resta sempre aggiornato in tempo reale tramite la discovery DDS, senza dover ricaricare manualmente come su `rqt_graph`.
- Usa direttamente `rclpy.qos.qos_check_compatible` di ROS 2 Humble per evidenziare subito collegamenti incompatibili ("silent wires").
- Unisce visualizzazione del grafo, modifica parametri live, monitoraggio `Hz`/payload dei topic, servizi/azioni e log `/rosout` in un'unica app web senza dipendenze frontend esterne.

### Prerequisiti
- **ROS 2 Humble** con `rclpy`, `rcl_interfaces` e `rosidl_runtime_py` (inclusi in `ros-humble-desktop`).
- **Python 3.10+** (server HTTP/SSE basato sulla standard library; nessuna build Node/npm richiesta per l'esecuzione).

### Installazione e Compilazione nel Workspace

Clona il repository nella cartella `src/` del tuo workspace ROS 2 e compila con `colcon`:

```bash
cd ~/ros2_ws/src
git clone -b dev https://github.com/saishshinde15/MMR_E-Driverless-Node-Visualizer.git mmr-ros-graph
cd ..
colcon build --symlink-install --packages-select mmr_ros_graph
source install/setup.bash
```

*(Consiglio: usa `--symlink-install` così eventuali modifiche ai file statici HTML/CSS/JS o Python sono subito attive. La build nel workspace ROS 2 è necessaria anche su macOS/VM affinché `ros2 run mmr_ros_graph live_graph worker` sia disponibile. Ometti `-b dev` solo se vuoi la release precedente `v1.1` su `main`.)*

### Come Avviarlo

#### Ubuntu / Linux (oppure Windows con ambiente ROS 2 attivo)
```bash
ros2 run mmr_ros_graph live_graph
```
Oppure direttamente dalla cartella del progetto:
```bash
python3 live_graph        # Linux / macOS
py -3 live_graph          # Windows
```

#### macOS (ROS 2 dentro VM Linux / Colima)
Avvia il comando dal **terminale Mac** (non dentro `ros-shell`), così la pagina si apre nel browser di macOS mentre comunica tramite JSON su `stdin`/`stdout` con un singolo `live_graph worker` persistente nel container:
```bash
cd ~/ROS2/projects/mmr-ros-graph
python3 live_graph
```

Si aprirà `http://127.0.0.1:8765/` (se la porta `8765` è occupata viene scelta automaticamente un'altra porta libera). Premi `Ctrl-C` nel terminale per chiudere in modo pulito sia il server locale che il worker ROS 2 dentro il container, senza lasciare nodi orfani.

#### Opzioni e Sottocomandi CLI
| Opzione / Comando | Descrizione |
| --- | --- |
| `serve` *(predefinito)* | Avvia il server web locale e apre il grafo live nel browser |
| `snapshot` | Stampa uno snapshot JSON su stdout ed esce (`0` se senza errori) |
| `stream` | Stampa snapshot JSON su stdout ogni volta che il grafo cambia |
| `worker` | Nodo ROS 2 persistente con canale RPC bidirezionale su stdio |
| `--port 8765` | Porta HTTP preferita |
| `--period 1.0` | Frequenza di lettura/polling del grafo in secondi |
| `--no-browser` | Stampa l'indirizzo senza aprire automaticamente il browser |

### Funzionalità e Comandi dell'Interfaccia

#### Contributi su `dev` (Flusso di Sviluppo)
1. Crea un branch partendo da `dev` aggiornato usando il nome della feature:
   ```bash
   git checkout dev && git pull origin dev
   git checkout -b feature/<nome-feature>
   ```
2. Documenta la feature e chi l'ha preparata nel `README.md` di quel **feature branch** e aggiungi un documento dedicato in `docs/features/<nome-feature>.md`.
3. Esegui i test (`python3 -m unittest -v` e `colcon test --packages-select mmr_ros_graph`) prima di aprire una Pull Request verso `dev`.
4. Quando le modifiche integrate su `dev` sono state verificate insieme, apri una Pull Request da `dev` verso `main` e pubblica il tag di release.

#### Modifiche Integrate su `dev` (Documenti per Feature)
- **Branding MMR E-Driverless, Nuovo Header & Fix Canvas/Parametri** ([docs/features/mmr-branding-and-header.md](docs/features/mmr-branding-and-header.md)): Logo/favicon ufficiali MoRe Modena Racing serviti in locale (`/mmr-logo.png`, `/mmr-logo-classic.png`, `/mmr-favicon.png`, `/favicon.ico`), header scuro telemetrico con indicatori piatti e banda tricolore, personalizzazione **Tools → Branding & header** (`localStorage`), trascinamento libero in tutte e 4 le direzioni e validazione `min`/`max` lato client per i parametri numerici.
- **Pannello Cockpit & Activity Rail (Opzione A)** ([docs/features/panel-activity-rail.md](docs/features/panel-activity-rail.md)): Activity rail verticale da `54px` (`Inspect`, `Explore`, `Console`, `Health`, `Tools`), `Inspector` con sotto-schede (pulsante `Locate`, stato vuoto allineato con riepilogo live `GRAPH`), stile piatto neutrale, `Health`/`Console` potenziati e menu `Tools`.
- **Esportazione Browser `Export YAML`** ([docs/features/export-params-yaml.md](docs/features/export-params-yaml.md)): Scarica **tutti** i parametri attivi in RAM (`<ns>_<node>_params.yaml`, inclusi `use_sim_time` / `qos_overrides.*` anche se nascosti nella UI) con `.0` garantito sui `double` e chiavi con punti annidate, escludendo eventuali bozze non applicate con un avviso esplicito.
- **Applicazione Manuale Parametri & Bozze Persistenti** ([docs/features/manual-parameter-apply.md](docs/features/manual-parameter-apply.md)): Le modifiche ai parametri (incluse checkbox booleane, slider e input numerici/testuali) restano in `paramDrafts` fino al clic su **`Set`** o **`Apply All (N)`**, con pulsante **`Discard`** e conservazione delle bozze durante gli aggiornamenti SSE.
- **Tema Visivo, Legenda, Ispettore Schemi & Chiamata Servizi** ([docs/features/ui-colors-and-inspector.md](docs/features/ui-colors-and-inspector.md)): Nodi ardesia (`#1e293b`), badge `/topic` viola, 6 colori per topic, porte `In`/`Out`, legenda **`L`**, ispettore `/api/interface` e chiamata servizi `/api/service/call`.

#### Modalità di Visualizzazione e Filtri (equivalenti a `rqt_graph`)
- **Selettore `View`**:
  - `Nodes & Topics (all)`: Mostra tutti i nodi e tutti i topic, inclusi i *leaf topic* (topic con soli publisher o soli subscriber) mostrati come collegamenti tratteggiati cliccabili.
  - `Nodes & Topics (active)`: Mostra solo i topic attivi (con almeno 1 publisher e 1 subscriber) e i nodi collegati.
  - `Nodes only`: Mostra solo i collegamenti diretti tra nodi con porte singole e conteggio aggregato dei topic multipli.
- **Filtri rapidi**: `system` (`/rosout`, `/parameter_events`), `hide leaf`, `hide dead` (nodi isolati) e `group ns` (riquadri trascinabili per namespace).

#### Canvas Stile Node-RED e Scorciatoie
- **Trascinamento & Griglia**: Trascina liberamente qualsiasi nodo o intestazione di gruppo namespace (le posizioni vengono salvate in `localStorage`). Tieni premuto `Shift` mentre trascini per agganciare alla griglia da 24px, oppure sposta il nodo selezionato con le frecce della tastiera.
- **Pan & Zoom**: Usa la rotellina per lo zoom centrato sul cursore, trascina lo sfondo per spostarti (pan) oppure usa la barra in basso a destra (`−`, `100%`, `+`, `Fit`, `Layout` topologico automatico, `Map`).
- **Sidebar Scorrevole e Ridimensionabile**: Clicca **Panel** (in alto), `×` (sulla sidebar), `◀ Panel` (quando nascosta) oppure premi `Ctrl+Spazio` per aprire/chiudere il pannello laterale. Trascina il bordo sinistro (`340px`–`720px`) per ridimensionarlo.
- **Scorciatoie da Tastiera**:
  - `Ctrl+F` oppure `/`: Cerca nodi, topic, servizi e azioni
  - `Ctrl+Spazio`: Apri/chiudi pannello laterale
  - `F`: Adatta il grafo alla finestra (`Fit`)
  - `M`: Mostra/nascondi minimappa
  - `L`: Mostra/nascondi legenda visiva
  - `+` / `-` / `0`: Zoom avanti / indietro / reset 100%
- **Evidenziazione & Esportazione**: Passa il mouse sopra un nodo o un collegamento per evidenziare i percorsi collegati; esporta il grafo con **JSON snapshot** o **SVG diagram** dentro **Tools**.

#### Menu del Pannello Laterale (Activity Rail)
1. **Inspect**:
   - **Dettaglio Nodo** (`Overview` / `Pub/Sub` / `Services` / `Params`): Tabella proprietà + pulsanti **`Locate`** / **`Logs`**, Pub/Sub con dettagli QoS, servizi interattivi (**Inspect / Call**) e azioni, editor live **Parametri** (`Set` / `Apply All` / `Discard` / `Export YAML`) e comandi CLI equivalenti in `Overview`.
   - **Dettaglio Wire / Topic** (`Overview` / `QoS` / `Schema` / `Monitor`): Riepilogo, confronto QoS, schema interfaccia e **Monitor Live (Hz / Echo)**.
2. **Explore**: Elenco ricercabile di `Nodes`, `Topics`, `Services` e `Actions` raggruppati per namespace.
3. **Console**: Flusso `/rosout` con schede di severità (`All`, `Info`, `Warn`, `Error`), ricerca testo, menu nodi (`Follow selected node`), `Pause`, `Export` (`mmr_rosout.log`) e `Clear`.
4. **Health**: Barra stato (`errors`, `warnings`, `nodes`, `links`), filtri per categoria, righe cliccabili verso nodo/topic e **Copy**.
5. **Tools**: Filtri del grafo (`system`, `hide leaf`, `hide dead`, `group ns`), **Branding & header** (titolo, label sessione/vettura, logo, accento, griglia, banda tricolore, header compatto), **Export JSON / SVG**, azioni canvas (`Fit view`, `Auto layout`, `Minimap`, `Legend`, `Reset positions`) e scorciatoie da tastiera.

### Flusso Branch GitHub del Team
- `main`: Codice pronto per la produzione e la vettura (release taggate come `v1.1`).
- `dev`: Branch di integrazione su cui vengono unite le feature tramite Pull Request.
- `feature/<nome-feature>`: Creato da `dev` per ogni nuova funzionalità, documentato nel `README.md` del branch (con l'autore) e in `docs/features/<nome-feature>.md`, poi unito in `dev`.

### Utilizzo con Qualsiasi Progetto ROS 2 Esistente
Funziona subito con **qualsiasi progetto ROS 2 Humble attivo** senza modificare il codice del progetto (solo ROS 2 — non supporta grafi ROS 1):
- **Impostazioni DDS coerenti**: Usa gli stessi `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY` (`0` su Ethernet/Wi-Fi verso il PC vettura, `1` in locale) e `RMW_IMPLEMENTATION` del robot o della simulazione.
- **Tipi custom `.msg` / `.srv` / `.action`**: Grafo, collegamenti, controlli QoS, parametri e `/rosout` funzionano senza configurazioni extra. Per **Monitor Live (Hz/echo)**, **Schema** e **Service Call** su pacchetti custom, fai `source <project_ws>/install/setup.bash` nell'ambiente in cui gira `live_graph` (o il suo `worker`).
- **Bind locale (`127.0.0.1`)**: Avvia `live_graph` sul PC o sulla VM collegata alla rete DDS della vettura. Per aprirlo da un altro laptop, usa il port forwarding SSH (es. `ssh -L 8765:127.0.0.1:8765 user@car-pc`).
- **Versioni ROS 2 e callback parametri**: Sviluppato e testato su **ROS 2 Humble** (Iron/Jazzy non ancora verificati). La scrittura live dei parametri funziona su qualsiasi nodo `rclpy` o `rclcpp` che esponga i servizi standard `rcl_interfaces`; i flag `read_only` e i limiti `min`/`max` sono rispettati e i rifiuti dei callback tornano come `Rejected`.

### Note Operative Importanti
Consulta [docs/cases.md](docs/cases.md) per i dettagli sui comportamenti più comuni di ROS 2 e [docs/future.md](docs/future.md) per gli sviluppi futuri e gli elementi rimanenti:
#### Salvare e Riutilizzare i Parametri (RAM vs. YAML)
Ecco il flusso completo quando modifichi e salvi i parametri:

1. **Clicchi `Set` o `Apply All` (`Saved`):**
   - Il nodo in esecuzione si aggiorna subito in **RAM** — se legge il parametro dinamicamente (come `publish_rate_hz` in `mmr_race_sim`), reagisce immediatamente mentre gira.
   - Se **riavvii il nodo subito**, le modifiche vengono **perse** (torna ai valori di avvio).
2. **Per mantenerle in modo permanente, clicca `Export YAML`:**
   - Il browser scarica `<ns>_<node>_params.yaml` con tutti i valori live applicati in RAM (inclusi i parametri di sistema come `use_sim_time`).
3. **Riutilizza quel file YAML al prossimo avvio del nodo:**
   - **Da CLI:**
     ```bash
     ros2 run <package> <executable> --ros-args --params-file <ns>_<node>_params.yaml
     ```
   - **Nel repository / launch file:** Copia i valori nel `.yaml` tracciato (oppure passa `parameters=['path/to/file.yaml']` nel nodo del launch file) e committalo su Git. *(Controlla sempre `use_sim_time` prima di usare uno YAML esportato dalla simulazione sulla vettura reale.)*

- **Nota bozze non applicate:** **Sì**, i nuovi valori compaiono nello YAML scaricato se li hai prima applicati (`Saved`); **No**, bozze (`paramDrafts`) o modifiche rifiutate (`Rejected`) restano escluse finché non vengono applicate.
- **Campi `history: UNKNOWN / depth: 0`**: Comportamento normale della discovery DDS in ROS 2 Humble (Fast-DDS propaga `reliability`, `durability`, `liveliness`, `deadline` e `lifespan`).
- **Dominio ROS e cache CLI**: Verifica che `ROS_DOMAIN_ID` e `ROS_LOCALHOST_ONLY` corrispondano al veicolo/simulazione (`ROS_LOCALHOST_ONLY=1` di default nella VM Mac). Se `ros2 node list` mostra ancora nodi già chiusi, esegui `ros2 daemon stop`.

### Esecuzione dei Test
```bash
python3 -m unittest -v
```
In un workspace ROS 2 configurato:
```bash
colcon build --symlink-install --packages-select mmr_ros_graph
colcon test --packages-select mmr_ros_graph --event-handlers console_direct+
```
