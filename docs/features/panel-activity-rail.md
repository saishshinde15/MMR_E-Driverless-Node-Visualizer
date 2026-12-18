# Feature: `panel-activity-rail` (Option A Layout)

> **Branch:** `feature/panel-activity-rail` (prototype off `dev`)
>
> **Prepared by:** Saish Shinde (`saishshinde15`, `392180@studenti.unimore.it`)
>
> **Summary:** De-cluttered right-hand cockpit using a dark vertical **Activity Rail** (`Inspect`, `Explore`, `Console`, `Health`, `Tools`), segmented **Inspector sub-tabs**, namespace-grouped **Explorer**, upgraded **Health** KPI dashboard, searchable/exportable **Console**, and consolidated **Tools** menu.

[🇬🇧 English](#-english) | [🇮🇹 Italiano](#-italiano)

---

## 🇬🇧 English

### What Changed (`mmr_ros_graph/static/index.html`, `style.css`, `app.js`)
1. **Cleaner Top Header Bar**: Keeps only brand, live status + diagnostics pill, `View` selector, `Search (Ctrl+F)`, and `Panel` toggle. Display checkboxes (`system`, `hide leaf`, `hide dead`, `group ns`) and `JSON`/`SVG` exports moved into the **Tools** menu while keeping their exact element IDs intact.
2. **Dark Vertical Activity Rail (`Inspect`, `Explore`, `Console`, `Health`, `Tools`)**:
   - Keyboard-navigable `role="tablist"` (`aria-orientation="vertical"`, `ArrowUp`/`ArrowDown`/`Home`/`End`), inline SVG icons, WCAG left-border active indicator, and live notification badges (`inspect-badge` for pending param drafts, `log-badge`, `health-badge`, `tools-badge`).
3. **Sub-Tabbed `Inspector` (No Vertical Scroll Wall)**:
   - **Node view**: Pinned header (`Center` + `Logs` jump button) + `Overview` (clickable KPI tiles) · `Pub/Sub` · `Services` · `Params` (live pending draft count badge + existing `Set`, `Apply All`, `Discard`, and `Export YAML` workflow untouched).
   - **Wire / Topic view**: Compact header + compatibility pill + `Overview` · `QoS` · `Schema` · `Monitor`.
   - Inactive panes remain mounted via `hidden` so switching sub-tabs keeps input state/focus and stays compatible with `test/test_frontend_params.py`.
4. **New `Explore` Directory & Upgraded `Health` / `Console` / `Tools`**:
   - **Explore**: Searchable `Nodes`, `Topics`, `Services`, and `Actions` grouped by namespace with live counts and error/warn pills.
   - **Health**: 4-card KPI summary (`Errors`, `Warnings`, `Nodes`, `Links`), filter chips (`All`, `Errors`, `Warnings`, `QoS`, `Duplicates`), grouped severity sections, and **Copy** diagnostics report.
   - **Console**: Severity counter filter chips (`All`, `Info`, `Warn`, `Err`), log text search, node dropdown filter (`Follow selected node` toggle), compact monospace entries, `Pause`, **Export** (`mmr_rosout.log`), and `Clear`.
   - **Tools**: Graph display filters, `Export JSON` / `Export SVG`, canvas layout actions (`Fit View`, `Auto Layout`, `Toggle Minimap`, `Toggle Legend`, `Reset Saved Positions`), and keyboard shortcuts reference.

### Verification
```bash
node --check mmr_ros_graph/static/app.js
python3 -m unittest -v
```

---

## 🇮🇹 Italiano

### Cosa È Cambiato (`mmr_ros_graph/static/index.html`, `style.css`, `app.js`)
1. **Header Più Pulito**: Mantiene solo brand, stato live + pill diagnostica, selettore `View`, ricerca (`Ctrl+F`) e pulsante `Panel`. Filtri (`system`, `hide leaf`, `hide dead`, `group ns`) ed esportazioni (`JSON`/`SVG`) sono stati spostati nel menu **Tools** mantenendo gli stessi ID DOM.
2. **Activity Rail Verticale (`Inspect`, `Explore`, `Console`, `Health`, `Tools`)**: Navigabile da tastiera (`ArrowUp`/`ArrowDown`), icone SVG integrate, bordo sinistro di stato attivo e badge live per bozze parametri, log, health e filtri attivi.
3. **`Inspector` con Sotto-Schede**:
   - **Nodo**: `Overview` (KPI cliccabili) · `Pub/Sub` · `Services` · `Params` (con badge delle bozze pendenti; `Set`, `Apply All`, `Discard` ed `Export YAML` invariati).
   - **Wire / Topic**: `Overview` · `QoS` · `Schema` · `Monitor`.
4. **Nuovo `Explore` e Pannelli `Health` / `Console` / `Tools` Potenziati**:
   - **Explore**: Elenco ricercabile per namespace di nodi, topic, servizi e azioni.
   - **Health**: Card KPI (`Errors`, `Warnings`, `Nodes`, `Links`), filtri per categoria, raggruppamento per gravità e pulsante **Copy**.
   - **Console**: Chip di conteggio/filtro severità, ricerca testo, menu nodi, righe monospace compatte, `Pause`, **Export** (`mmr_rosout.log`) e `Clear`.
   - **Tools**: Filtri del grafo, esportazione JSON/SVG, azioni canvas/layout (incluso reset posizioni) e scorciatoie da tastiera.

### Verifica
```bash
node --check mmr_ros_graph/static/app.js
python3 -m unittest -v
```
