# `feature/panel-activity-rail` — MMR E-Driverless Node Visualizer (`mmr_ros_graph`)

> **Feature Branch:** `feature/panel-activity-rail` (Option A layout prototype off `dev`)
>
> **Prepared by:** Saish Shinde (`saishshinde15`, `392180@studenti.unimore.it`)
>
> **Feature Document:** [docs/features/panel-activity-rail.md](docs/features/panel-activity-rail.md)
>
> **Summary:** De-cluttered cockpit panel with vertical **Activity Rail** (`Inspect`, `Explore`, `Console`, `Health`, `Tools`), segmented **Inspector sub-tabs**, upgraded **Health** and **Console** dashboards, and consolidated **Tools** menu.

[🇬🇧 English](#-english) | [🇮🇹 Italiano](#-italiano)

---

## 🇬🇧 English

Option A panel redesign built on top of `dev` (keeping manual-apply parameters and `Export YAML` untouched). *(For full project setup and team workflow, see `dev` / `main` `README.md`.)*

### Highlights
- **Dark Vertical Activity Rail**: `Inspect` · `Explore` · `Console` · `Health` · `Tools` with live badges and keyboard navigation.
- **Sub-Tabbed `Inspector`**: Splits node views into `Overview` / `Pub/Sub` / `Services` / `Params` (live pending badge) and wire/topic views into `Overview` / `QoS` / `Schema` / `Monitor`.
- **Upgraded `Health`, `Console`, `Explore` & `Tools`**: KPI cards, filter chips, text search, node dropdown, report copy, `.log` export, and moved display filters / JSON / SVG exports into **Tools**.

### Quick Run & Test
```bash
python3 live_graph
node --check mmr_ros_graph/static/app.js && python3 -m unittest -v
```

---

## 🇮🇹 Italiano

Prototipo **Opzione A** per rendere il pannello laterale più ordinato e professionale, basato su `dev` (senza modificare applicazione manuale dei parametri ed `Export YAML`). *(Per installazione completa fai riferimento a `README.md` su `dev` / `main`.)*

### Novità Principali
- **Activity Rail Verticale**: `Inspect` · `Explore` · `Console` · `Health` · `Tools` con badge live e navigazione da tastiera.
- **`Inspector` con Sotto-Schede**: Nodo (`Overview` / `Pub/Sub` / `Services` / `Params`) e Wire/Topic (`Overview` / `QoS` / `Schema` / `Monitor`).
- **`Health`, `Console`, `Explore` e `Tools` Potenziati**: Card KPI, filtri, ricerca, menu nodi, copia report, export `.log` e filtri/export del grafo raggruppati in **Tools**.

### Avvio Rapido e Test
```bash
python3 live_graph
node --check mmr_ros_graph/static/app.js && python3 -m unittest -v
```
