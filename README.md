# `feature/ui-colors-and-inspector` — MMR E-Driverless Node Visualizer (`mmr_ros_graph`)

> **Feature Branch:** `feature/ui-colors-and-inspector` (targets `dev`)
>
> **Prepared by:** Saish Shinde (`saishshinde15`, `392180@studenti.unimore.it`)
>
> **Feature Document:** [docs/features/ui-colors-and-inspector.md](docs/features/ui-colors-and-inspector.md)
>
> **Summary:** Visual color/legend redesign, in-browser ROS 2 interface schema inspector, and interactive service caller for **V1.1** (`1.1.0`).

[🇬🇧 English](#-english) | [🇮🇹 Italiano](#-italiano)

---

## 🇬🇧 English

This feature branch documents and delivers the **V1.1** (`1.1.0`) visual redesign and ROS 2 inspection/service tools. *(For full repository setup and team conventions, see `dev` / `main` `README.md`.)*

### What Was Added on This Branch
- **Visual Color Coding & Legend (`L`)**: Uniform slate nodes (`#1e293b`), 6-hue topic wires (`WIRE_PALETTE`), distinct pub/sub pins, hollow leaf arrowheads, and the collapsible bottom-left **Legend**.
- **In-Browser Schema Inspector (`GET /api/interface`)**: Inspect `.msg`, `.srv`, and `.action` fields and raw definitions via `mmr_ros_graph/interfaces.py`.
- **Interactive Service Caller (`POST /api/service/call`)**: Invoke live services from the **Selection** sidebar with quick `SetBool`/`Trigger` actions or custom JSON payloads (`start_call_service`).

### Quick Run & Test
```bash
python3 live_graph
python3 -m unittest -v
```

---

## 🇮🇹 Italiano

Questo feature branch introduce la veste grafica **V1.1** (`1.1.0`) e gli strumenti di ispezione interfacce e chiamata servizi ROS 2. *(Per installazione completa e convenzioni del repository fai riferimento a `README.md` su `dev` / `main`.)*

### Modifiche Principali del Branch
- **Codifica Colori & Legenda (`L`)**: Nodi uniformi color ardesia (`#1e293b`), palette a 6 colori per i topic (`WIRE_PALETTE`), porte `In`/`Out` distinte, frecce vuote per i *leaf stub* e legenda richiudibile in basso a sinistra.
- **Ispettore Schemi Interfacce (`GET /api/interface`)**: Mostra campi e definizioni `.msg`, `.srv` e `.action` direttamente nella sidebar **Selection** (`mmr_ros_graph/interfaces.py`).
- **Chiamata Servizi Interattiva (`POST /api/service/call`)**: Esegue servizi ROS 2 dal pannello **Selection** con pulsanti rapidi (`SetBool`, `Trigger`) o editor JSON (`start_call_service`).

### Avvio Rapido e Test
```bash
python3 live_graph
python3 -m unittest -v
```
