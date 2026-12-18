# `feature/manual-parameter-apply` — MMR E-Driverless Node Visualizer (`mmr_ros_graph`)

> **Feature Branch:** `feature/manual-parameter-apply` (targets `dev`)
>
> **Prepared by:** Saish Shinde (`saishshinde15`, `392180@studenti.unimore.it`)
>
> **Feature Document:** [docs/features/manual-parameter-apply.md](docs/features/manual-parameter-apply.md)
>
> **Summary:** Explicit button-driven parameter application (`Set` / `Apply All (N)` / `Discard`) with draft preservation and zero auto-writes.

[🇬🇧 English](#-english) | [🇮🇹 Italiano](#-italiano)

---

## 🇬🇧 English

This feature branch implements safe, explicit parameter updates in the node inspector. *(For full project setup and team conventions, see `dev` / `main` `README.md`.)*

### What Was Added on This Branch
- **Zero Automatic Parameter Writes**: Boolean checkboxes, sliders, inputs, and `Enter` never send `POST /api/params`; edits wait locally in `paramDrafts` (`pending` badge + amber highlight).
- **Explicit `Set`, `Apply All (N)`, and `Discard`**: Every row (including booleans) exposes a **`Set`** button; **`Apply All (N)`** sends all staged edits sequentially (`applyAllParameters`); **`Discard`** cancels pending edits.
- **Draft Survival & RAM-Only Safety**: Live SSE graph updates keep unapplied drafts intact; applying updates writes only to the running node's RAM via `<node>/set_parameters`.
- **Frontend Regression Tests**: Added browser-free Node `vm` test suite in [test/test_frontend_params.py](test/test_frontend_params.py).

### Quick Run & Test
```bash
python3 live_graph
python3 -m unittest -v
```

---

## 🇮🇹 Italiano

Questo feature branch introduce l'aggiornamento manuale esplicito dei parametri nell'ispettore nodi. *(Per installazione completa e convenzioni fai riferimento a `README.md` su `dev` / `main`.)*

### Modifiche Principali del Branch
- **Nessuna Scrittura Automatica**: Checkbox booleane, slider, input e tasto `Invio` non inviano richieste `POST /api/params`; le modifiche restano in `paramDrafts` (badge `pending`).
- **Pulsanti Espliciti `Set`, `Apply All (N)` e `Discard`**: Ogni parametro (inclusi i booleani) ha il pulsante **`Set`**; **`Apply All (N)`** invia in sequenza tutte le bozze (`applyAllParameters`); **`Discard`** le annulla.
- **Sicurezza SSE & RAM-Only**: Gli aggiornamenti SSE preservano le bozze locali; l'applicazione aggiorna solo la RAM del nodo via `<node>/set_parameters`.
- **Test Frontend**: Aggiunta la suite di test in [test/test_frontend_params.py](test/test_frontend_params.py).

### Avvio Rapido e Test
```bash
python3 live_graph
python3 -m unittest -v
```
