# Feature: `manual-parameter-apply`

> **Branch:** `feature/manual-parameter-apply` (targets `dev`)
>
> **Prepared by:** Saish Shinde (`saishshinde15`, `392180@studenti.unimore.it`)
>
> **Summary:** Safe manual-apply workflow for node parameters — edits (including boolean toggles) stay local/pending until **`Set`** or **`Apply All (N)`** is clicked.

[🇬🇧 English](#-english) | [🇮🇹 Italiano](#-italiano)

---

## 🇬🇧 English

### Why This Feature Exists
On an autonomous race vehicle, accidental single-click parameter mutations (such as toggling a boolean like `enabled` or typing an incomplete numeric value) are unsafe. All parameter edits stay staged locally in browser memory until an operator confirms them explicitly.

### What This Feature Does & How It Is Implemented
1. **Staged Local Drafts (`mmr_ros_graph/static/app.js`, `mmr_ros_graph/static/style.css`)**:
   - Separates applied live values (`paramCache`) from unapplied local edits (`paramDrafts` `Map<nodeId, Map<name, value>>`), row feedback (`paramStatuses`), and batch lock state (`paramBatchBusy`).
   - Toggling boolean checkboxes, dragging sliders, editing text/numeric/array fields, or pressing `Enter` only updates `paramDrafts` and highlights the row in amber (`pending` pill + `.dirty` card) — **zero automatic `POST /api/params` requests are sent**.
   - Reverting an edit back to its live value (`valuesEqualForParam`) clears that parameter's pending draft automatically.
2. **Explicit `Set` Button on Every Control (Including Booleans)**:
   - Boolean rows render an explicit **`Set`** button alongside the checkbox just like numeric/string controls (`saveParameter`).
   - `coerceParamPayload` blocks empty `""` or non-finite numeric values client-side so JavaScript `Number("")` never silently sends `0`.
3. **Batch `Apply All (N)` & `Discard` Array Pipeline (`applyAllParameters`)**:
   - `getPendingParams(nodeId)` collects dirty edits into an array and `applyAllParameters` awaits `sendParameterUpdate` sequentially so node validation callbacks run deterministically. Accepted changes clear their drafts (`Saved`); rejected ones keep their draft and show the node's `reason` string.
   - **`Discard`** calls `discardNodeParamDrafts(nodeId)` to revert unapplied edits back to live node values.
4. **Live SSE Refresh Survival & RAM-Only Note**:
   - Live SSE graph refreshes preserve unapplied edits in `paramDrafts`.
   - Clicking **`Set`** / **`Apply All`** sends `<node>/set_parameters` (`SetParameters`) updating **only the running node's RAM** (never `.yaml` or `.launch.py` files on disk).

### Verification
```bash
python3 -m unittest test.test_frontend_params -v
```

---

## 🇮🇹 Italiano

### Perché Questa Funzionalità
Su una vettura autonomous da gara, applicare un parametro per errore con un singolo clic (ad esempio disattivando un booleano `enabled` o premendo `Invio` durante la digitazione) non è sicuro. Tutte le modifiche restano in sospeso nel browser fino alla conferma esplicita.

### Cosa Fa e Come È Implementata
1. **Bozze Locali Separate (`mmr_ros_graph/static/app.js`, `mmr_ros_graph/static/style.css`)**:
   - Separa i valori live (`paramCache`) dalle modifiche locali non ancora applicate (`paramDrafts` `Map<nodeId, Map<nome, valore>>`), dallo stato per riga (`paramStatuses`) e dal blocco batch (`paramBatchBusy`).
   - Checkbox booleane, slider, campi numerici/testuali o il tasto `Invio` aggiornano solo `paramDrafts` evidenziando la scheda in ambra (badge `pending` + classe `.dirty`), **senza inviare automaticamente richieste `POST /api/params`**.
   - Riportando il valore a quello attivo sul nodo (`valuesEqualForParam`), la bozza viene rimossa automaticamente.
2. **Pulsante `Set` Esplicito su Ogni Controllo (Inclusi i Booleani)**:
   - Anche i parametri booleani hanno il pulsante **`Set`** (`saveParameter`).
   - `coerceParamPayload` blocca lato client campi numerici vuoti o non finiti evitando che JavaScript converta `""` in `0`.
3. **Applicazione Sequenziale `Apply All (N)` & `Discard` (`applyAllParameters`)**:
   - `getPendingParams(nodeId)` raccoglie in un array tutte le bozze modificate e `applyAllParameters` esegue `sendParameterUpdate` in sequenza: i parametri accettati diventano `Saved`, quelli rifiutati mantengono bozza e motivo di errore del nodo.
   - **`Discard`** annulla tutte le bozze locali non applicate ripristinando i valori correnti del nodo.
4. **Persistenza durante SSE & Nota RAM-Only**:
   - Gli aggiornamenti live SSE non cancellano le bozze in `paramDrafts`.
   - I pulsanti **`Set`** / **`Apply All`** chiamano `<node>/set_parameters` (`SetParameters`) modificando **solo la RAM del nodo attivo**, mai i file `.yaml` o `.launch.py` su disco.

### Verifica
```bash
python3 -m unittest test.test_frontend_params -v
```
