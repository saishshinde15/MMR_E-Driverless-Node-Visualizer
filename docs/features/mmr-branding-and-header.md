# Feature: `mmr-branding-and-header`

> **Branch:** `feature/mmr-branding-and-header` (off `dev`)
>
> **Prepared by:** Saish Shinde (`saishshinde15`, `392180@studenti.unimore.it`)
>
> **Summary:** Official **MoRe Modena Racing (MMR) E-Driverless** logo and favicon assets hosted locally, redesigned flat engineering header bar with subtle status chips and Italian tricolor accent stripe, plus `localStorage`-persisted **Branding & header** customization inside **Tools**.

[🇬🇧 English](#-english) | [🇮🇹 Italiano](#-italiano)

---

## 🇬🇧 English

### What Changed
1. **Official Local MMR Assets (`mmr_ros_graph/static/`, `setup.py`, `mmr_ros_graph/server.py`)**:
   - Bundled official MoRe Modena Racing artwork fetched from `https://www.moremodenaracing.it/` locally so the visualizer requires zero external network/CDN requests on the car PC:
     - `mmr-logo.png` — E-Driverless car mark (light strokes on dark chrome, preserving the blue lightning bolt and amber LiDAR sweep).
     - `mmr-logo-classic.png` — Classic monochrome MMR silhouette + wordmark.
     - `mmr-favicon.png` — `64×64` dark rounded square favicon with the E-Driverless mark and tricolor bar (served at both `/mmr-favicon.png` and `/favicon.ico`).
   - Added explicit `image/png` routes in `mmr_ros_graph/server.py` and registered all three PNGs in `setup.py` `package_data`.
2. **Telemetry-Grade Header Bar (`index.html`, `style.css`)**:
   - Replaced plain `MMR ROS Graph` text and bright solid pills with the official MMR emblem, stacked `MMR E-Driverless` / `ROS Graph` typography, hairline vertical dividers, and a restrained `150px` left-aligned Italian tricolor accent edge.
   - Replaced solid green/red pills on `#live` and `#diag-pill` with flat bordered translucent indicator chips featuring `6px` status dots and monospace `tabular-nums` metrics.
   - Matched top-bar form controls (`View`, `Search`, `Panel`) to the `#141920` dark activity-rail palette with `--accent-on-dark` focus rings.
3. **Workspace & Branding Customization (`index.html`, `style.css`, `app.js`)**:
   - Added a **Branding & header** section inside the **Tools** menu, persisted in `localStorage` under `mmr-ros-graph-state-v1` (`branding` object, backward-compatible with older saved layouts):
     - **Team title** & **Session / car label** (e.g. `M26-DL · Track Test`), updating both header and browser tab title live.
     - **Logo mark**: `E-Driverless`, `Classic MMR`, or `Text only`.
     - **Accent color**: 5 muted motorsport swatches (`MMR Blue`, `Racing Red`, `Telemetry Teal`, `Track Amber`, `Neutral Slate`) bound to `--accent` / `--accent-on-dark` across active rail bars, sub-tab underlines, header toggle border, checkboxes, and focus rings.
     - **Canvas grid**: `Lines`, `Dots`, or `None`.
     - **Tricolor accent strip** toggle and **Compact header** (`40px` single-line top bar) toggle.
     - **Reset branding defaults** button.

### Verification
- `node --check mmr_ros_graph/static/app.js`
- `python3 -m unittest discover -s test -t . -v` (includes binary PNG route assertions for `/mmr-logo.png`, `/mmr-logo-classic.png`, `/mmr-favicon.png`, and `/favicon.ico`, plus out-of-range parameter validation checks).

### Additional Fixes Included on This Branch
- **Free 4-direction canvas dragging (`app.js`)**: Removed the `Math.max(16, ...)` coordinate floor from `loadState`, node drag (`pointermove`), keyboard nudging (`ArrowLeft`/`ArrowUp`), and namespace group dragging (`groupDrag`) so nodes and group frames move freely upward/leftward as well as downward/rightward without detaching.
- **Numeric parameter range enforcement (`app.js`, `style.css`, `test_frontend_params.py`)**: Bounded `int`/`double` inputs now set `min`/`max`/`step`, display their `Range: from – to` hint, clamp the synced slider, flag out-of-range edits live (`invalid` / `aria-invalid="true"`), disable `Set`, and block both `Set` and `Apply All` client-side in `coerceParamPayload()`.

---

## 🇮🇹 Italiano

### Cosa È Cambiato
1. **Asset Ufficiali MMR Locali (`mmr_ros_graph/static/`, `setup.py`, `mmr_ros_graph/server.py`)**:
   - Integrati in locale i loghi ufficiali **MoRe Modena Racing** scaricati da `https://www.moremodenaracing.it/` (nessuna dipendenza di rete/CDN sul PC vettura):
     - `mmr-logo.png` — Marchio E-Driverless per header scuro (silhouette chiara con fulmine blu e fascio LiDAR ambra).
     - `mmr-logo-classic.png` — Versione classica monocromatica MMR.
     - `mmr-favicon.png` — Favicon `64×64` con marchio E-Driverless e banda tricolore (servita su `/mmr-favicon.png` e `/favicon.ico`).
   - Aggiunte le route esplicite `image/png` in `mmr_ros_graph/server.py` e i file PNG in `package_data` dentro `setup.py`.
2. **Header Telemetrico Professionale (`index.html`, `style.css`)**:
   - Sostituiti il testo semplice e le pillole piene con il marchio ufficiale MMR, gerarchia tipografica `MMR E-Driverless` / `ROS Graph`, separatori verticali sottili e una sobria banda tricolore italiana da `150px` sotto il logo.
   - Trasformati `#live` e `#diag-pill` in indicatori piatti bordati con pallino di stato da `6px` e metriche monospace (`tabular-nums`).
   - Allineati i controlli (`View`, `Search`, `Panel`) alla palette scura `#141920` della barra laterale.
3. **Personalizzazione Branding & Header (`index.html`, `style.css`, `app.js`)**:
   - Aggiunta la sezione **Branding & header** nel menu **Tools**, salvata in `localStorage` (`branding` dentro `mmr-ros-graph-state-v1`):
     - **Team title** e **Session / car label** (es. `M26-DL · Track Test`), aggiornati in tempo reale nell'header e nel titolo della scheda del browser.
     - **Logo mark**: `E-Driverless`, `Classic MMR` o `Text only`.
     - **Accent color**: 5 tinte motorsport (`MMR Blue`, `Racing Red`, `Telemetry Teal`, `Track Amber`, `Neutral Slate`) applicate tramite `--accent` e `--accent-on-dark`.
     - **Canvas grid**: `Lines`, `Dots` o `None`.
     - Toggle per **Tricolor accent strip**, **Compact header** (`40px`) e pulsante **Reset branding defaults**.

### Verifica
- `node --check mmr_ros_graph/static/app.js`
- `python3 -m unittest discover -s test -t . -v`

### Correzioni Aggiuntive Incluse in Questo Branch
- **Trascinamento libero in tutte e 4 le direzioni (`app.js`)**: Rimosso il limite `Math.max(16, ...)` da `loadState`, trascinamento nodi, spostamento da tastiera (`ArrowLeft`/`ArrowUp`) e trascinamento dei gruppi namespace (`groupDrag`).
- **Validazione limiti parametri numerici (`app.js`, `style.css`, `test_frontend_params.py`)**: I campi `int`/`double` con range ROS 2 impostano ora `min`/`max`/`step`, mostrano il range consentito, evidenziano live i valori fuori limite (`invalid` / `aria-invalid="true"`), disabilitano `Set` e bloccano `Set`/`Apply All` lato client.
