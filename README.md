# Feature Branch: `feature/mmr-branding-and-header`

> **Feature:** Official MMR E-Driverless Logo, Header Redesign & Branding Customization
>
> **Branch:** `feature/mmr-branding-and-header` → PR target: `dev`
>
> **Prepared by:** Saish Shinde (`saishshinde15`, `392180@studenti.unimore.it`)
>
> **Detailed Feature Doc:** [docs/features/mmr-branding-and-header.md](docs/features/mmr-branding-and-header.md)

[🇬🇧 English](#-english) | [🇮🇹 Italiano](#-italiano)

---

## 🇬🇧 English

### Feature Scope
Replaces the plain text header and solid status pills with the official **MoRe Modena Racing (MMR) E-Driverless** logo mark, locally bundled favicon, flat engineering status chips, a subtle Italian tricolor edge, and `localStorage`-saved **Branding & header** customization inside **Tools**.

### Key Changes
- **Local Official MMR Assets**: Added `mmr-logo.png`, `mmr-logo-classic.png`, and `mmr-favicon.png` under `mmr_ros_graph/static/` (zero external CDN dependency), registered in `setup.py` `package_data`, and served via explicit `image/png` routes (plus `/favicon.ico` alias) in `mmr_ros_graph/server.py`.
- **Refined Header Bar (`index.html`, `style.css`)**: Paired the crisp car emblem with `MMR E-Driverless` / `ROS Graph` typography, vertical hairline separators, a `150px` tricolor bottom edge, `#141920` dark surface matching the activity rail, and translucent bordered `#live` / `#diag-pill` indicator chips with `6px` status dots and monospace `tabular-nums`.
- **Branding Customization (`Tools → Branding & header`)**: Editable team title & session/car label (updates header + browser tab title), logo style (`E-Driverless` / `Classic MMR` / `Text only`), 5 motorsport accent swatches (`--accent` / `--accent-on-dark`), canvas grid style (`Lines` / `Dots` / `None`), tricolor strip toggle, compact `40px` header toggle, and reset button.
- **Tests (`test/test_backend_and_server.py`, `test/test_frontend_params.py`)**: Verified `/` references `/mmr-logo.png` and `/mmr-favicon.png`, all image routes return `200 OK` with valid PNG magic bytes, and out-of-range parameter values are blocked client-side.
- **Canvas & Parameter Bug Fixes (`app.js`, `style.css`)**: Removed the `Math.max(16, ...)` drag floor so nodes/groups move freely up and left as well as down and right, and enforced ROS 2 descriptor `min`/`max` bounds on numeric parameter input boxes (live `invalid` highlight, disabled `Set`, blocked `Apply All`).

### Run & Test
```bash
python3 live_graph
node --check mmr_ros_graph/static/app.js
python3 -m unittest discover -s test -t . -v
```

*(Note: Restart `live_graph` after pulling this branch so `server.py` registers the new `/mmr-*.png` routes.)*

---

## 🇮🇹 Italiano

### Ambito della Feature
Sostituisce l'header testuale semplice e le pillole piene con il logo ufficiale **MoRe Modena Racing (MMR) E-Driverless**, favicon servita in locale, indicatori di stato piatti da telemetria, una sobria banda tricolore italiana e personalizzazione **Branding & header** dentro **Tools** salvata in `localStorage`.

### Modifiche Principali
- **Asset Ufficiali MMR Locali**: Aggiunti `mmr-logo.png`, `mmr-logo-classic.png` e `mmr-favicon.png` in `mmr_ros_graph/static/` (nessun CDN esterno), registrati in `setup.py` e serviti con route `image/png` (incluso `/favicon.ico`) in `mmr_ros_graph/server.py`.
- **Nuova Barra Superiore (`index.html`, `style.css`)**: Logo E-Driverless affiancato da `MMR E-Driverless` / `ROS Graph`, separatori sottili, bordo inferiore tricolore da `150px`, sfondo `#141920` coerente con l'activity rail e indicatori `#live` / `#diag-pill` bordati con pallino da `6px`.
- **Personalizzazione (`Tools → Branding & header`)**: Titolo team e label sessione/vettura (aggiorna header e titolo tab), stile logo (`E-Driverless` / `Classic MMR` / `Text only`), 5 colori accento, stile griglia (`Lines` / `Dots` / `None`), toggle tricolore, modalità header compatto (`40px`) e pulsante di reset.
- **Test (`test/test_backend_and_server.py`, `test/test_frontend_params.py`)**: Verificato che `/` includa i percorsi logo/favicon, che tutte le route immagini rispondano `200 OK` con byte PNG validi e che i parametri fuori limite vengano bloccati lato client.
- **Correzioni Canvas e Parametri (`app.js`, `style.css`)**: Rimosso il blocco `Math.max(16, ...)` sul trascinamento (i nodi/gruppi si muovono liberamente anche verso l'alto/sinistra) e applicati i limiti `min`/`max` ROS 2 ai campi numerici dei parametri (`invalid` live, `Set` disabilitato, `Apply All` bloccato).

### Avvio e Test
```bash
python3 live_graph
node --check mmr_ros_graph/static/app.js
python3 -m unittest discover -s test -t . -v
```
