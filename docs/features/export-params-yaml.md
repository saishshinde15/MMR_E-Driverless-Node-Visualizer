# Feature: `export-params-yaml`

> **Branch:** `feature/export-params-yaml` (targets `dev`)
>
> **Prepared by:** Saish Shinde (`saishshinde15`, `392180@studenti.unimore.it`)
>
> **Summary:** In-browser **Export YAML** button downloading live node parameters in standard ROS 2 `ros__parameters` YAML format, while keeping bench/trackside parameter tuning RAM-only until explicitly exported.

[🇬🇧 English](#-english) | [🇮🇹 Italiano](#-italiano)

---

## 🇬🇧 English

### RAM vs. YAML File Behavior (and What Gets Downloaded)
- **Clicking `Set` or `Apply All` updates RAM only:** `saveParameter` / `applyAllParameters` (`POST /api/params` → `<node>/set_parameters`) writes only to the running node's memory (RAM). Existing `.yaml` config files or `.launch.py` files in your repository are never modified on disk.
- **Clicking `Export YAML` downloads a new browser file (`<ns>_<node>_params.yaml`):**

**Does the downloaded YAML have the changed parameters?**  
**Yes — as long as you applied them first.**

1. **Edited + clicked `Set` or `Apply All` (and got `Saved`):** **Yes** — the downloaded YAML **has the changed values**, because `sendParameterUpdate` updates `param.value` in `paramCache` and `exportNodeParamsYaml` writes those live values.
2. **Edited only in the UI (`pending` badge) without clicking `Set` / `Apply All`, or `Rejected` by the node:** **No** — the downloaded YAML still contains the node's previous live value (those unapplied entries stay in `paramDrafts` and are excluded, with an `unapplied drafts excluded` warning shown under **Parameters**).

### How It Is Implemented (`mmr_ros_graph/static/app.js`, `mmr_ros_graph/static/style.css`)
- **`buildRos2ParamsYaml(nodeId, parameters)`**: Serializes displayed applied parameters into standard `/<ns>/<node>:` → `ros__parameters:` YAML, expanding dotted parameter names (`pid.kp`, `qos_overrides.*`) into nested YAML mappings.
- **ROS 2 YAML Parser Type Fidelity**:
  - `yamlFormatDouble` enforces `.0` on whole-number `double` and `double_array` entries (`5` → `5.0`, `[1, 2.5]` → `[1.0, 2.5]`) so `rcl_yaml_param_parser` never misreads them as integers and fails startup with `InvalidParameterTypeException`.
  - `yamlFormatString` single-quotes strings (`'true'`, escaping `'` as `''`) or uses JSON escaping for control characters; `yamlQuoteKey` protects reserved YAML keys.
- **`exportNodeParamsYaml(nodeId, parameters, statusNode)`**: Downloads the generated file via `downloadTextFile` (`paramsYamlFilename`) and checks `getPendingParams(nodeId).length` to display the `.param-export-status` banner warning whenever unapplied drafts were excluded.

### Reloading Exported Parameters in ROS 2
```bash
ros2 run <package> <executable> --ros-args --params-file <ns>_<node>_params.yaml
```

### Verification
```bash
python3 -m unittest test.test_frontend_params -v
```

---

## 🇮🇹 Italiano

### Comportamento RAM vs. File YAML (e Contenuto del File Esportato)
- **Cliccare `Set` o `Apply All` aggiorna solo la RAM:** `saveParameter` / `applyAllParameters` (`POST /api/params` → `<node>/set_parameters`) aggiorna esclusivamente la memoria (RAM) del nodo in esecuzione, senza modificare file `.yaml` o `.launch.py` su disco.
- **Cliccare `Export YAML` scarica un nuovo file dal browser (`<ns>_<node>_params.yaml`):**

**Il file YAML scaricato contiene i parametri modificati?**  
**Sì — purché siano stati prima applicati.**

1. **Modificato + cliccato `Set` o `Apply All` (con stato `Saved`):** **Sì** — lo YAML scaricato **contiene i nuovi valori**, perché `sendParameterUpdate` aggiorna `param.value` in `paramCache` e `exportNodeParamsYaml` serializza quei valori live.
2. **Modificato solo nella UI (badge `pending`) senza cliccare `Set` / `Apply All`, oppure `Rejected` dal nodo:** **No** — lo YAML scaricato contiene ancora il valore live precedente del nodo (le bozze non applicate restano in `paramDrafts` ed erano escluse, con l'avviso `unapplied drafts excluded` sotto **Parameters**).

### Dettagli di Implementazione (`mmr_ros_graph/static/app.js`, `mmr_ros_graph/static/style.css`)
- **`buildRos2ParamsYaml(nodeId, parameters)`**: Serializza i parametri applicati in formato ROS 2 `/<ns>/<node>:` → `ros__parameters:`, annidando automaticamente i nomi con punti (`pid.kp`, `qos_overrides.*`).
- **Compatibilità Tipi con `rcl_yaml_param_parser`**:
  - `yamlFormatDouble` aggiunge `.0` a `double` e `double_array` con valore intero (`5` → `5.0`) per evitare errori `InvalidParameterTypeException` all'avvio.
  - `yamlFormatString` quota le stringhe (`'true'`) in modo sicuro; `yamlQuoteKey` protegge eventuali chiavi YAML riservate.
- **`exportNodeParamsYaml`**: Avvia il download tramite `downloadTextFile` e controlla `getPendingParams(nodeId).length` mostrando il banner `.param-export-status` se ci sono bozze escluse.

### Ricaricamento in ROS 2
```bash
ros2 run <package> <executable> --ros-args --params-file <ns>_<node>_params.yaml
```

### Verifica
```bash
python3 -m unittest test.test_frontend_params -v
```
