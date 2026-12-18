# `feature/export-params-yaml` — MMR E-Driverless Node Visualizer (`mmr_ros_graph`)

> **Feature Branch:** `feature/export-params-yaml` (targets `dev`)
>
> **Prepared by:** Saish Shinde (`saishshinde15`, `392180@studenti.unimore.it`)
>
> **Feature Document:** [docs/features/export-params-yaml.md](docs/features/export-params-yaml.md)
>
> **Summary:** Browser **Export YAML** button downloading live node parameters in standard ROS 2 `ros__parameters` YAML format.

[🇬🇧 English](#-english) | [🇮🇹 Italiano](#-italiano)

---

## 🇬🇧 English

This feature branch adds browser-side **Export YAML** so tuned node parameters in RAM can be downloaded as a ROS 2 `--params-file` YAML snapshot. *(For full repository setup and team workflow, see `dev` / `main` `README.md`.)*

### RAM vs. Exported YAML — Two Possibilities
Clicking **`Set`** or **`Apply All`** writes only to the running node's **RAM** (`<node>/set_parameters`), never overwriting tracked `.yaml` or `.launch.py` files on disk.

When you click **Export YAML** (`<ns>_<node>_params.yaml`), **does the downloaded YAML have the changed parameters?**  
**Yes — as long as you applied them first.**

1. **Edited + clicked `Set` or `Apply All` (and got `Saved`):** **Yes**, the downloaded YAML **has the changed values**, because `sendParameterUpdate` updates `param.value` in `paramCache` and `exportNodeParamsYaml` writes those live values.
2. **Edited only in the UI (`pending` badge) without clicking `Set` / `Apply All`, or `Rejected` by the node:** **No**, the downloaded YAML still contains the node's previous live value (those unapplied entries stay in `paramDrafts` and are excluded, with an `unapplied drafts excluded` warning shown under **Parameters**).

### Implementation Summary
- **Browser `Export YAML` (`static/app.js`, `static/style.css`)**: Added **Export YAML** (`exportNodeParamsYaml` / `buildRos2ParamsYaml`) in the **Parameters** header, nesting dotted parameter names (`pid.kp`, `qos_overrides.*`).
- **ROS 2 Type Safety (`yamlFormatDouble`, `yamlFormatString`)**: Preserves `.0` on integer-valued `double` / `double_array` parameters (`5` → `5.0`) so `rcl_yaml_param_parser` loads cleanly with `--ros-args --params-file`.
- **Tests & Operational Docs**: Added YAML download and draft-exclusion tests in [test/test_frontend_params.py](test/test_frontend_params.py) and updated [docs/cases.md](docs/cases.md) and [docs/future.md](docs/future.md).

### Quick Run & Test
```bash
python3 live_graph
python3 -m unittest -v
```

---

## 🇮🇹 Italiano

Questo feature branch aggiunge il pulsante **Export YAML** nel browser per scaricare i parametri attivi in RAM in formato `--params-file` per ROS 2. *(Per installazione completa e convenzioni fai riferimento a `README.md` su `dev` / `main`.)*

### RAM vs. YAML Esportato — Due Possibilità
Cliccare **`Set`** o **`Apply All`** aggiorna solo la **RAM** del nodo (`<node>/set_parameters`), senza sovrascrivere file `.yaml` o `.launch.py` su disco.

Quando clicchi **Export YAML** (`<ns>_<node>_params.yaml`), **il file YAML scaricato contiene i parametri modificati?**  
**Sì — purché siano stati prima applicati.**

1. **Modificato + cliccato `Set` o `Apply All` (con stato `Saved`):** **Sì**, lo YAML scaricato **contiene i valori modificati**, perché `sendParameterUpdate` aggiorna `param.value` in `paramCache` e `exportNodeParamsYaml` scrive quei valori live.
2. **Modificato solo nella UI (badge `pending`) senza cliccare `Set` / `Apply All`, oppure `Rejected` dal nodo:** **No**, lo YAML scaricato contiene ancora il valore live precedente del nodo (le bozze non applicate restano in `paramDrafts` e vengono escluse, mostrando l'avviso `unapplied drafts excluded` sotto **Parameters**).

### Sintesi Implementazione
- **Pulsante `Export YAML` (`static/app.js`, `static/style.css`)**: Scarica `<ns>_<node>_params.yaml` tramite `exportNodeParamsYaml` / `buildRos2ParamsYaml`, annidando i nomi con punti (`pid.kp`, `qos_overrides.*`).
- **Sicurezza Tipi ROS 2 (`yamlFormatDouble`, `yamlFormatString`)**: Forza `.0` su `double` e `double_array` interi (`5` → `5.0`) per compatibilità con `rcl_yaml_param_parser`.
- **Test & Documentazione**: Estesi i test in [test/test_frontend_params.py](test/test_frontend_params.py) e aggiornati [docs/cases.md](docs/cases.md) e [docs/future.md](docs/future.md).

### Avvio Rapido e Test
```bash
python3 live_graph
python3 -m unittest -v
```
