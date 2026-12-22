# Results

Everything here is produced by the scripts in [`experiments`](../experiments)
and is overwritten when they run again.

`data/` holds the raw numbers: CSV time series and tables, and one
`*_summary.json` per experiment with the values quoted in
[`docs/calculations`](../docs/calculations).

| Prefix | Script |
|---|---|
| `model_*` | `model_verification.py` |
| `balance_*` | `balance_push.py` |
| `gait_*` | `gait_preview.py` |
| `jump_*` | `jump_experiment.py` |
| `walk_*` | `walk_mujoco.py` |
| `sensor_*` | `sensor_capture.py` (the `.npz` capture), `sensor_validation.py` |
| `isaac_model_check.json` | `isaac/check_usd_model.py` |
| `engine_<engine>_*` | `isaac/run.py` (the experiments over the MuJoCo or Isaac Sim engine) |

`graphs/` holds the figures (PNG, 200 dpi). In every figure the plan or
prediction is dashed and the measurement solid, and limits are grey dashed
lines with their value written on them.
