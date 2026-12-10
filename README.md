# Quarter-Car Suspension Model

MATLAB/Simulink study of a **quarter-car suspension** for vehicle dynamics: passive response to a road bump, plus **PID** and **LQR** active control strategies.

## Repository structure

```
.
├── passive_response.m              Passive suspension response to a road bump
├── passive_results.mat             Saved results of the passive simulation
└── matlab/
    └── controllers/
        ├── LQR_Group.m             LQR controller design and simulation
        ├── PID_Group.m             PID controller design and simulation
        └── control_settings.m      Settings shared by every controller
```

## Requirements

- MATLAB **R2020a** or newer
- Control System Toolbox (`ss`, `lsim`, `lqr`)

## How to run

### Passive suspension

Place these files in the **same folder**:

- `passive_response.m`
- `model1.m`
- `bump_road.m`

Open `passive_response.m` and press **Run**.

### Controllers (PID / LQR)

`PID_Group.m` and `LQR_Group.m` verify at runtime that all dependencies are in the same folder and stop with an error if one is missing. Place these files together:

- `PID_Group.m`
- `LQR_Group.m`
- `control_settings.m`
- `model1.m`
- `bump_road.m`

Then open either controller script and press **Run**.

> **Note:** `model1.m` and `bump_road.m` are not included in this repository yet.
> They define the plant parameters, the state-space matrices, the force limits and the road profile, so the scripts cannot run without them.

## Design notes

- **`control_settings.m`** is the single source of truth for settings shared by more than one controller. Change a value there only — the PID, LQR and MPC scripts all read it, so they stay consistent.
- Physical parameters, state-space matrices and actuator limits (`Fmax`, `tmax`) live in `model1.m`.
- The road profile (time vector `t` and bump height `zr`) lives in `bump_road.m`.
- Settings used by a single controller (for example the PID filter or gain bounds) stay in that controller's script.
- Tyre damping is neglected in the plant model.
- Actuator force is hard-clipped to the limits defined in `model1.m`.

## Simulation outputs

Each controller run creates a timestamped results folder (for example `PID_group_results_YYYYMMDD_HHMMSS/`) containing the `.mat` results, the generated figures and a copy of the scripts used, so every run is reproducible.

Simulink build artefacts (`slprj/`, `*.slxc`) are excluded via `.gitignore`.
