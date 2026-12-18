# CLAUDE.md

## What this is

Code and data for the IROS 2026 paper "Tiny Legs or Tiny Wheels? Comparing locomotion
morphologies for 100 mg quadrupeds using real-to-sim system identification" (Robomechanics Lab).
Four magnetically actuated ~100 mg Milliquad robots (one-spoke L1, two-spoke L2, four-spoke L4,
wheel WR) are modelled in MuJoCo. CMA-ES identifies 16 contact/magnetic parameters per terrain
(flat, 1 mm steps, random rough) so that simulated forward speeds match experimental speeds;
the calibrated simulation is then used to estimate pitch RMS and the mechanical cost of
transport (COT). Pure Python, CPU only; no neural networks.

## Build / run (upstream)

- Python 3.12, `uv sync` (dependencies pinned in `uv.lock`: mujoco 3.4.0, cma 4.4.2, scipy,
  matplotlib, scikit-optimize for the `Real` search-space type).
- All commands run from `milliquad_opt/`:
  - Optimise: `python optimizer.py --terrain flat_tg|step_065|rough_tg [--n-calls N --scenes .. --freqs ..] --suffix X`
    (writes `results/<timestamp>_X/`, renders an mp4 of the best candidates, so it needs an OpenGL
    backend: `MUJOCO_GL=egl`).
  - Validate: `python -m analysis.validate_params results/<run> --terrain <t> --csv`
    (5 jittered trials per reference condition, seeds 99999+; writes `*_validation_trajectories.npz`
    and `*_validation_trials.csv` into the run dir).
  - Figures: `python -m analysis.20260303_plot_megacomposite_nocot_065 <flat> <step> <rough>` (Fig. 3)
    and `python -m analysis.plot_cot_065 <flat> <step> <rough>` (Fig. 7). They read the NPZs, which are
    git-ignored, so validation must be run first.

## Architecture

- `milliquad_opt/config.py`: 16-dim search space (`skopt.space.Real`), `sim_params_from_point`.
- `milliquad_opt/config_{flat_tg,step_065,rough_tg}.py`: per-terrain MJCF paths, experimental
  reference speeds, cost function (velocity error, lateral, tumble, yaw, progress terms; Table I weights).
- `milliquad_opt/simulation.py`: MuJoCo rollout with rotating-field magnetic torques on the hip
  magnets (RK4), stuck/tumble detection, optional video recording.
- `milliquad_opt/optimizer.py`: CMA-ES (`cma`) in batches of 16 over a multiprocessing pool.
- `milliquad_opt/analysis/`: validation, trial gating/selection, COT, plotting.
- `milliquad_opt/robots/`: MJCF + STL for the quad (1/2/4 spokes) and wheel robots, terrain scenes.
- `milliquad_opt/results/`: the three canonical runs used in the paper (CMA-ES logs, best params,
  validation trial CSVs; NPZ trajectories not tracked).
- `experimental_data/`: raw tracked trial CSVs and the extractors giving experimental speed/pitch.

## Docker (replication)

- `Dockerfile` (python:3.12-slim-bookworm + uv 0.8.17, `uv sync --frozen` from the upstream lock,
  Mesa EGL for headless MuJoCo rendering on CPU, TeX Gyre fonts for the figures, non-root user).
  The rough-terrain XMLs load their heightfield PNGs from the authors' absolute path
  (`/home/sman/Work/CMU/Research/LEGO-milliquad-mujoco/...`); the image symlinks that path to the
  repo so the tracked XMLs work unchanged (without it every rough trial "crashes").
- `docker/run_demo.sh` (default CMD): CMA-ES smoke generation (README smoke test, flat scene1 @ 10 Hz,
  16 evals) -> `validate_params` on the three canonical runs -> Fig. 3 and Fig. 7 regenerated ->
  `docker/summarize.py` compares Table I, mean velocity errors (6.1 % flat, 11.8 % steps) and the
  WR flat 30 Hz COT (0.45) with the paper; prints `[demo] RESULT: PASS|FAIL`.
  Env: `DEMO_OUT` (output dir; default a temp dir), `DEMO_TRIALS` (default 10), `DEMO_SKIP_SMOKE=1`.

```bash
docker build --progress=plain -t osrr/robomechanics__milliquad_real-to-sim:demo .
mkdir -p out && chmod 777 out
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v "$PWD/out:/out" -e DEMO_OUT=/out \
  osrr/robomechanics__milliquad_real-to-sim:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/robomechanics__milliquad_real-to-sim:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/robomechanics__milliquad_real-to-sim:demo osrr/robomechanics__milliquad_real-to-sim:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
