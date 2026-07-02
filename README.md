# state_space_setup_assistant

A MoveIt2-Setup-Assistant-style **web wizard** for the state-space control
framework: load a URDF, validate it for control use, pick the operating point
(with an automatic equilibrium finder), linearize via `urdf_state_space`,
design and benchmark controllers via `state_space_control`, and export a
reproducible config bundle.

```
ros2 run state_space_setup_assistant ss_setup_assistant \
    --urdf package://rws_description/urdf/rws.urdf
```

Then open http://127.0.0.1:8060/ (a browser tab opens automatically unless
`--no-browser`). **One browser tab at a time** — the server keeps a single
wizard session; a second tab shares and clobbers the same state.

## The seven steps

1. **Robot & validation** — load by path or `package://` URI (arg-less xacro
   works too). The URDF is checked immediately: positive masses,
   positive-definite inertia + triangle inequality, disconnected links,
   missing limits, `<mimic>`/continuous joints, Pinocchio build. Errors block
   the wizard; warnings don't.
2. **Joints & operating point** — actuated checkboxes, per-joint damping,
   q_eq sliders (clamped to URDF limits) driving the 3D view live.
   *Auto-compute equilibrium* solves for the unactuated joints so they need
   no holding torque (`scipy.optimize.least_squares` on the gravity residual,
   indexed through Pinocchio's own `idx_q`/`idx_v`).
3. **Outputs** — which joint positions (and optionally velocities) appear in y.
4. **Linearize** — writes `model.yaml` and runs it through
   `urdf_state_space.build_from_yaml`, so the exported file is byte-identical
   to what produced the on-screen A/B/C/D, pole map, controllability/
   observability badges and equilibrium warnings.
5. **Controller** — any design registered in `state_space_control`
   (`lqr`, `lqg`, `pid`, `hinf_mixsyn`, …); the spec is written to
   `design.yaml` and read back exactly like `ss_design` does. New plugins
   (`@register('name')` + one module under `controllers/`) appear here
   automatically.
6. **Benchmark** — synthesizes several controllers and compares them on **one
   shared simulation grid** (same integration, same units): settling time,
   overshoot, control effort ∫u²dt, peak sensitivity Ms, gain/phase margins
   (SISO loops). Failed syntheses become table rows, not crashes.
7. **Export** — `model.yaml`, `design.yaml`, `plant.npz`, `controller.npz`,
   `validation.md`, `benchmark.md` (+ traces), `summary.txt` with the
   reproduction commands:

   ```
   ros2 run urdf_state_space urdf2ss model.yaml
   ros2 run state_space_control ss_design plant.npz design.yaml -o controller.npz
   ```

## Notes and limitations (v1)

- Meshes are served from package share directories, so the workspace must be
  **built and sourced** for the 3D view; without it the wizard still works,
  the viewer just shows frames only.
- Single operating point per run (multi-point/gain scheduling: future work;
  export one directory per operating point).
- Continuous joints: q_eq unsupported (Pinocchio nq=2); mimic joints are
  ignored by Pinocchio — both are flagged by validation.
- xacro files must build without arguments.
- The PID plugin is a *regulator about the operating point*
  (`u = u_eq + PID(−δy)`), like every design here — not a setpoint tracker.
- `hinf_mixsyn` can legitimately fail on plants with poles on the imaginary
  axis (e.g. an azimuth joint with no gravity feedback has a structural pole
  at the origin) — the rank-condition error from slycot is reported in place.

## Tests

```
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest \
    src/state_space_setup_assistant/test/ \
    src/state_space_control/test/test_pid.py
```

Backend and API are fully covered headlessly (Flask test client + inline
URDFs). WebGL/slider interaction cannot run headlessly; manual checklist:

- [ ] robot renders after Load; status shows "robot loaded"
- [ ] q_eq sliders move the corresponding joint in the 3D view
- [ ] slider ranges match the URDF `<limit>` values
- [ ] "Auto-compute equilibrium" animates sliders to the solution
- [ ] pole map, step-response and benchmark plots render
- [ ] browser reload rehydrates the current wizard state

## Vendored frontend libraries

`static/js/vendor/` pins `three@0.160.0` and `urdf-loader@0.12.6` (see
`VERSIONS`); no build toolchain, no CDN at runtime — the page is fully
self-hosted.
