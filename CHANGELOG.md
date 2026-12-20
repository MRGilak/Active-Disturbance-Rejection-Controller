# Changelog

Versions follow [semantic versioning](https://semver.org/). Dates are year-month-day.

## 2.0.0 (2026-12-20)

### Breaking changes

- `updateTuning` (Python: `update_tuning`) now takes the controller and observer bandwidths `(omega_c, omega_o)` instead of `(Tsettle, kob)`. In Python, `update_tuning(Tsettle=..., kob=...)` with keywords still works.
- Python and MATLAB: the default tuning is now `omega_c = 4`, `omega_o = 40` instead of `Tsettle = 1`, `kob = 10`. Pass `Tsettle` and `kob` to keep the old tuning.
- Python: `initialize` takes `omega_c, omega_o` before `Tsettle, kob`, so pass its arguments by name.
- `getMStates` and `getZStates` (Python: `get_m_states` and `get_z_states`) are replaced by `getObserverStates(layer)` (Python: `get_observer_states`).
- MATLAB: the `Ke` option is removed. Use `b0 / Ke` as `b0`.
- The folders `MATLAB`, `Python` and `Simulink` are now lower case.

### Added

- Any system order in Python and MATLAB, and up to 10 in C++ (previously 4).
- Any number of cascaded observers, with one bandwidth per observer and a choice of the observer used for each state estimate.
- Custom observer and controller gains.
- `omega_c` and `omega_o` can be set directly. `useCascaded` (Python: `use_cascaded`) still selects two observers.
- MATLAB app rewritten: the loop runs in real time, settings can be changed while it runs, plots can be added and rearranged, and runs can be compared.
- MATLAB `adrc.Simulator`, the simulation engine behind the app, and `ADRC.setControlGain`.
- MATLAB Coder support in `matlab/codegen`.
- Discrete cascaded second-order Simulink model.
- Unit tests for Python, C++ and MATLAB, and a test that all implementations give the same results.
- GitHub releases are published to PyPI automatically.

### Changed

- matplotlib and python-control are only installed with `pip install "adrc[demo]"`.
- Tidied the layout of the discrete first-order Simulink model.

### Fixed

- `import adrc` failed after installing 1.0.3 from PyPI.
- scipy is now installed with the Python package.

## Python 1.0.3 (2026-09-11)

### Fixed

- The second observer of the cascaded controller now uses the output estimated by the first observer instead of the measured output.

### Known problems

- `import adrc` fails. Use 2.0.0 or later.

## 1.1.0 (2026-05-10)

Published on PyPI as 1.0.2.

### Added

- C++ implementation.
- Python implementation, available on PyPI.
- Cascaded ADRC for Python, C++, MATLAB and Simulink.

### Changed

- The MATLAB classes moved into the `adrc` package: use `adrc.ADRC` and `adrc.TD`.

## 1.0 (2026-02-02)

First release: ADRC and tracking differentiator in MATLAB, MATLAB app, and Simulink models.
