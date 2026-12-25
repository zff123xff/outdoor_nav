# Offline road GPS reference optimization

This tool uses the saved GPS control points and unchanged map XYZ coordinates
to fit a robust, unit-scale planar rigid transform. It is not a ROS node and
does not require ROS, SciPy, FCU connectivity, or a workspace build.

From the project root:

```bash
python3 scripts/optimize_road_gps.py --input map/my_map/net.yaml
# Optional custom paths and Huber thresholds (metres):
python3 scripts/optimize_road_gps.py --input map/my_map/net.yaml \
  --output map/my_map/net_calibrated.yaml \
  --report map/my_map/gps_fit_report.json \
  --horizontal-delta 0.5 --vertical-delta 1.0 --min-baseline 5
```

The default creates `net_optimized.yaml` and `net_optimized_report.json`.
Neither the original file nor any existing output/report will be overwritten.
Choose a new filename for another run. Use the **original measured** references
for future fits; refitting corrected coordinates will not recover measurement
uncertainty. The standard `net.yaml` section format is not YAML syntax:
the `gps_reference:` rows contain node ID, latitude, longitude and altitude.
Only these rows are changed; all other lines, map geometry, edge connections,
reference IDs and reference order are preserved. Legacy version-1
`road_network.json` is also supported using its `net_meta.gps_reference` rows;
the output stays JSON and retains all other fields. GPS-road runtime itself
requires `net.yaml`; JSON is for the editor/import workflow.

## Model

Fit ENU XY = R(yaw) * (map XY - first map XY) + translation using iterative
reweighted least squares with a radial Huber loss (equal initial weights).
Independently fit the vertical difference using scalar Huber loss:
ENU Z = map Z - first map Z + vertical translation. No scale, roll or pitch
is estimated. The map node locations are assumed accurate, with GPS measured
at the same physical point (account for antenna lever arm before collection).
Use the same altitude datum and units as the navigation stack.

The script reuses the project's spherical LLA/ENU projection and recenters it
on the **optimized first reference LLA**, rather than constraining the fit to its
noisy observation. The exported coordinates are generated in that frame and
validated by the existing `road_reference_frame()` navigation parser. The
first physical map node is unchanged; its LLA becomes the new ENU/FCU origin.
The remaining nodes are reconstructed using the fitted yaw and exact relative Z.

At least three distinct horizontal map locations and a baseline of 5 m are
required by default. More widely spaced, independently measured RTK Fixed
references (preferably 5–10 or more) are recommended. The Huber thresholds
are engineering defaults, not sensor covariance estimates; adjust them to
the observed measurement uncertainty. A horizontal/vertical outlier flag
means the corresponding residual exceeds three times its Huber threshold.
Flagged rows are not silently deleted; they are downweighted and reconstructed.
Review warnings and each original measurement before adopting the output.
An extremely bad or high-leverage control point, many biased points, or
distorted map geometry can still yield an incorrect fit.

## Report and activation

- `original_observation_fit`: current navigation first-reference-constrained
  fit error against the original GPS observations.
- `optimized_observation_fit`: new transform's error against those same
  original observations (each measured in its transform's local ENU frame).
- `optimized_reference_consistency`: internal round-trip fit against the
  generated reference coordinates, **not independent GPS accuracy**.
- Per node: original/optimized LLA, ENU displacement, before/after residual,
  Huber weights, and outlier flags. Vertical residual is observed minus
  predicted; horizontal residual is a magnitude.
- `map_from_enu` and `enu_from_map`: planar transform tuples
  (translation XYZ in metres, yaw in radians); yaw degrees are reported too.

Review the report and check independent surveyed positions. Low internal
residual does not prove absolute accuracy; common GPS bias and map distortion
cannot be removed by rigid fitting. Stop navigation and discard any stale
editor draft before replacing the map's active `net.yaml`. Keep a backup of
the raw file; then restart GPS-road navigation so the optimized first origin
and alignment are loaded. The script itself never activates navigation,
changes the flight controller, or modifies runtime parameters.

## Regression tests

```bash
python3 -m unittest discover -s tests -p 'test_optimize_road_gps.py' -v
python3 -m unittest discover -s tests -p 'test_gps_road_reference.py' -v
python3 -m unittest discover -s tests -p 'test_gps_map_calibration.py' -v
```
