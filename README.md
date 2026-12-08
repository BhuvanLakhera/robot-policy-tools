# Robot Policy Tools

[Project overview and example](https://bhuvanlakhera.github.io/projects/robot-policy-tools.html)

I built Robot Policy Tools to catch mistakes at the boundary between a robot
policy and its runtime. A tensor can have the correct size while its joints are
in the wrong order or its measurements are stale. The toolkit checks declared
inputs and actions, maps actions to joint targets and computes metrics from
sampled signals without loading a policy or connecting to hardware.

It uses the Python 3.10+ standard library. Pass nested Python sequences, or use
`array.tolist()` to convert arrays from other libraries.

## Installation and minimal example

From the repository root, in a separate environment:

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install .
python examples/synthetic.py
python -m unittest discover -s tests -v
```

The example uses generated two-joint observations and sampled signals to make
the calculations easy to check. The tracking MAE is 0.25 m/s, raw action
increments are 1, and their dt-normalized rate is 2 raw units/s. Joint-velocity
RMS is 3 rad/s and the mean squared torque is 4 (N·m)². See
`examples/synthetic.py`. No model or robot assets are required.

```python
from robot_policy_tools import ActionSpec, Feature, PolicyContract

contract = PolicyContract(
    features=(Feature("joint_position", 2, "rad"),),
    actions=ActionSpec(("left", "right"), (.5, .25), (0., 1.)),
)
contract.validate_observation(
    [[[0.1, -0.2]]], joint_names=("left", "right"),
    units={"joint_position": "rad"}, timestamps=(1.0,), now=1.01,
)
targets = contract.joint_targets(
    [[1., -.5]], joint_names=("left", "right"), unit="dimensionless"
)
# ((0.5, 0.875),) rad; physical limits are handled separately.
```

<a id="small-public-api"></a>

## What the toolkit provides

- `Feature`, `ActionSpec`, `PolicyContract`: immutable declarations and validation
  of B×H×F observations, B×J actions, joint order, finite values, units, chronological
  history and latest-sample freshness; explicit affine scaling/clipping.
- `Signal`: immutable rectangular sampled data with units, uniform frequency,
  monotonic timestamps and optional contiguous episode/reset segments.
- `tracking_mae`: per-axis overall and command-sign-stratified error means.
- `difference`: first/second/third discrete increments or dt-normalized differences,
  excluding windows across reset boundaries; sample count and absolute/RMS/max values.
- `rms`, `mean_square`: equal-sample per-axis signal summaries.

[API and metric definitions](docs/API.md) explain expected shapes, units,
weighting, reset handling and short sequences. The caller supplies observations
and history; the library does not run policy inference or implement a history
buffer.

## Tests and development

Build, lint and type tools are pinned in `requirements-dev.txt`; they are not runtime
requirements. Install them explicitly in a separate development environment:

```bash
python -m pip install -r requirements-dev.txt
python -m build --no-isolation
ruff check .
ruff format --check .
mypy
python -m unittest discover -s tests -v
```

CPU CI builds an sdist and its wheel, installs it, runs tests/example outside the
checkout, and runs lint/type checks. The [CI run](https://github.com/BhuvanLakhera/robot-policy-tools/actions/runs/43023067171)
passed on commit `08cb53fb71710583f80e45ef14dafe819c2adb34` for Python 3.10 and 3.12. Tests compare the calculations against known polynomial and affine results and
use reproducible randomized inputs.

## Scope and limitations

The toolkit checks the data against the interface you declare. You still need to
supply correct units, coordinate frames, joint identities and timestamps. It
never silently converts units, reorders joints, resamples signals, fills missing
data or pads derivative boundaries.

Interpret each metric in its own units: action differences describe policy
output variation, and mean squared torque is an effort proxy. Neither measures
physical acceleration, electrical energy or wear. Sample averages also weight
longer episodes more heavily. Interface validation does not certify safe
actuation.

## License and attribution

Licensed under [MIT](LICENSE). Copyright © 2026 Bhuvan Lakhera.
See [provenance](PROVENANCE.md), [license recommendation](LICENSE_RECOMMENDATION.md)
and [release boundary](RELEASE_BOUNDARY.json) for source attribution and scope.
`approved_for_actuation: false`.
