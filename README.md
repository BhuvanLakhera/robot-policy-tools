# Robot Policy Tools

[Project overview and example](https://bhuvanlakhera.github.io/projects/robot-policy-tools.html)

I built Robot Policy Tools to catch mistakes at the boundary between a robot
policy and its runtime. A tensor can have the correct size while its joints are
in the wrong order or its measurements are stale. The toolkit checks declared
inputs and actions, maps actions to joint targets and computes metrics from
sampled signals without loading a policy or connecting to hardware.

It uses the Python 3.10+ standard library. Pass nested Python sequences, or use
`array.tolist()` to convert arrays from other libraries.

## At a glance

![Robot Policy Tools interface and signal-analysis workflow](docs/workflow.svg)

The two paths can be used independently: validate policy interfaces and compute
joint targets, or analyze sampled signals from an existing log. Policy inference,
history construction and physical control stay with the caller.

| Engineering question | Toolkit |
|---|---|
| Do the supplied observations match the declared interface? | `PolicyContract.validate_observation` |
| How do raw policy actions map to joint targets? | `ActionSpec` and `joint_targets` |
| How accurately does the signal follow a command? | `tracking_mae` |
| How does a signal change between samples? | `difference`, respecting declared reset boundaries |
| What is the magnitude of a sampled signal? | `rms` and `mean_square` |

## Example output

<img src="https://raw.githubusercontent.com/BhuvanLakhera/bhuvanlakhera.github.io/a6362e87475086099a3111e614fc775215fa8a8f/media/project-thumbnails/robot-policy-tools.webp" width="720" alt="Terminal screenshot of the synthetic two-joint example, showing observation validation, joint targets and signal metrics">

The terminal preview is from the existing portfolio demonstration of
[the synthetic example](https://github.com/BhuvanLakhera/robot-policy-tools/blob/d313c0161d37cc9e17208a16958888f14f076517/examples/synthetic.py).
The current example has the same source content. These generated inputs are a
check of the calculations, not a recording of a robot.

| Example output | Value |
|---|---:|
| Joint position targets | 0.5, 0.875 rad |
| Linear velocity tracking MAE | 0.25 m/s |
| Raw action increment (absolute mean) | 1 raw unit |
| Time-normalized action increment | 2 raw units/s |
| Joint velocity RMS | 3 rad/s |
| Mean squared torque | 4 (N·m)² |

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
checkout, and runs lint/type checks for Python 3.10 and 3.12.
[CPU package checks and run history](https://github.com/BhuvanLakhera/robot-policy-tools/actions/workflows/cpu.yml) ·
[Verified passing run](https://github.com/BhuvanLakhera/robot-policy-tools/actions/runs/48140270259)
(commit `a866924`). Tests compare the calculations against known polynomial and
affine results and use reproducible randomized inputs.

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
