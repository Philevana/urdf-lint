# urdf-lint

Catch common URDF mistakes before your simulator does.

URDF files fail in boring ways: a link without inertia silently gets default
mass, a joint points at a link that was renamed, limits are inverted, the
axis is a zero vector, or the inertia tensor describes a rigid body that
cannot exist. Simulators either crash with a cryptic message or — worse —
run with quietly wrong physics. `urdf-lint` checks for these statically,
in milliseconds, with zero dependencies.

## Usage

```bash
python -m urdf_lint robot.urdf
python -m urdf_lint robot.urdf --json     # machine-readable output
python -m urdf_lint robot.urdf --strict   # warnings also fail (for CI)
python -m urdf_lint robot.urdf.xacro      # xacro is expanded first
python -m urdf_lint robot.urdf --package my_robot=/path/to/my_robot
```

Exit code is `0` when clean, `1` when errors are found (or warnings, with
`--strict`). No installation needed — Python 3.10+ standard library only.
`pip install .` also works and provides a `urdf-lint` command.

## Example

```console
$ python -m urdf_lint examples/broken_robot.urdf
examples/broken_robot.urdf: WARNING [link-no-inertial] Link 'base_link' has no <inertial>; simulators will assume zero/default mass.
examples/broken_robot.urdf: ERROR [mass-non-positive] Link 'arm' mass must be > 0, got -1.0.
examples/broken_robot.urdf: WARNING [inertia-triangle] Link 'arm' principal moments (1.0, 1.0, 10.0) violate the triangle inequality; no real rigid body has this inertia tensor.
examples/broken_robot.urdf: ERROR [mesh-no-filename] Link 'arm' visual mesh has no filename.
examples/broken_robot.urdf: ERROR [joint-child-missing] Joint 'elbow' child link 'forearm' does not exist.
examples/broken_robot.urdf: ERROR [axis-zero] Joint 'elbow' axis is the zero vector.
examples/broken_robot.urdf: ERROR [limit-inverted] Joint 'elbow' limit lower (1.0) > upper (-1.0).
```

## xacro and mesh paths (v0.2)

`.urdf.xacro` files are expanded before checking with a built-in,
dependency-free xacro subset: properties, macros with parameters and
defaults, includes, `$(find pkg)` (via `--package`), args, conditionals,
and `${...}` math expressions. Unsupported constructs are reported as
warnings rather than silently dropped.

Mesh filenames are resolved and checked for existence: relative paths
against the URDF's directory, `package://` paths against `--package`
mappings, plus mesh scale and extension sanity.

## Simulator readiness profiles (v0.3)

`--profile mujoco` / `--profile isaac` adds heuristic warnings for things
that pass URDF validation but bite inside a simulator: unsupported joint
types and mesh formats per simulator, tiny principal moments that make
solvers twitchy, center of mass outside the geometry, inertia wildly
inconsistent with link size/mass (classic mm-vs-m CAD export), extreme
link mass ratios, and (MuJoCo) joints without damping/friction whose
defaults will differ from your other simulator.

## What it checks

**Links**
- Duplicate or missing link names
- Missing `<inertial>` (warning), missing/non-positive mass
- Missing inertia, non-positive principal moments
- Inertia triangle inequality — `ixx + iyy ≥ izz` etc. must hold for any real rigid body
- Visual/collision geometry present; mesh filename present

**Joints**
- Duplicate or missing joint names, unknown joint types
- Parent/child links exist; a link may have only one parent (URDF is a tree)
- Exactly one root link (cycle / forest detection)
- Axis is a valid, non-zero, normalized vector
- Revolute/prismatic joints have limits, `lower ≤ upper`, positive effort/velocity

## What it does not do

It is not a full URDF parser and does not expand xacro, resolve
`package://` paths, or validate against a specific simulator's quirks.
Think of it as a fast pre-commit / CI sanity gate before MuJoCo, Isaac Sim,
Gazebo, or your own loader sees the file.

## Tests

```bash
python -m unittest discover -s tests
```

## License

MIT
