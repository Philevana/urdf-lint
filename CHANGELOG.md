# Changelog

## 0.3.0

- `--profile mujoco|isaac` simulator-readiness checks: unsupported joint
  types/mesh formats, tiny inertia, COM outside geometry, implausible
  inertia vs size/mass, extreme mass ratios, missing joint dynamics
- 3 new tests (15 total)

## 0.2.0

- xacro support: built-in dependency-free expander (properties, macros,
  includes, `$(find pkg)`, args, conditionals, `${...}` expressions)
- Mesh path checks: existence for relative and `package://` paths
  (`--package NAME=PATH`), mesh scale and extension sanity
- 4 new tests (12 total)

## 0.1.0

- Initial release: link/joint/inertia/limit/axis static checks,
  `--json` and `--strict` modes
