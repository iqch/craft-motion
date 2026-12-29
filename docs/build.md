# Build and publication

Repository: https://github.com/iqch/craft-motion (main). Rust 2024 library, package `craft-motion` (0.1.0 in the R5 integration contract). Keep the library independent of application crates. Craft-NURBS is resolved from its GitHub repository; use matching Git source identity across consumers.

Windows commands, from repository root:

```cmd
scripts\build\check.cmd
scripts\build\build.cmd
```

`check.cmd` runs workspace tests and doctests without publication. `build.cmd` invokes publish mode: checks, release build, then commit and push on main. The PowerShell driver also accepts `build`, `test`, `validate`, `publish`; only publish modifies Git staging/history. `REVISION` must match `CM-R` followed by a positive integer; commit message is generated from it. No fixed expected revision is embedded.

The driver updates Craft-NURBS, checks resolved dependency identity and rejects application dependencies. Publication uses an explicit file allowlist and rejects unrelated staged/tracked edits. Documentation files are included in the CM-R10 allowlist. Review local changes before invoking publication. A failed check or build must not publish the revision.

After publishing CM, update the consuming project's dependency (`cargo update -p craft-motion`) before building. Preserve a consistent lockfile and avoid local path overrides in the published configuration.

These instructions describe the existing scripts; no build or test was executed for this documentation revision.
