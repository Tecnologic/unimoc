# Releases

A release is made by merging the pull request from `develop` into `main`
(merge commit). Nothing is tagged by hand.

## How a version comes about

- **Version file:** `apps/drive/VERSION` (Zephyr's version file;
  `apps/vdc/VERSION` is a copy, `scripts/release_version.py` writes every
  `apps/*/VERSION` and fails when they differ). GetInfo reports it over
  Cyphal with the git hash (`lib/cyphal/sw_version.hpp`).
- **Conventional commits:** pull requests into `develop` are squash-merged;
  the title is the commit and is checked (`pr-title.yml`):
  `type(scope)!: subject` (template: `.github/pull_request_template.md`).

  | Title | Version (below 1.0) |
  |---|---|
  | `fix:`, `perf:`, `refactor:` | patch |
  | `feat:`, any `!` | minor |
  | `docs:`, `test:`, `ci:`, `build:`, `chore:`, `style:` | none |

  A change of the DSDL types or of register and subject IDs is always `!`:
  it changes the bus protocol.
- **Change log:** git-cliff (`cliff.toml`) computes the next version from
  the commits since the last tag and renders `CHANGELOG.md` from the whole
  history. Merge commits never count. A squash commit with a wrong title is
  listed in `MISTITLED_COMMITS` of `scripts/release_version.py`, not fixed by
  hand in `CHANGELOG.md`. Without a releasable commit there is no release.
- **Bump:** while the `develop` to `main` pull request is open,
  `release-prepare.yml` commits `chore(release): vX.Y.Z` (the version files
  and `CHANGELOG.md`) to `develop` and comments the release on the pull
  request. The label `release-as:X.Y.Z` forces a version (`-rc1` for a
  pre-release).

## The release run

The merge runs the Zephyr workflow (`ci-zephyr.yml`) on `main`. After the
tests and all firmware builds (`build-firmware.yml`, one matrix row per
target) passed, its `release` job creates the tag `vX.Y.Z` on that commit
and the GitHub release with:

- every build, named `unimoc-<target>-<version>.<ext>`: Jacobi and the
  NUCLEO-H743ZI with MCUboot (`.elf`, `.hex`, `.bin`, `.map`, the
  bootloader, the signed image and the `-update.bin` that
  `BEGIN_SOFTWARE_UPDATE` downloads), the simulation as a `.tar.gz`; a new
  board is one more matrix row;
- the register description `unimoc-registers-<version>.json`;
- `SHA256SUMS`, the twister report and the Doxygen HTML.

The release is a step of that CI run, so the badge of `main` shows it. A
direct push to `main` only runs CI. Runs on `main` are never cancelled.

## Repository settings

- Secret `RELEASE_TOKEN` (GitHub App token or PAT, `contents: write`), so the
  bump commit on `develop` starts CI; secret `MCUBOOT_SIGNING_KEY` for the
  release images (`docs/zephyr_workflow.md`, "Bootloader and firmware
  update").
- `develop`: squash only, linear history, bypass for the owner of
  `RELEASE_TOKEN`; required checks `twister`, `firmware / firmware (jacobi)`,
  `firmware / firmware (nucleo_h743zi)`, `firmware / firmware (sim)` and
  `conventional-title`.
- `main`: merge commits only (no linear-history rule), the same required
  checks except `conventional-title`.
