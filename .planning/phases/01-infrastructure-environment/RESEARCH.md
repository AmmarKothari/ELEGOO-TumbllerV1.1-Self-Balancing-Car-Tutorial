# Phase 1 Research: Infrastructure & Environment

**Researched:** 2026-06-07
**Domain:** Docker / devcontainer environment, ROS2 Kilted package provisioning
**Confidence:** HIGH

---

## Summary

The Docker production image (`docker/Dockerfile.kilted`) already targets Ubuntu 24.04 and Python 3.12 correctly; the devcontainer (`/.devcontainer/Dockerfile`) still installs Python 3.13 via the deadsnakes PPA and hardcodes `python3.13` paths throughout. Documentation files — `CLAUDE.md` (4 lines), `.planning/PROJECT.md` (2 lines), and `.github/workflows/ci.yml` (4 lines) — still reference Ubuntu 25.04 / Python 3.13. No Docker or compose file needs a base-image change. The primary work is: (1) reconcile devcontainer to Python 3.12, (2) add the five Nav2/navigation packages to both Dockerfiles, (3) update documentation references.

**Primary recommendation:** Update `.devcontainer/Dockerfile` to drop the deadsnakes PPA and use `python3.12`, update `devcontainer.json` path strings, update `ci.yml` to Python 3.12, and add `ros-kilted-navigation2 ros-kilted-nav2-bringup ros-kilted-robot-localization ros-kilted-twist-mux` to both Dockerfiles.

---

<user_constraints>
## User Constraints (from CONTEXT.md)

### Locked Decisions
- Target: Ubuntu 24.04 (Noble), Python 3.12 (Kilted apt binary target)
- ROS2 distro: Kilted Kaiju
- Required packages: ros-kilted-navigation2, ros-kilted-nav2-bringup, ros-kilted-slam-toolbox, ros-kilted-robot-localization, ros-kilted-twist-mux, ros-kilted-teleop-twist-keyboard
- Docker base image: ros:kilted-ros-base or ros:kilted (Ubuntu 24.04)
- Preserve existing Docker structure; update base image and apt installs

### Claude's Discretion
All implementation choices are at Claude's discretion — pure infrastructure phase.

### Deferred Ideas (OUT OF SCOPE)
None — infrastructure phase.
</user_constraints>

---

<phase_requirements>
## Phase Requirements

| ID | Description | Research Support |
|----|-------------|------------------|
| INFRA-01 | Project environment locked to Ubuntu 24.04 — reconcile PROJECT.md/CLAUDE.md/Docker references to 25.04 | All 25.04/3.13 occurrences catalogued below; exact line numbers and replacement strings provided |
| INFRA-02 | Docker image and devcontainer updated to Ubuntu 24.04 with Nav2, slam_toolbox, robot_localization, and twist_mux packages | Docker Hub confirms ros:kilted-ros-base is Ubuntu 24.04; missing packages identified; devcontainer migration from 3.13→3.12 fully specified |
</phase_requirements>

---

## Findings

### Current State

#### `docker/Dockerfile.kilted` (production Docker image)
[VERIFIED: file read]

- Line 1: `FROM ubuntu:24.04` — **already correct**
- Line 19: `noble main` in apt sources — **already correct**
- Lines 25–44: apt installs include `python3.12`, `python3.12-venv`, `python3.12-dev` — **already correct**
- Line 47: `python3.12 -m venv` — **already correct**
- **Missing packages** (not yet in apt install block):
  - `ros-kilted-navigation2`
  - `ros-kilted-nav2-bringup`
  - `ros-kilted-robot-localization`
  - `ros-kilted-twist-mux`
- `ros-kilted-slam-toolbox` is already present (line 26)
- `ros-kilted-teleop-twist-keyboard` is already present (line 37)

#### `.devcontainer/Dockerfile` (VS Code devcontainer)
[VERIFIED: file read]

- Line 1: `FROM ubuntu:24.04` — already correct
- Line 5 (comment): "Python 3.13 comes from the deadsnakes PPA" — stale comment
- Line 19 (comment): "deadsnakes PPA for Python 3.13" — stale comment
- Line 26: `add-apt-repository -y ppa:deadsnakes/ppa` — **must remove** (not needed for 3.12)
- Lines 41–43: `python3.13`, `python3.13-venv`, `python3.13-dev` — **must change to python3.12**
- Line 53 (comment): "Python 3.13 venv" — stale comment
- Line 57: `RUN python3.13 -m venv /opt/tumbller_venv` — **must change to python3.12**
- `ros-kilted-nav2-bringup` is already present (line 37) — **already correct**
- **Missing packages**:
  - `ros-kilted-navigation2`
  - `ros-kilted-robot-localization`
  - `ros-kilted-twist-mux`
- `setup.sh` line 28 already passes `-DPython3_EXECUTABLE=/usr/bin/python3.12` — **already correct**

#### `.devcontainer/devcontainer.json`
[VERIFIED: file read]

- Lines 39–42: `python3.13` in four `extraPaths` strings — **must change to python3.12**:
  ```
  ".../tumbller_msgs/lib/python3.13/site-packages"
  ".../tumbller_hardware_interface/lib/python3.13/site-packages"
  ".../tumbller_sim/lib/python3.13/site-packages"
  ".../tumbller_data_collection/lib/python3.13/site-packages"
  ```

#### `CLAUDE.md`
[VERIFIED: file read]

- Line 115: `**Distro:** Kilted Kaiju (Ubuntu 25.04, Python 3.13)` — **must update to 24.04, Python 3.12**
- Line 221: `ROS2 Kilted (Ubuntu 25.04)` — **must update to 24.04**
- Line 250: `Python 3.13 in CI (\`actions/setup-python@v5\`)` — **must update to Python 3.12**
- Line 280: `` `lint`: Python 3.13, runs... `` — **must update to Python 3.12**

Note: Lines 250 and 280 are inside the auto-generated `<!-- GSD:stack-start -->` block. These will need to be updated in both `CLAUDE.md` directly and in the source (`STACK.md`) if the stack document regenerates CLAUDE.md. For this phase, update CLAUDE.md directly; STACK.md is a planning artifact and can be updated at the same time.

#### `.planning/PROJECT.md`
[VERIFIED: file read]

- Line 60: `Kilted Kaiju on Ubuntu 25.04, Python 3.13, colcon build` — **must update**
- Line 67: `ROS2 Kilted (Ubuntu 25.04) — no backporting or distro changes` — **must update**

#### `.github/workflows/ci.yml`
[VERIFIED: file read]

- Line 19: `- name: Set up Python 3.13` — **must update to 3.12**
- Line 22: `python-version: "3.13"` — **must update to "3.12"**
- Line 47: `- name: Set up Python 3.13` — **must update to 3.12**
- Line 50: `python-version: "3.13"` — **must update to "3.12"`**

Note: CI runs on `ubuntu-24.04` runners (lines 14, 43) — runner OS is **already correct**.

#### `docker/docker-compose.yml`
[VERIFIED: file read]

No Ubuntu or Python version references. Base image is built from `docker/Dockerfile.kilted` by reference — no changes needed.

#### `Makefile`
[VERIFIED: file read]

No Ubuntu or Python version references. No changes needed.

---

### Docker Base Image

[VERIFIED: Docker Hub API query 2026-06-07]

Available `ros:kilted-*` tags on Docker Hub:
- `kilted-ros-base` (alias: `kilted-ros-base-noble`)
- `kilted-ros-core` (alias: `kilted-ros-core-noble`)
- `kilted-perception` (alias: `kilted-perception-noble`)
- `kilted` (full desktop)

The `kilted-ros-base` tag was last pushed 2026-06-02 and builds for `linux/amd64` and `linux/arm64`. The `-noble` suffix confirms Ubuntu 24.04 (Noble) is the base OS for all kilted tags.

**Decision from CONTEXT.md:** The current `docker/Dockerfile.kilted` uses `FROM ubuntu:24.04` and manually adds the ROS2 apt repo. The CONTEXT.md says to allow `ros:kilted-ros-base` as an alternative base. Given the instruction to "preserve existing Docker structure," keep `FROM ubuntu:24.04` unless the planner explicitly opts to switch to `ros:kilted-ros-base` (which would simplify the ROS repo setup steps). Either approach is valid; switching to the official ROS base image would remove ~10 lines of repo setup but is a structural change.

**Recommendation:** Preserve `FROM ubuntu:24.04` in production Dockerfile to match current structure. This avoids any behavioral difference from switching base images mid-phase.

---

### Required ROS Packages

[VERIFIED: existing Dockerfile read + CONTEXT.md locked decisions]

#### Production Dockerfile (`docker/Dockerfile.kilted`)

| Package | Already Present | Action |
|---------|-----------------|--------|
| `ros-kilted-ros-base` | Yes (line 25) | No change |
| `ros-kilted-slam-toolbox` | Yes (line 26) | No change |
| `ros-kilted-foxglove-bridge` | Yes (line 27) | No change |
| `ros-kilted-robot-state-publisher` | Yes (line 28) | No change |
| `ros-kilted-joint-state-publisher` | Yes (line 29) | No change |
| `ros-kilted-tf2-ros` | Yes (line 30) | No change |
| `ros-kilted-tf2-tools` | Yes (line 31) | No change |
| `ros-kilted-nav-msgs` | Yes (line 32) | No change |
| `ros-kilted-sensor-msgs` | Yes (line 33) | No change |
| `ros-kilted-geometry-msgs` | Yes (line 34) | No change |
| `ros-kilted-rmw-cyclonedds-cpp` | Yes (line 35) | No change |
| `ros-kilted-xacro` | Yes (line 36) | No change |
| `ros-kilted-teleop-twist-keyboard` | Yes (line 37) | No change |
| `ros-kilted-navigation2` | **No** | **Add** |
| `ros-kilted-nav2-bringup` | **No** | **Add** |
| `ros-kilted-robot-localization` | **No** | **Add** |
| `ros-kilted-twist-mux` | **No** | **Add** |

#### Devcontainer Dockerfile (`.devcontainer/Dockerfile`)

| Package | Already Present | Action |
|---------|-----------------|--------|
| `ros-kilted-desktop` | Yes (line 31) | No change |
| `ros-kilted-slam-toolbox` | Yes (line 32) | No change |
| `ros-kilted-foxglove-bridge` | Yes (line 33) | No change |
| `ros-kilted-nav2-bringup` | Yes (line 37) | No change |
| `ros-kilted-teleop-twist-keyboard` | Yes (line 38) | No change |
| `ros-kilted-navigation2` | **No** | **Add** |
| `ros-kilted-robot-localization` | **No** | **Add** |
| `ros-kilted-twist-mux` | **No** | **Add** |

**Package name verification note:** Package names `ros-kilted-navigation2`, `ros-kilted-nav2-bringup`, `ros-kilted-robot-localization`, and `ros-kilted-twist-mux` follow the standard ROS2 apt naming convention `ros-{distro}-{pkg-with-dashes}`. [ASSUMED: apt package names not verified against live apt index in this session — verify with `apt-cache show ros-kilted-navigation2` inside a Noble+ROS2 environment before the plan is executed.]

---

### Files That Do NOT Need Changes

- `docker/docker-compose.yml` — no version references
- `Makefile` — no version references
- `ros2_ws/` source code — out of scope per phase boundary
- `firmware/` — out of scope per phase boundary
- `.devcontainer/setup.sh` — already uses `python3.12` at line 28; no changes needed

---

### Risks & Uncertainties

1. **`ros-kilted-navigation2` apt package name** [ASSUMED]: The standard ROS2 convention produces `ros-kilted-navigation2` (not `ros-kilted-nav2`). The devcontainer already has `ros-kilted-nav2-bringup` at line 37 which suggests this naming convention is correct, but the full `navigation2` metapackage name should be confirmed with `apt-cache show` in a Noble environment before the plan runs. Risk: low (naming convention is consistent across distros).

2. **Devcontainer Python 3.12 availability without deadsnakes PPA**: Ubuntu 24.04 Noble ships Python 3.12 as the default Python3 version (`/usr/bin/python3.12` is available natively). The deadsnakes PPA was only needed for 3.13. Removing it and changing `python3.13` to `python3.12` is safe. [VERIFIED: setup.sh already uses `/usr/bin/python3.12` directly, confirming 3.12 is the apt target]

3. **CLAUDE.md auto-generated sections**: Lines 250 and 280 in CLAUDE.md sit inside the `<!-- GSD:stack-start source:codebase/STACK.md -->` block. If the GSD workflow regenerates this section from `codebase/STACK.md`, the CLAUDE.md changes will be overwritten. The planner should also update `.planning/codebase/STACK.md` lines 45 and 54 (Python 3.13 references) to keep the source of truth consistent.

4. **Docker image rebuild time**: Adding Nav2 (`ros-kilted-navigation2`) is a large metapackage that pulls in many dependencies (nav2_core, nav2_bt_navigator, nav2_planner, nav2_controller, etc.). Expect `make docker-build` to take significantly longer than before. This is expected and not a risk — just a heads-up for the planner's verification step.

5. **CI Python version**: Changing ci.yml from Python 3.13 to 3.12 aligns the CI linting environment with the Docker runtime. No compatibility concerns expected since the code uses no 3.13-only features (confirmed by looking at the node files using `from __future__ import annotations` and standard typing patterns compatible with 3.12).

---

## Implementation Guidance

The planner should structure this as four discrete tasks corresponding to the four file groups:

### Task 1: Update `docker/Dockerfile.kilted`
Add four packages to the existing `apt-get install` block (after `ros-kilted-teleop-twist-keyboard`, before `ros-dev-tools`):
```
ros-kilted-navigation2 \
ros-kilted-nav2-bringup \
ros-kilted-robot-localization \
ros-kilted-twist-mux \
```
No other changes needed — base image and Python version are already correct.

### Task 2: Update `.devcontainer/Dockerfile`
Three changes in a single edit:
1. Remove `&& add-apt-repository -y ppa:deadsnakes/ppa \` from the repo setup RUN block
2. Change `python3.13`, `python3.13-venv`, `python3.13-dev` to `python3.12`, `python3.12-venv`, `python3.12-dev`
3. Change `RUN python3.13 -m venv /opt/tumbller_venv` to `RUN python3.12 -m venv /opt/tumbller_venv`
4. Add `ros-kilted-navigation2`, `ros-kilted-robot-localization`, `ros-kilted-twist-mux` to apt install block
5. Update stale comments referencing Python 3.13

### Task 3: Update `.devcontainer/devcontainer.json`
Replace all four `python3.13` path strings with `python3.12`:
```
/lib/python3.13/site-packages → /lib/python3.12/site-packages
```
(Four occurrences: tumbller_msgs, tumbller_hardware_interface, tumbller_sim, tumbller_data_collection)

### Task 4: Update documentation references
Four files, targeted edits:

**`CLAUDE.md`** (4 line changes):
- Line 115: `Ubuntu 25.04, Python 3.13` → `Ubuntu 24.04, Python 3.12`
- Line 221: `Ubuntu 25.04` → `Ubuntu 24.04`
- Line 250: `Python 3.13 in CI` → `Python 3.12 in CI`
- Line 280: `` `lint`: Python 3.13 `` → `` `lint`: Python 3.12 ``

**`.planning/PROJECT.md`** (2 line changes):
- Line 60: `Ubuntu 25.04, Python 3.13` → `Ubuntu 24.04, Python 3.12`
- Line 67: `Ubuntu 25.04` → `Ubuntu 24.04`

**`.github/workflows/ci.yml`** (4 line changes):
- Lines 19, 47: step name `Set up Python 3.13` → `Set up Python 3.12`
- Lines 22, 50: `python-version: "3.13"` → `python-version: "3.12"`

**`.planning/codebase/STACK.md`** (2 line changes, same content as CLAUDE.md auto-generated block):
- Line 45: `Python 3.13 (ROS2 packages)` → `Python 3.12 (ROS2 packages)`
- Line 54: `Python 3.13 in CI` → `Python 3.12 in CI`

### Verification (post-execution)
```bash
# No stale references remain
grep -rn "25\.04\|Python 3\.13\|python3\.13" \
  CLAUDE.md .planning/PROJECT.md docker/Dockerfile.kilted \
  .devcontainer/Dockerfile .devcontainer/devcontainer.json \
  .github/workflows/ci.yml .planning/codebase/STACK.md

# Docker build succeeds
make docker-build

# Inside built image: required packages present
docker run --rm tumbller-ros2:kilted \
  bash -c "apt list --installed 2>/dev/null | grep -E 'nav2|navigation2|robot-localization|twist-mux|slam-toolbox'"
```

---

## Assumptions Log

| # | Claim | Section | Risk if Wrong |
|---|-------|---------|---------------|
| A1 | `ros-kilted-navigation2` is the correct apt package name for the Nav2 metapackage | Required ROS Packages | Package not found during `docker build`; would need to use `ros-kilted-nav2-core` or similar |
| A2 | `ros-kilted-robot-localization` is the correct apt package name | Required ROS Packages | Package not found during `docker build` |
| A3 | `ros-kilted-twist-mux` is the correct apt package name | Required ROS Packages | Package not found during `docker build` |

All three assumptions follow the standard `ros-{distro}-{repo-name-with-dashes}` convention used consistently throughout the existing Dockerfiles. The devcontainer already has `ros-kilted-nav2-bringup` confirming nav2 packages follow this pattern.

---

## Sources

### Primary (HIGH confidence)
- `docker/Dockerfile.kilted` — read directly; current state verified line by line
- `.devcontainer/Dockerfile` — read directly; Python 3.13/deadsnakes usage confirmed
- `.devcontainer/devcontainer.json` — read directly; python3.13 path strings confirmed
- `CLAUDE.md` — read directly; 25.04/3.13 occurrences at exact line numbers
- `.planning/PROJECT.md` — read directly; 25.04/3.13 occurrences at exact line numbers
- `.github/workflows/ci.yml` — read directly; Python 3.13 in both jobs confirmed
- `.devcontainer/setup.sh` — read directly; already uses python3.12
- Docker Hub API (`hub.docker.com/v2/repositories/library/ros/tags`) — kilted-ros-base confirmed as Ubuntu 24.04 Noble, last pushed 2026-06-02

### Secondary (MEDIUM confidence)
- `.planning/codebase/CONCERNS.md` — documents the prior Dockerfile downgrade from 25.04→24.04 and flags devcontainer as not yet updated (corroborates findings)
- `.planning/research/STACK.md` — confirms Kilted targets Ubuntu 24.04 Noble for apt binaries
