---
plan_id: "01-01"
phase: "1"
title: "Infrastructure & Environment"
wave: 1
requires: []
requirements: ["INFRA-01", "INFRA-02"]
must_haves:
  truths:
    - "Ubuntu 24.04 / Python 3.12 is the correct target for ROS2 Kilted apt binaries"
    - "Production Dockerfile already has correct base image — only packages need adding"
    - "Devcontainer still has Python 3.13 and deadsnakes PPA — must be removed"
    - "ros-kilted-navigation2, ros-kilted-nav2-bringup, ros-kilted-robot-localization, ros-kilted-twist-mux are the four Nav2/EKF packages needed"
    - "Phase boundary: no firmware changes, no ROS2 source code changes"
  anti_goals:
    - "Do not switch the production Dockerfile base from ubuntu:24.04 to ros:kilted-ros-base (preserve existing structure)"
    - "Do not touch ros2_ws/ or firmware/ source files"
---

# Plan 01-01: Infrastructure & Environment

## Objective

Reconcile all environment references from Python 3.13 / Ubuntu 25.04 to Python 3.12 /
Ubuntu 24.04, and extend both Dockerfiles with the Nav2, robot_localization, and
twist_mux packages required by subsequent phases.

Phase boundary: documentation, Dockerfiles, CI config, and devcontainer only.
No firmware files, no ROS2 workspace source files.

---

## Tasks

### Task 1 — Fix devcontainer Dockerfile (INFRA-01 + INFRA-02)

**File:** `.devcontainer/Dockerfile`

The devcontainer Dockerfile still targets Python 3.13 via the deadsnakes PPA even though
the base image is already `ubuntu:24.04` (which ships Python 3.12 from the main apt repo).
Make the following changes in a single edit pass:

1. **Line 3 comment:** Change
   `# Python 3.13 comes from the deadsnakes PPA (Noble ships with 3.12).`
   to
   `# Python 3.12 is the system Python shipped with Ubuntu 24.04 (Noble).`

2. **Line 19 comment:** Change
   `# ROS2 Kilted apt repo + deadsnakes PPA for Python 3.13`
   to
   `# ROS2 Kilted apt repo`

3. **Line 26:** Delete the `&& add-apt-repository -y ppa:deadsnakes/ppa \` line entirely.
   The block should read:
   ```
       && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
          -o /usr/share/keyrings/ros-archive-keyring.gpg \
       && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
          http://packages.ros.org/ros2/ubuntu noble main" \
          > /etc/apt/sources.list.d/ros2.list \
       && rm -rf /var/lib/apt/lists/*
   ```

4. **Lines 41-43:** Change `python3.13`, `python3.13-venv`, `python3.13-dev` to
   `python3.12`, `python3.12-venv`, `python3.12-dev`.

5. **After `ros-kilted-teleop-twist-keyboard \` (line 38), add the four Nav2 packages:**
   ```
       ros-kilted-navigation2 \
       ros-kilted-nav2-bringup \
       ros-kilted-robot-localization \
       ros-kilted-twist-mux \
   ```
   Note: `ros-kilted-nav2-bringup` is already present (line 37) — do not duplicate it.
   Add only the three missing ones: `ros-kilted-navigation2`, `ros-kilted-robot-localization`,
   `ros-kilted-twist-mux`.

6. **Line 53 comment:** Change `# Python 3.13 venv for project tooling.` to
   `# Python 3.12 venv for project tooling.`

7. **Line 57:** Change `RUN python3.13 -m venv /opt/tumbller_venv \` to
   `RUN python3.12 -m venv /opt/tumbller_venv \`

**Verify:** `grep -n "3\.13\|deadsnakes" .devcontainer/Dockerfile` returns no output.

---

### Task 2 — Fix devcontainer.json Python paths (INFRA-01)

**File:** `.devcontainer/devcontainer.json`

The `python.analysis.extraPaths` array (lines 38-43) contains four paths with
`python3.13` — change all four to `python3.12`:

- `tumbller_msgs/lib/python3.13/site-packages` → `tumbller_msgs/lib/python3.12/site-packages`
- `tumbller_hardware_interface/lib/python3.13/site-packages` → `tumbller_hardware_interface/lib/python3.12/site-packages`
- `tumbller_sim/lib/python3.13/site-packages` → `tumbller_sim/lib/python3.12/site-packages`
- `tumbller_data_collection/lib/python3.13/site-packages` → `tumbller_data_collection/lib/python3.12/site-packages`

**Verify:** `grep "3\.13" .devcontainer/devcontainer.json` returns no output.

---

### Task 3 — Extend production Dockerfile with Nav2 packages (INFRA-02)

**File:** `docker/Dockerfile.kilted`

The production Dockerfile already uses `ubuntu:24.04` and `python3.12` correctly.
It only needs the four Nav2/EKF packages added after `ros-kilted-teleop-twist-keyboard \`
(currently line 37):

```
    ros-kilted-navigation2 \
    ros-kilted-nav2-bringup \
    ros-kilted-robot-localization \
    ros-kilted-twist-mux \
```

No other changes to this file.

**Verify:** `grep -c "ros-kilted-navigation2\|ros-kilted-robot-localization\|ros-kilted-twist-mux" docker/Dockerfile.kilted` outputs `3`.

---

### Task 4 — Update documentation references (INFRA-01)

Update all stale Ubuntu 25.04 / Python 3.13 references in the four documentation files.
Make all changes in a single pass per file.

#### `CLAUDE.md`

Four lines to update (search for `25.04` and `3.13` to locate):
- `Ubuntu 25.04, Python 3.13` → `Ubuntu 24.04, Python 3.12` (Technology Stack section, ROS2 layer)
- `Ubuntu 25.04` → `Ubuntu 24.04` (second occurrence, Docker section)
- `Python 3.13 in CI` → `Python 3.12 in CI` (CI section)
- `Python 3.13` → `Python 3.12` (second CI occurrence)

#### `.planning/PROJECT.md`

Two lines to update:
- `Ubuntu 25.04, Python 3.13` → `Ubuntu 24.04, Python 3.12`
- `Ubuntu 25.04` → `Ubuntu 24.04`

#### `.github/workflows/ci.yml`

Four lines to update (two step names + two version pins):
- Step name `Set up Python 3.13` → `Set up Python 3.12` (lines 19 and 47 — lint and build-and-test jobs)
- `python-version: "3.13"` → `python-version: "3.12"` (lines 22 and 50 — the functional version pins that control which Python GitHub Actions installs)

#### `.planning/codebase/STACK.md`

Two lines to update:
- `Python 3.13 (ROS2 packages)` → `Python 3.12 (ROS2 packages)`
- `Python 3.13 in CI` → `Python 3.12 in CI`

#### `.planning/codebase/TESTING.md`

Two section headers to update:
- Line 43: `### \`lint\` (ubuntu-24.04, Python 3.13)` → `### \`lint\` (ubuntu-24.04, Python 3.12)`
- Line 51: `### \`build-and-test\` (ubuntu-24.04, Python 3.13)` → `### \`build-and-test\` (ubuntu-24.04, Python 3.12)`

**Verify:**
```bash
grep -rn "25\.04\|Python 3\.13\|python3\.13" \
  CLAUDE.md .planning/PROJECT.md .github/workflows/ci.yml \
  .planning/codebase/STACK.md .planning/codebase/TESTING.md
```
Returns no output.

---

## Verification

Run these commands from the project root after all tasks are complete:

```bash
# 1. No stale 25.04 or 3.13 references remain in environment-defining files
grep -rn "25\.04\|Python 3\.13\|python3\.13" \
  CLAUDE.md .planning/PROJECT.md docker/Dockerfile.kilted \
  .devcontainer/Dockerfile .devcontainer/devcontainer.json \
  .github/workflows/ci.yml .planning/codebase/STACK.md .planning/codebase/TESTING.md

# 2. Nav2 packages present in production Dockerfile
grep "ros-kilted-navigation2\|ros-kilted-nav2-bringup\|ros-kilted-robot-localization\|ros-kilted-twist-mux" \
  docker/Dockerfile.kilted

# 3. Nav2 packages present in devcontainer Dockerfile
grep "ros-kilted-navigation2\|ros-kilted-robot-localization\|ros-kilted-twist-mux" \
  .devcontainer/Dockerfile

# 4. deadsnakes PPA removed from devcontainer
grep "deadsnakes" .devcontainer/Dockerfile

# 5. Docker image builds (optional — requires Docker daemon)
# make docker-build
```

Commands 1, 4 must return no output. Commands 2 and 3 must return matching lines.

---

## Success Criteria

- `grep -ri "25.04\|Python 3.13"` across `CLAUDE.md`, `.planning/PROJECT.md`,
  `docker/Dockerfile.kilted`, `.devcontainer/Dockerfile`, `.devcontainer/devcontainer.json`,
  `.github/workflows/ci.yml`, `.planning/codebase/STACK.md`, and `.planning/codebase/TESTING.md`
  returns no matches.
- `docker/Dockerfile.kilted` contains `ros-kilted-navigation2`, `ros-kilted-nav2-bringup`,
  `ros-kilted-robot-localization`, and `ros-kilted-twist-mux`.
- `.devcontainer/Dockerfile` contains `ros-kilted-navigation2`, `ros-kilted-robot-localization`,
  and `ros-kilted-twist-mux` (nav2-bringup was already present).
- `.devcontainer/Dockerfile` contains no reference to `deadsnakes` or `python3.13`.
- No files in `ros2_ws/` or `firmware/` were modified.
