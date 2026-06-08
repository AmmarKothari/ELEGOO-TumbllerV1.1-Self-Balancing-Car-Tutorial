---
phase: "1"
plan: "01-01"
subsystem: infrastructure
tags: [docker, devcontainer, ci, ros2-kilted, nav2, documentation]
requires: []
provides:
  - "Ubuntu 24.04 / Python 3.12 environment consistent across all config and docs"
  - "Nav2/EKF apt packages available in both Dockerfiles (navigation2, nav2-bringup, robot-localization, twist-mux)"
affects:
  - ".devcontainer/Dockerfile"
  - ".devcontainer/devcontainer.json"
  - "docker/Dockerfile.kilted"
  - "CI Python version pins"
tech-stack:
  added:
    - "ros-kilted-navigation2"
    - "ros-kilted-robot-localization"
    - "ros-kilted-twist-mux"
  patterns:
    - "System Python 3.12 from Ubuntu 24.04 main repo (no deadsnakes PPA)"
key-files:
  created:
    - ".planning/phases/01-infrastructure-environment/01-SUMMARY.md"
  modified:
    - ".devcontainer/Dockerfile"
    - ".devcontainer/devcontainer.json"
    - "docker/Dockerfile.kilted"
    - "CLAUDE.md"
    - ".planning/PROJECT.md"
    - ".github/workflows/ci.yml"
    - ".planning/codebase/STACK.md"
    - ".planning/codebase/TESTING.md"
decisions:
  - "Reconcile entire repo to Ubuntu 24.04 / Python 3.12 (matches ROS2 Kilted apt binaries)"
  - "Keep production Dockerfile base as ubuntu:24.04 (no switch to ros:kilted-ros-base)"
  - "Fix all stale 3.13/25.04 occurrences, not only those enumerated in the plan, to satisfy the zero-match success criterion"
metrics:
  duration: "~5 min"
  completed: "2026-06-08"
  tasks: 4
  files_changed: 8
requirements: [INFRA-01, INFRA-02]
---

# Phase 1 Plan 01-01: Infrastructure & Environment Summary

Reconciled the entire repository from Ubuntu 25.04 / Python 3.13 to Ubuntu 24.04 / Python 3.12 (the correct ROS2 Kilted apt target) and added the Nav2/EKF packages (navigation2, nav2-bringup, robot-localization, twist-mux) to both the production and devcontainer Dockerfiles for use by later phases.

## What Was Built

| Task | Description | Commit |
|------|-------------|--------|
| 1 | Devcontainer Dockerfile: removed deadsnakes PPA, switched python3.13→3.12, added 3 Nav2 packages | 27762ec |
| 2 | devcontainer.json: 4 analysis extraPaths python3.13→3.12 | c149f7f |
| 3 | Production Dockerfile: added 4 Nav2/EKF packages after teleop-twist-keyboard | 26b9148 |
| 4 | Documentation reconciliation across 5 files (25.04/3.13 → 24.04/3.12) | 5313e20 |

## Key Details

- **Devcontainer Dockerfile** (`.devcontainer/Dockerfile`): The base was already `ubuntu:24.04`, but it pulled Python 3.13 via the deadsnakes PPA. Removed the PPA line, switched the three `python3.13*` apt packages and the venv `RUN python3.13` line to 3.12, and updated two stale comments. Added `ros-kilted-navigation2`, `ros-kilted-robot-localization`, `ros-kilted-twist-mux` (nav2-bringup was already present, so not duplicated).
- **Production Dockerfile** (`docker/Dockerfile.kilted`): Already on `ubuntu:24.04` / `python3.12`. Added all four Nav2/EKF packages (navigation2, nav2-bringup, robot-localization, twist-mux).
- **Documentation**: CLAUDE.md (4 lines), PROJECT.md (2 lines), ci.yml (2 step names + 2 version pins), STACK.md (4 lines), TESTING.md (2 headers).

## Deviations from Plan

### Auto-fixed Issues

**1. [Rule 2 - Missing critical functionality] STACK.md had two extra stale references not enumerated in the plan**
- **Found during:** Task 4
- **Issue:** The plan listed only two STACK.md lines to fix (`Python 3.13 (ROS2 packages)` and `Python 3.13 in CI`), but a full grep found four occurrences total: also line 49 (`Ubuntu 25.04 described in CLAUDE.md`) and line 108 (`lint: Python 3.13`). The plan's own verify/success criterion requires the `25.04|Python 3.13|python3.13` grep to return zero matches across STACK.md, so leaving these would have failed verification.
- **Fix:** Updated all four occurrences. Line 49 rewritten to `Ubuntu 24.04 (Noble) — Docker, devcontainer, CI, and CLAUDE.md all aligned` since the old text pointed at CLAUDE.md as the divergent source (now corrected). Line 108 changed `Python 3.13`→`3.12`.
- **Files modified:** `.planning/codebase/STACK.md`
- **Commit:** 5313e20

**2. [Rule 1 - Bug] CLAUDE.md had an extra stale reference not enumerated in the plan**
- **Found during:** Task 4
- **Issue:** The plan listed four CLAUDE.md lines, but the full grep showed the `lint: Python 3.13` line (line 280) as a separate occurrence beyond the four. Same zero-match criterion applies.
- **Fix:** Changed `Python 3.13`→`3.12` on that line as well.
- **Files modified:** `CLAUDE.md`
- **Commit:** 5313e20

## Verification

All plan verification commands pass:
- Stale-reference grep across all 8 files: no output
- `docker/Dockerfile.kilted`: all 4 Nav2/EKF packages present
- `.devcontainer/Dockerfile`: 3 Nav2 packages present, no `deadsnakes` or `python3.13`

No files under `ros2_ws/` or `firmware/` were modified by this plan. (Pre-existing uncommitted working-tree changes in those trees from prior in-progress development were left untouched and not staged.)

## Self-Check: PASSED

All 4 task commits exist in history (27762ec, c149f7f, 26b9148, 5313e20) and SUMMARY.md is present on disk.
