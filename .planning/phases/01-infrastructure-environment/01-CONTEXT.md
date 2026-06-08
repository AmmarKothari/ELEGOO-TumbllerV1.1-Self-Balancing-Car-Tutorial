# Phase 1: Infrastructure & Environment - Context

**Gathered:** 2026-06-07
**Status:** Ready for planning
**Mode:** Auto-generated (infrastructure phase — discuss skipped)

<domain>
## Phase Boundary

Lock the development environment to Ubuntu 24.04 and provision every package the ROS2 stack depends on. This phase reconciles all Ubuntu 25.04/Python 3.13 references in PROJECT.md, CLAUDE.md, Dockerfile, and docker-compose.yml to Ubuntu 24.04/Python 3.12, and ensures the Docker image installs Nav2, slam_toolbox, robot_localization, and twist_mux packages.

This phase does NOT touch firmware or ROS2 source code — purely environment and packaging.

</domain>

<decisions>
## Implementation Decisions

### Claude's Discretion
All implementation choices are at Claude's discretion — pure infrastructure phase. Use the following constraints:
- Target: Ubuntu 24.04 (Noble), Python 3.12 (Kilted apt binary target)
- ROS2 distro: Kilted Kaiju
- Required packages: ros-kilted-navigation2, ros-kilted-nav2-bringup, ros-kilted-slam-toolbox, ros-kilted-robot-localization, ros-kilted-twist-mux, ros-kilted-teleop-twist-keyboard
- Docker base image: ros:kilted-ros-base or ros:kilted (Ubuntu 24.04)
- Preserve existing Docker structure; update base image and apt installs

</decisions>

<code_context>
## Existing Code Insights

### Reusable Assets
- `docker/Dockerfile.kilted` — existing Dockerfile targeting Kilted (needs Ubuntu 24.04 base)
- `docker/docker-compose.yml` — existing compose file (may reference 25.04)
- `Makefile` — existing make targets for docker-build, docker-run
- `CLAUDE.md` — project instructions referencing Ubuntu 25.04 / Python 3.13 (to update)
- `.planning/PROJECT.md` — project context referencing Ubuntu 25.04 (to update)

### Established Patterns
- Dockerfile uses multi-stage approach with apt installs
- docker-compose uses host network mode for ROS2 DDS discovery
- Makefile wraps docker build/run targets

### Integration Points
- CLAUDE.md: ROS2 Workspace section references Ubuntu 25.04 / Python 3.13
- docker/Dockerfile.kilted: FROM base image
- docker/docker-compose.yml: environment or image references

</code_context>

<specifics>
## Specific Ideas

- Run `grep -ri "25.04\|python 3.13"` across PROJECT.md, CLAUDE.md, Dockerfile, docker-compose.yml to find all references
- After changes, `make docker-build` must succeed from clean state
- Inside built image: `apt list --installed 2>/dev/null | grep -E "nav2|slam-toolbox|robot-localization|twist-mux"` should show packages
- Update CLAUDE.md ROS2 distro line: "Kilted Kaiju (Ubuntu 25.04, Python 3.13)" → "Kilted Kaiju (Ubuntu 24.04, Python 3.12)"

</specifics>

<deferred>
## Deferred Ideas

None — infrastructure phase.

</deferred>
