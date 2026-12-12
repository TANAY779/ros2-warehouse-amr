# Architecture decision records

Why the system is built the way it is. New decisions start from
[ADR-000-template.md](ADR-000-template.md); see [ADR-001](ADR-001-record-architecture-decisions.md)
for when to write one.

| ADR | Decision | Status |
|---|---|---|
| [001](ADR-001-record-architecture-decisions.md) | Record architecture decisions | accepted |
| [002](ADR-002-repository-layout.md) | One multi-package repository inside a colcon workspace | superseded by 006 |
| [003](ADR-003-formatting-and-linting.md) | Formatting and linting aligned with ROS 2 Jazzy's ament_lint | superseded by 008 |
| [004](ADR-004-ci-pipeline.md) | CI runs plain rosdep/colcon steps in the official ROS image | superseded by 008 |
| [005](ADR-005-custom-tote-amr.md) | Build our own tote AMR on ros2_control, with an EKF for odometry | accepted |
| [006](ADR-006-workspace-root-repository.md) | The repository root is the colcon workspace | accepted |
| [007](ADR-007-generate-the-warehouse-from-one-layout.md) | Generate the warehouse from one `layout.yaml` | accepted |
| [008](ADR-008-develop-on-main-without-automated-tests.md) | Develop on main without automated tests | accepted |
| [009](ADR-009-bring-up-nav2-per-robot-and-judge-it-by-measured-runs.md) | Bring up Nav2 per robot and judge it by measured runs | accepted |
| [010](ADR-010-enforce-zones-with-costmap-filters-and-stop-with-speed-banded-fields.md) | Enforce the zones with costmap filters, and stop with speed-banded fields (robot revision C) | accepted |
