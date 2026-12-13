# FieldFleet Coordinator

FieldFleet Coordinator is a C++17 library for coordinating a civilian land survey on a synthetic grid. It assigns each eligible cell to a simulated drone, redistributes unfinished work after a crash, and reports separation between sampled active drones. In the bundled example, drone 1 completes task 1 and then crashes. Drone 0 takes over task 4, and the fleet still accounts for all six tasks.

Watch the coordinator move tasks 1, 4, and 7 from drone 1 to drone 0 and report the fleet's sampled separation.

![Animated 3D replay of the seed-42 FieldFleet survey: drone 1 fails at 10 seconds, drone 0 takes over three tasks, and both survivors land at 33 seconds with nine of nine cells surveyed.](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.webp)

**[Watch the full 1080p replay (MP4)](https://raw.githubusercontent.com/SungHyunC/fieldfleet-scenarios/a0c29b0e31e735e0719d9279e11bb2d7b78dfc53/docs/media/fieldfleet-seed42-replay.mp4)**

```text
                             x east ->
                | col 0    | col 1    | col 2    | col 3    |
  row 1 (north) | 3/d0     | 4/d1     | excluded | 5/d2     |
  row 0 (south) | 0/d0     | excluded | 1/d1     | 2/d2     |
```

Each entry shows a task ID and its initial owner. An excluded cell has no task ID.

## Quick start

Use CMake 3.21 or newer and a C++17 compiler. Building and testing require no downloads after the checkout.

```sh
git clone https://github.com/SungHyunC/fieldfleet-coordinator.git
cd fieldfleet-coordinator
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
ctest --test-dir build -C Release -V -R '^fieldfleet_coordinator_example$'
```

The first CTest command runs four test suites and the example. Expect `100% tests passed, 0 tests failed out of 5`. The second command displays the example's output.

```text
Task 4 center (13, 23, 0) m
Initial  pending=0 assigned=6 completed=0 total=6
  d0: 0 3
  d1: 1 4
  d2: 2 5
  pending: -
  completed: -
Closest pair d0-d1: 5 m, alerts at 5 m / 6 m: 0 / 2
After d1 completes task 1 and crashes  pending=0 assigned=5 completed=1 total=6
  d0: 0 3 4
  d1 (failed): -
  d2: 2 5
  pending: -
  completed: 1
Duplicate events ignored and former-owner completion rejected
Colocated survivors d0-d2: 0 m, 1 alert
After d0 crashes  pending=0 assigned=5 completed=1 total=6
  d0 (failed): -
  d1 (failed): -
  d2: 0 2 3 4 5
  pending: -
  completed: 1
One sampled survivor, no distance pair
After d2 crashes  pending=5 assigned=0 completed=1 total=6
  d0 (failed): -
  d1 (failed): -
  d2 (failed): -
  pending: 0 2 3 4 5
  completed: 1
```

## Integrate the library

Add the repository as a subdirectory and link your scenario target to the namespaced alias.

```cmake
add_subdirectory(fieldfleet-coordinator)
target_link_libraries(my_scenario PRIVATE fieldfleet::coordinator)
```

The library target is `fieldfleet_coordinator`. `FIELDFLEET_COORDINATOR_BUILD_TESTS` and `FIELDFLEET_COORDINATOR_BUILD_EXAMPLE` default to ON for a standalone build and OFF under a parent project. The library uses only the C++ standard library.

Include [`<fieldfleet/coordinator.hpp>`](include/fieldfleet/coordinator.hpp) and use the `fieldfleet::coordinator` namespace. The [survey example](examples/survey.cpp) is a complete caller.

| Entry point | Use in a scenario |
| --- | --- |
| `SurveyCoordinator(grid, drone_count)` | Build the task catalog and distribute its work to drone IDs starting at zero. |
| `tasks()`, `task(id)`, `task_state(id)` | Inspect stable task IDs, cells, metre coordinates, and current state. |
| `assigned_tasks(drone)`, `pending_tasks()`, `coverage()` | Read task IDs in ascending order and track the coverage counts. |
| `complete_task(drone, id)` | Apply a report from the current owner. Check `completed`, `already_completed`, or `stale_assignment`. |
| `fail_drone(drone)`, `is_active(drone)` | Record permanent failure, then read each survivor's updated assignment. |
| `check_separation(positions, threshold_m)` | Compare a snapshot of sampled active drones. Read the closest pair, alert pairs, and the sampled and total active counts. |

### Geometry and units

Positions use a local Cartesian frame in metres with x east, y north, and z up. `GridSpec::origin_m` is the southwest corner on the survey plane. Cells use zero-based (column, row) indices. The center for column `c` and row `r` is `(origin.x + (c + 0.5) * cell_size_m, origin.y + (r + 0.5) * cell_size_m, origin.z)`. The catalog numbers eligible cells eastward within each row, starting with the southernmost row. IDs remain stable for that grid and exclusion set. Repeated exclusions have the same effect as a single exclusion.

Convert incoming centimetres to metres by dividing by 100. If the caller tracks timestamps or yaw, FieldFleet uses seconds and counterclockwise radians from +x. Divide milliseconds by 1000 and multiply angles already measured in that yaw convention by π/180 to convert degrees to radians. For a clockwise heading in degrees from north, use `(90 - heading_deg) * π / 180`. The coordinator consumes positions and events, so timestamps and yaw stay with the caller.

### Coverage and failures

Every eligible cell is always in exactly one state. A pending task has no owner, an assigned task has one active owner, and a completed task has no owner and stays complete. The sum of the three counts equals the number of eligible cells.

Initial assignment and crash recovery process eligible task IDs in ascending order. Each task goes to the active drone with the fewest unfinished assignments, including idle drones, with the smaller drone ID winning a tie. After a crash, surviving owners keep their work and the failed drone's unfinished tasks are reassigned. With zero active drones, every unfinished task is pending. An empty eligible grid is valid.

Duplicate failure events return `false`. A completion for a finished task returns `already_completed`. An unfinished task accepts completion from its current owner and returns `stale_assignment` for other valid drone IDs. The caller supplies ordered events and scopes them to the survey instance that issued the IDs.

### Separation and input validation

The monitor compares the 3D Euclidean distance between every pair of sampled active drones. An alert requires a distance strictly below the finite, nonnegative metre threshold. A distance exactly at the threshold is clear. Coincident positions alert for a positive threshold. Each pair is returned in ascending drone ID order, and equal closest distances select the lexicographically first pair. With fewer than two sampled active drones, the minimum is absent and the alert list is empty. Positions of failed drones are validated and then ignored. A distance that overflows the double range is reported as positive infinity.

Invalid dimensions, unrepresentable grid geometry, out-of-bounds exclusions, negative fleet size, invalid thresholds, and duplicate or non-finite position samples throw `std::invalid_argument`. Unknown task or drone IDs throw `std::out_of_range`.

## Verification and limits

- CTest covers grid geometry, exclusion and assignment determinism, stale and repeated events, fleet loss, idle survivors, distance edge cases, and invalid inputs. The tests use checks that execute in Release builds.
- GitHub Actions runs the Release suites and example on pushes and pull requests. A separate CMake consumer configuration exercises `add_subdirectory` with the standalone extras disabled by default. See [Coordinator CI](https://github.com/SungHyunC/fieldfleet-coordinator/actions/workflows/ci.yml).
- Equal-sized cells make task count a simple workload proxy. The greedy assignment can scatter a drone's tasks and can leave unequal survivor workloads when existing assignments are retained. Routing and energy models belong to the caller.
- Separation is a snapshot check with one comparison per active sampled pair. The caller supplies positions from the same tick and interprets gaps in sampling. The library provides no prediction, vehicle control, persistence, replacement drones, or hardware interface.

See [FieldFleet Scenarios](https://github.com/SungHyunC/fieldfleet-scenarios) for the integrated simulation and ROS 2 entry point.
