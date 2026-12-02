# SeeDo Controller — Testing

The SeeDo controller includes an automated test suite organized into unit tests and offline integration tests. The suite can be executed in the configured SeeDo Docker environment without connecting to a physical robot, launching model inference, calling external APIs, or downloading recorded experimental artifacts.

## Unit Tests

Located in `tests/unit/`, these tests validate individual components and their interfaces, including:

- Keyframe selection, visual prompting, action planning, scene perception, and scene interpretation.
- Structured scene construction, spatial relations, boundary-tolerant structural matching, and replicability checking.
- LMP generation, controller configuration and execution-mode routing, and precomputed demonstration handling.
- Motion primitives, grasp planning integration, Nut-Assembly geometry, and pre-insertion refinement.

External inference and hardware interactions are mocked where required to isolate the behavior under test.

## Integration Tests

Located in `tests/integration/`, the automated offline integration tests validate interactions between components:

- **Structural Matching and Replicability Checking (14 tests):** demonstration and runtime scene construction, matching with four or eight spatial directions, boundary tolerance, and acceptance or rejection of Pick-and-Place and Nut-Assembly scenarios.
- **GraspGen-X Controller–Motion Layer Handoff (2 tests):** transfer of grasp information to the motion layer, including the complete Nut-Assembly primitive sequence.
- **Pre-Insertion Refinement (8 tests):** perception-to-motion handoff, valid corrections, missing or rejected observations, inconsistent geometry, excessive corrections, and disabled refinement.

These tests use controlled fixtures rather than recorded experimental cases. Standalone diagnostic and integration scripts, where available, are separate from the automated suite and may require additional resources.

## Running the Tests

Run the following commands inside the configured SeeDo Docker container, using its Python environment, from the repository root:

```bash
cd /home/ros2_ws/src/UR5e-2f-85
```

### Unit tests

```bash
python -m pytest \
  ai_controller/ai_controller/models/seedo_controller/tests/unit \
  -q --tb=short
```

### Integration tests

```bash
python -m pytest \
  ai_controller/ai_controller/models/seedo_controller/tests/integration \
  -q --tb=short
```

### Complete automated suite

```bash
python -m pytest \
  ai_controller/ai_controller/models/seedo_controller/tests/unit \
  ai_controller/ai_controller/models/seedo_controller/tests/integration \
  -q --tb=short
```

Replace `-q` with `-v` to display the result of each individual test.

## Validation Results

The automated suite was validated on December 2, 2026, in the SeeDo Docker environment on the NVIDIA DGX Spark, using Python 3.12.3 and pytest 7.4.4.

| Test suite | Tests | Passed | Failed |
| --- | ---: | ---: | ---: |
| Unit tests | 613 | 613 | 0 |
| Offline integration tests | 24 | 24 | 0 |
| **Total** | **637** | **637** | **0** |

The combined run reported `637 passed in 3.35s`. Execution time may vary with the hardware and software environment.

The automated suite validates software behavior and component integration; it does not replace end-to-end experimental validation on the physical robot.
