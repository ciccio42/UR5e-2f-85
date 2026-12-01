from pathlib import Path

import pytest


def pytest_configure(config):
    for marker, description in {
        "offline": "deterministic integration without external inference or robot",
        "replay": "requires recorded experimental artifacts",
        "gpu": "requires a GPU/model service",
        "api": "requires external API access",
        "ros": "requires a ROS environment/runtime",
    }.items():
        config.addinivalue_line("markers", f"{marker}: {description}")


def pytest_collection_modifyitems(items):
    for item in items:
        if {"case_dir", "grasp_plan_path"}.intersection(getattr(item, "fixturenames", ())):
            item.add_marker(pytest.mark.replay)
        elif item.path.name in {
            "test_graspgenx_controller_handoff.py",
            "test_structural_pipeline.py",
            "test_pre_insert_refinement_handoff.py",
        }:
            item.add_marker(pytest.mark.offline)


def pytest_addoption(parser):
    parser.addoption(
        "--grasp-plan", type=str, default=None,
        help="Path to a recorded M2T2 or GraspGen-X grasp_plan.json.",
    )
    parser.addoption(
        "--case-dir",
        action="store",
        default=None,
        help=(
            "Path to a saved real SeeDo test case, "
            "for example /test_real/test_task00_38"
        ),
    )


@pytest.fixture
def grasp_plan_path(request) -> Path:
    value = request.config.getoption("--grasp-plan")
    if value is None:
        # Preserve the old convention if the recorded artifact is available.
        repo_root = Path(__file__).resolve().parents[6]
        path = repo_root / ".runtime/grasp_planner_test/grasp_plan.json"
        if not path.is_file():
            pytest.skip("This replay requires --grasp-plan.")
    else:
        path = Path(value).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(f"Grasp plan does not exist: {path}")
    return path


@pytest.fixture
def case_dir(request) -> Path:
    value = request.config.getoption(
        "--case-dir"
    )

    if value is None:
        pytest.skip(
            "This test requires --case-dir."
        )

    path = (
        Path(value)
        .expanduser()
        .resolve()
    )

    if not path.is_dir():
        raise FileNotFoundError(
            f"Real test case does not exist: {path}"
        )

    return path