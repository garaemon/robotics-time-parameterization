"""Checks that web/test/fixtures/golden.json matches the Python library."""

import json
from pathlib import Path

import numpy as np
import pytest

from timeparam.golden import build_golden_fixtures

FIXTURE_PATH = Path(__file__).parents[1] / "web" / "test" / "fixtures" / "golden.json"
REGENERATE_COMMAND = "uv run python -m timeparam.golden web/test/fixtures/golden.json"


@pytest.fixture(scope="module")
def fixture_pair():
    committed = json.loads(FIXTURE_PATH.read_text())
    return committed, build_golden_fixtures()


def test_fixture_should_list_same_cases(fixture_pair):
    committed, fresh = fixture_pair

    assert [case["name"] for case in committed["cases"]] == [
        case["name"] for case in fresh["cases"]
    ], REGENERATE_COMMAND


def test_fixture_durations_should_match_library(fixture_pair):
    committed, fresh = fixture_pair
    durations = [
        [result["duration"] for result in case["results"]]
        for case in committed["cases"]
    ]
    expected = [
        [result["duration"] for result in case["results"]] for case in fresh["cases"]
    ]

    # The convex solver may differ slightly between platforms.
    np.testing.assert_allclose(
        durations, expected, rtol=1e-6, err_msg=REGENERATE_COMMAND
    )
