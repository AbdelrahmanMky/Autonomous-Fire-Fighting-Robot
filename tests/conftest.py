"""Fixtures for the example (unapproved) config."""

from __future__ import annotations

from pathlib import Path

import pytest

from shared.config_loader import load_config

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def config_path() -> Path:
    """Path to the shipped example config.

    The file is labeled EXAMPLE_UNAPPROVED. This fixture does not check
    hardware and does not invent a different map.
    """
    return ROOT / "shared" / "config.json"


@pytest.fixture
def example_config() -> dict:
    """Validated example config.

    Failure behavior: ``ConfigError`` if the shipped file no longer validates.
    """
    return load_config()


@pytest.fixture
def example_walls(example_config: dict) -> list[list[int]]:
    """Wall matrix from the example config (0 free, 1 wall)."""
    return example_config["grid"]["walls"]
