"""Smoke tests for the AVP planning core package."""

import avp_planning_core


def test_package_import():
    """Verify that the official package is importable."""
    assert avp_planning_core.__name__ == 'avp_planning_core'


def test_package_version():
    """Verify the initial package version."""
    assert avp_planning_core.__version__ == '0.1.0'
