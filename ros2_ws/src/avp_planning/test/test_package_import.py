"""Smoke tests for the AVP ROS 2 integration package."""

import avp_planning


def test_package_import():
    """Verify that the integration package is importable."""
    assert avp_planning.__name__ == 'avp_planning'


def test_package_version():
    """Verify the initial integration package version."""
    assert avp_planning.__version__ == '0.1.0'


def test_core_dependency_import():
    """Verify that the planning core dependency is available."""
    import avp_planning_core

    assert avp_planning_core.__name__ == 'avp_planning_core'
    assert avp_planning_core.__version__ == '0.1.0'


def test_ros_runtime_dependency_import():
    """Verify that the ROS 2 Python runtime is available."""
    import rclpy

    assert callable(rclpy.init)
    assert callable(rclpy.shutdown)
