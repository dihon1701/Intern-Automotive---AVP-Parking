#!/usr/bin/env python3

from runtime_request_demo import create_runtime

from avp_planning_core.planning.runtime_planning_session import (
    RuntimePlanningSession,
)


def main():

    manager, builder = create_runtime()

    session = RuntimePlanningSession(
        manager,
        builder,
    )

    print("===== INITIAL SESSION =====")
    print("Status:", session.status)
    print("Playback allowed:", session.playback_allowed)

    assert session.status == "IDLE"
    assert not session.playback_allowed

    manager.set_start_pose(5.0, 8.0, 0.0)
    manager.set_target_parking("P05")
    manager.set_parking_occupied("P03", True)
    manager.set_parking_occupied("P02", False)

    print("\n===== PLAN P05 =====")

    success = session.plan(enable_smoothing=True)

    print("Status:", session.status)
    print("Reason:", session.reason)
    print("Elapsed:", session.elapsed_sec)
    print("Smoothing:", session.get_smoothing_status())
    print("Available:", session.available_trajectories)
    print("Active:", session.active_trajectory)
    print("Playback allowed:", session.playback_allowed)

    if not success:
        print("Planning unsuccessful")
        return

    assert session.status == "READY"
    assert session.playback_allowed

    print("\n===== TRAJECTORY SELECTION =====")

    for name in session.available_trajectories:

        assert session.select_trajectory(name)

        metrics = session.get_quality_metrics()

        print("Selected:", session.active_trajectory)
        print("Length:", metrics["length_m"])

        print(
            "Max steering jump:",
            metrics["max_steering_jump_deg"],
        )

        print(
            "Total steering variation:",
            metrics["total_steering_variation_deg"],
        )

    print("\n===== CHANGE SCENARIO =====")

    manager.set_parking_occupied("P02", True)

    print("Revision:", manager.revision)
    print("Status:", session.status)
    print("Playback allowed:", session.playback_allowed)
    print("Active path:", session.get_active_path())

    assert session.status == "STALE"
    assert not session.playback_allowed
    assert session.get_active_path() is None
    assert not session.select_trajectory("BASELINE")

    print("\n===== INVALID START =====")

    manager.set_start_pose(-10.0, -10.0, 0.0)

    assert not session.plan(enable_smoothing=False)

    print("Status:", session.status)
    print("Reason:", session.reason)
    print("Playback allowed:", session.playback_allowed)

    assert session.status == "FAILED"
    assert "INVALID_START_POSE" in session.reason
    assert not session.playback_allowed

    print("\nE.4 Planning Result Management: PASS")


if __name__ == "__main__":
    main()
