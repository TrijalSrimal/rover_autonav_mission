import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'mission_state_machine'))

from mission_state_machine.states import (  # noqa: E402
    DetectionType,
    MissionContext,
    MissionState,
    define_transitions,
)


def test_emergency_transitions_cover_runtime_states():
    transitions = define_transitions()
    emergency_from_states = {
        t.from_state
        for t in transitions
        if t.to_state == MissionState.EMERGENCY_STOP and t.name == 'emergency_stop'
    }

    expected = {
        MissionState.IDLE,
        MissionState.NAVIGATE,
        MissionState.SEARCH,
        MissionState.SIGNAL,
        MissionState.RECOVER,
        MissionState.CHECK_NEXT,
        MissionState.COMPLETE,
    }
    assert emergency_from_states == expected


def test_manual_transitions_are_disabled_in_table():
    transitions = define_transitions()

    nav_to_search = [
        t for t in transitions if t.from_state == MissionState.NAVIGATE and t.to_state == MissionState.SEARCH
    ]
    search_to_signal = [
        t for t in transitions if t.from_state == MissionState.SEARCH and t.to_state == MissionState.SIGNAL
    ]
    recover_to_nav = [
        t for t in transitions if t.from_state == MissionState.RECOVER and t.to_state == MissionState.NAVIGATE
    ]

    ctx = MissionContext()
    assert len(nav_to_search) == 1 and not nav_to_search[0].check(ctx)
    assert len(search_to_signal) == 1 and not search_to_signal[0].check(ctx)
    assert len(recover_to_nav) == 1 and not recover_to_nav[0].check(ctx)


def test_detection_persistence_for_signal_entry():
    ctx = MissionContext()
    ctx.record_detection(DetectionType.MALLET)
    assert ctx.current_detection == DetectionType.MALLET
    assert ctx.last_detection == DetectionType.MALLET

    ctx.reset_for_state(preserve_detection=True)
    assert ctx.current_detection == DetectionType.MALLET

    ctx.reset_for_state(preserve_detection=False)
    assert ctx.current_detection == DetectionType.NONE
    assert ctx.last_detection == DetectionType.MALLET
