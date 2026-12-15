"""Apply the released forward-walking gates to a finished NewPD rollout."""
import json
import sys
from pathlib import Path


def _live_gate(metrics):
    # Preserve the original release thresholds and expose each failure independently.
    segments, stops = metrics["speed_segments"], metrics["stops"]
    speed_limit = 0.025
    park_limit = 0.025
    cadence = metrics["walking_cadence_hz"] or 0.0
    speed_errors = [abs(s["actual_mean_mps"] - s["command_mps"]) for s in segments]
    checks = {
        "completed": metrics["completed"],
        "zero_physics_resets": metrics["physics_resets"] == 0,
        "speed_segments_complete": len(segments) == 6,
        "stop_window_complete": len(stops) == 1,
        "alternating_landings": metrics["alternating"],
        "cadence": 1.9 <= cadence <= 2.1,
        "no_foot_crossing": metrics["crossing_frames"] == 0,
        "no_foot_rub": metrics["rub_substeps"] == 0,
        "no_nonfoot_ground_contact": metrics["nonsupport_ground_substeps"] == 0,
        "speed_tracking": all(error <= speed_limit for error in speed_errors),
        "ankle_alignment": all(s["final_ankle_gap_heading_m"] <= park_limit for s in stops),
        "park_drift": all(s["settled_root_drift_m"] <= park_limit for s in stops),
    }
    return {
        "passed": all(checks.values()),
        "checks": checks,
        "limits": {"speed_mps": speed_limit, "cadence_hz": [1.9, 2.1], "park_drift_m": park_limit,
                   "park_ankle_gap_m": park_limit},
        "failures": [name for name, passed in checks.items() if not passed],
        "speed_segments_passed": sum(error <= speed_limit for error in speed_errors),
        "speed_segments_total": 6,
        "max_speed_error_mps": max(speed_errors, default=None),
        "settled_root_drift_m": max((s["settled_root_drift_m"] for s in stops), default=None),
        "final_ankle_gap_m": max((s["final_ankle_gap_heading_m"] for s in stops), default=None),
    }


if __name__ == '__main__':
    out = Path(sys.argv[1])
    gate = _live_gate(json.loads((out/'metrics.json').read_text()))
    (out/'gate.json').write_text(json.dumps(gate, indent=2) + '\n')
    print(json.dumps(gate))
    sys.exit(0 if gate['passed'] else 1)
