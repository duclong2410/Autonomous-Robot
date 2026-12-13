import importlib.util
from pathlib import Path


module_path = Path(__file__).resolve().parents[1] / "scripts" / "verify_match.py"
module_spec = importlib.util.spec_from_file_location("verify_match", module_path)
verify_match = importlib.util.module_from_spec(module_spec)
module_spec.loader.exec_module(verify_match)


def sample_score():
    return {
        "sim_time": 180.002,
        "failure_count": 0,
        "forced_retry_count": 0,
        "voluntary_retry_count": 0,
        "needs_review": False,
        "red": {
            "total_points": 85,
            "transfer_deliveries": 3,
            "sky_blocks_on_top": 1,
            "disqualified": False,
        },
    }


def test_m4_requires_clean_match():
    score = sample_score()
    assert verify_match.violations(score, "red", 180, False) == []
    score["forced_retry_count"] = 1
    assert verify_match.violations(score, "red", 180, False) == ["forced_retry_count=1"]


def test_rejects_incomplete_or_late_snapshot():
    score = sample_score()
    for invalid_time in (179.99, 180.1):
        score["sim_time"] = invalid_time
        assert verify_match.violations(score, "red", 180, False)


def test_full_match_requires_mustika_even_when_score_is_high():
    score = sample_score()
    score["red"].update(
        total_points=420,
        transfer_deliveries=6,
        sky_blocks_on_top=2,
        sanctuary_mandate=True,
        mustika_enshrined=False,
        mustika_points=0,
    )
    assert verify_match.violations(score, "red", 180, True)
    score["red"].update(mustika_enshrined=True, mustika_points=250)
    assert verify_match.violations(score, "red", 180, True) == []
