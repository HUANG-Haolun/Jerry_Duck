"""Evaluate raw (zero post-processing) M1 ONNX candidates on full sim2real suite + raw sanity audit."""
import argparse, json, subprocess
from pathlib import Path

OPS = Path.home() / "jduck_ops"
M1 = Path(__file__).resolve().parent
VENV_PY = str(Path.home() / "rl_control/third_party/microduck_rl/.venv/bin/python")

def run_json(cmd: list[str], cache_path: Path):
    if not cache_path.exists():
        out = subprocess.check_output(cmd, text=True)
        tmp = cache_path.with_suffix(".tmp")
        tmp.write_text(out)
        tmp.replace(cache_path)
    return json.loads(cache_path.read_text())

def score_one(tag: str, onnx_path: Path) -> dict:
    eval_rows = run_json([VENV_PY, str(OPS / "n12/eval.py"), str(onnx_path)], M1 / f"{tag}.eval54.json")
    carpet = run_json([VENV_PY, str(OPS / "n16/carpet_stress_eval.py"), str(onnx_path)], M1 / f"{tag}.carpet.json")["summary"]
    abrupt = run_json([VENV_PY, str(OPS / "n16/abrupt_stop_eval.py"), str(onnx_path)], M1 / f"{tag}.abrupt.json")["summary"]
    audit = run_json([VENV_PY, str(M1 / "raw_sanity_audit.py"), str(onnx_path)], M1 / f"{tag}.audit.json")

    eval_pass = sum(r[1]["pass"] for r in eval_rows)
    eval_falls = sum(r[1]["fall"] for r in eval_rows)
    carpet_pass = sum(int(carpet[k]["pass"].split("/")[0]) for k in ("hard_nominal", "carpet_nominal", "carpet_edge"))

    # Penalize head-whipping (>25 deg) or huge knee overshoot (>35 deg) on raw ONNX
    head_pen = max(0.0, audit["max_neck_tgt_deg"] - 25.0) * 1.5
    knee_pen = max(0.0, audit["knee_err_p95_deg"] - 24.0) * 2.0

    composite = (
        eval_pass * 2.0
        - eval_falls * 50.0
        + carpet_pass * 1.5
        + abrupt["passes"] * 1.8
        - abrupt["falls"] * 2.0
        + audit["survived"] * 3.0
        - head_pen
        - knee_pen
    )
    return {
        "composite": round(composite, 2),
        "eval_54": f"{eval_pass}/54 (falls={eval_falls})",
        "carpet_36": f"{carpet_pass}/36 [hard={carpet['hard_nominal']['pass']}, nom={carpet['carpet_nominal']['pass']}, edge={carpet['carpet_edge']['pass']}]",
        "abrupt_48": f"{abrupt['passes']}/48 (falls={abrupt['falls']}, lift={abrupt['mean_lift_mm']}mm)",
        "audit": audit,
    }

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("items", nargs="+")
    args = ap.parse_args()
    res = {}
    for it in args.items:
        tag, p = (it.split("=", 1) if "=" in it else (it, str(M1 / f"{it}.onnx")))
        mp = Path(p)
        if mp.exists():
            res[tag] = score_one(tag, mp)
    print(json.dumps(res, indent=2, ensure_ascii=False))
