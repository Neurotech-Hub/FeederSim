"""Summarize Gate P benchmark JSON files: python3 summarize.py [file ...]"""
import glob
import json
import os
import sys

files = sys.argv[1:] or sorted(glob.glob(os.path.join(os.path.dirname(__file__), "*.json")))
rows = []
for f in files:
    d = json.load(open(f))
    prof = d.get("profile") or {}
    rot = prof.get("rotate", {})
    phases = rot.get("phases", {})
    world = phases.get("worldStep", {}).get("totalMs", 0)
    total = rot.get("step", {}).get("totalMs", 0)
    audit = (d.get("stlAudit") or {}).get("overall") or {}
    debris = d["bodies"]["particles"] - d["params"]["pelletCount"] if d.get("bodies") else 0
    rows.append(
        {
            "run": os.path.basename(f).replace(".json", ""),
            "wall_s": round(d.get("totalWallS", d["settle"]["wallS"] + d["rotate"]["wallS"]), 1),
            "settle_s": round(d["settle"]["wallS"], 1),
            "rotate_s": round(d["rotate"]["wallS"], 1),
            "sim_s": round(d["settle"]["simulatedS"] + d["rotate"]["simulatedS"], 3),
            "colliders": d.get("colliders"),
            "rot_ms_p50": round(rot.get("step", {}).get("p50Ms", 0), 2),
            "rot_ms_p99": round(rot.get("step", {}).get("p99Ms", 0), 2),
            "world_share": round(world / total, 3) if total else None,
            "angle_deg": round(d["rotor"]["actualDeg"], 1),
            "pellets_out": d["crossings"]["pellets"],
            "debris_out": d["crossings"]["debris"],
            "reward": [c["rewardPellets"] for c in d["cycles"]],
            "class": [c["classification"] for c in d["cycles"]],
            "stalls": d["stallEvents"],
            "peak_res_uNm": round(d["peakContactResistanceNm"] * 1e6, 1),
            "audit_max_um": round(audit.get("maxUm", 0), 1),
            "audit_over50": audit.get("particleSamplesOver50"),
            "audit_centres_inside": audit.get("centresInsideSolid"),
            "audit_samples": audit.get("samples"),
            "pellet_audit": {k: round(v, 1) for k, v in (audit.get("byKind") or {}).get("pellet", {}).items() if isinstance(v, (int, float))},
            "debris_audit": {k: round(v, 1) for k, v in (audit.get("byKind") or {}).get("debris", {}).items() if isinstance(v, (int, float))},
            "capped": d.get("wallCapped"),
        }
    )
keys = list(rows[0].keys()) if rows else []
for r in rows:
    print(" | ".join(f"{k}={r[k]}" for k in keys))
