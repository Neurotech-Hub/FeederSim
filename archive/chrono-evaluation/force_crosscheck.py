"""Cross-check Chrono contact-callback forces against body contact forces and momentum change."""

import json
import math
import statistics
import sys
from pathlib import Path

import pychrono as chrono

sys.argv = [sys.argv[0], "mm-mg-ms", "results/pinch/unused.json", "0.15", "impulse"]
import pinch_force_check as pc

DURATION_S = 0.15


def vec(v):
    return [v.x, v.y, v.z]


def main():
    system, piston, sphere, piston_half_y, piston_half_z, solver = pc.build()
    index = piston.AddAccumulator()
    reporter = pc.Reporter()
    dt = pc.DT_S * pc.TIME_UNITS_PER_S
    steps = round(DURATION_S / pc.DT_S)
    sphere_mass = sphere.GetMass()
    piston_mass = piston.GetMass()
    gravity_force = sphere_mass * 9.81 * pc.LENGTH_UNITS_PER_M / pc.TIME_UNITS_PER_S**2
    rows = []
    for step in range(1, steps + 1):
        t_s = step * pc.DT_S
        applied_n = pc.FORCE_N * min(1.0, t_s / pc.RAMP_S)
        sphere_v_before = vec(sphere.GetPosDt())
        piston_v_before = vec(piston.GetPosDt())
        piston.EmptyAccumulator(index)
        piston.AccumulateForce(index, chrono.ChVector3d(applied_n * pc.FORCE_UNITS_PER_N, 0, 0), piston.GetPos(), False)
        system.DoStepDynamics(dt)

        reporter.contacts = []
        system.GetContactContainer().ReportAllContacts(reporter)
        callback_sphere = [0.0, 0.0, 0.0]
        callback_piston = [0.0, 0.0, 0.0]
        ceiling = 0.0
        piston_sphere = 0.0
        for c in reporter.contacts:
            names = {c["a"], c["b"]}
            # worldForceN is already divided by FORCE_UNITS_PER_N. Restore simulation units.
            f = [v * pc.FORCE_UNITS_PER_N for v in c["worldForceN"]]
            if "sphere" in names:
                # The reported force acts on the second body. Reverse it for the first body.
                sign = 1.0 if c["b"] == "sphere" else -1.0
                for i in range(3):
                    callback_sphere[i] += sign * f[i]
            if "piston" in names:
                sign = 1.0 if c["b"] == "piston" else -1.0
                for i in range(3):
                    callback_piston[i] += sign * f[i]
            if names == {"ceiling", "sphere"}:
                ceiling += c["forceMagnitudeN"] * pc.FORCE_UNITS_PER_N
            if names == {"piston", "sphere"}:
                piston_sphere += c["forceMagnitudeN"] * pc.FORCE_UNITS_PER_N

        system.GetContactContainer().ComputeContactForces()
        sphere_body_force = vec(sphere.GetContactForce())
        piston_body_force = vec(piston.GetContactForce())

        sphere_v_after = vec(sphere.GetPosDt())
        piston_v_after = vec(piston.GetPosDt())
        sphere_momentum_force = [sphere_mass * (sphere_v_after[i] - sphere_v_before[i]) / dt for i in range(3)]
        piston_momentum_force = [piston_mass * (piston_v_after[i] - piston_v_before[i]) / dt for i in range(3)]

        if step % max(1, round(0.001 / pc.DT_S)) == 0:
            rows.append({
                "timeS": t_s,
                "appliedForceN": applied_n,
                "sphereXMm": sphere.GetPos().x,
                "pistonXMm": piston.GetPos().x,
                "callbackSphereForceSim": callback_sphere,
                "bodySphereContactForceSim": sphere_body_force,
                "sphereMomentumForceSim": sphere_momentum_force,
                "sphereGravityForceSim": [0.0, -gravity_force, 0.0],
                "callbackPistonForceSim": callback_piston,
                "bodyPistonContactForceSim": piston_body_force,
                "pistonMomentumForceSim": piston_momentum_force,
                "ceilingCallbackForceSim": ceiling,
                "pistonSphereCallbackForceSim": piston_sphere,
                "contacts": len(reporter.contacts),
            })

    output = Path("results/pinch/force-crosscheck-mm-mg-ms.json")
    output.write_text(json.dumps({
        "forceUnitsPerN": pc.FORCE_UNITS_PER_N,
        "timestepSimulationUnits": dt,
        "sphereMassSimulationUnits": sphere_mass,
        "pistonMassSimulationUnits": piston_mass,
        "note": "Forces in this file are in simulation units: mg*mm/ms^2, equal to 0.001 N.",
        "samples": rows,
    }, indent=2))

    hold = [r for r in rows if r["timeS"] >= 0.05]
    def mag(v):
        return math.sqrt(sum(x*x for x in v))
    def summarize(name, values):
        print(f"{name}: median {statistics.median(values):.6g}, mean {statistics.mean(values):.6g}, max {max(values):.6g}, min {min(values):.6g} simulation units")

    print("force units per N:", pc.FORCE_UNITS_PER_N, "dt:", dt, "sphere mass:", sphere_mass)
    summarize("ceiling callback magnitude", [r["ceilingCallbackForceSim"] for r in hold])
    summarize("piston-sphere callback magnitude", [r["pistonSphereCallbackForceSim"] for r in hold])
    summarize("sphere callback resultant magnitude", [mag(r["callbackSphereForceSim"]) for r in hold])
    summarize("sphere GetContactForce magnitude", [mag(r["bodySphereContactForceSim"]) for r in hold])
    summarize("sphere momentum-change force magnitude", [mag(r["sphereMomentumForceSim"]) for r in hold])
    summarize("piston callback resultant x", [r["callbackPistonForceSim"][0] for r in hold])
    summarize("piston GetContactForce x", [r["bodyPistonContactForceSim"][0] for r in hold])
    summarize("piston momentum-change force x", [r["pistonMomentumForceSim"][0] for r in hold])

    differences = []
    for r in hold:
        differences.append(mag([r["callbackSphereForceSim"][i] - r["bodySphereContactForceSim"][i] for i in range(3)]))
    summarize("difference between sphere callback sum and GetContactForce", differences)

    print("\nSelected samples, simulation units:")
    for r in hold[::10][:10]:
        print(f"t={r['timeS']:.3f} applied={r['appliedForceN']:.4f} N")
        print("  callback sphere", [round(v, 5) for v in r["callbackSphereForceSim"]],
              "GetContactForce sphere", [round(v, 5) for v in r["bodySphereContactForceSim"]],
              "momentum sphere", [round(v, 5) for v in r["sphereMomentumForceSim"]],
              "gravity y", round(-gravity_force, 8))
        print("  callback piston", [round(v, 5) for v in r["callbackPistonForceSim"]],
              "GetContactForce piston", [round(v, 5) for v in r["bodyPistonContactForceSim"]],
              "momentum piston", [round(v, 5) for v in r["pistonMomentumForceSim"]])
        print("  ceiling callback", round(r["ceilingCallbackForceSim"], 5), "piston-sphere callback", round(r["pistonSphereCallbackForceSim"], 5))
    print("wrote", output)


if __name__ == "__main__":
    main()
