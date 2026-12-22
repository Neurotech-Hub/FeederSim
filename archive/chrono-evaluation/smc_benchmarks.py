"""
SMC (compliant contact) version of the Chrono primitive benchmarks.

Run only because the NSC benchmarks did not sustain a jam.
Geometry, masses, friction, and acceptance criteria are shared with benchmarks.py.
"""

import argparse
import json
from pathlib import Path

import pychrono as chrono

import benchmarks as b


def smc_material(friction, restitution, stiffness, damping):
    mat = chrono.ChContactMaterialSMC()
    mat.SetFriction(friction)
    mat.SetRestitution(restitution)
    mat.SetYoungModulus(stiffness)
    mat.SetKn(stiffness)
    mat.SetKt(stiffness)
    mat.SetGn(damping)
    mat.SetGt(damping * 0.5)
    return mat


def configure(stiffness, damping, force_model):
    def material(friction, restitution):
        return smc_material(friction, restitution, stiffness, damping)

    def make_system(solver_name, max_iterations, gravity):
        chrono.ChCollisionModel.SetDefaultSuggestedEnvelope(b.ENVELOPE)
        chrono.ChCollisionModel.SetDefaultSuggestedMargin(b.MARGIN)
        system = chrono.ChSystemSMC()
        system.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)
        system.SetGravitationalAcceleration(chrono.ChVector3d(0, -gravity * b.LENGTH_UNITS_PER_M, 0))
        if force_model == "Hooke":
            system.SetContactForceModel(chrono.ChSystemSMC.Hooke)
        elif force_model == "Hertz":
            system.SetContactForceModel(chrono.ChSystemSMC.Hertz)
        else:
            raise ValueError(force_model)
        system.SetTimestepperType(chrono.ChTimestepper.Type_EULER_IMPLICIT_LINEARIZED)
        return system

    b.material = material
    b.make_system = make_system


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--stiffness", type=float, default=2e5, help="Normal stiffness in N/m for the Hooke model")
    parser.add_argument("--damping", type=float, default=40.0)
    parser.add_argument("--force-model", default="Hooke", choices=["Hooke", "Hertz"])
    parser.add_argument("--timestep", type=float, default=0.0000078125)
    parser.add_argument("--only", default="all", choices=["all", "jamming", "force"])
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    configure(args.stiffness, args.damping, args.force_model)
    jamming = []
    force = []
    if args.only in ("all", "jamming"):
        jamming.append({"name": "Negative control, no sphere", **b.run_jamming(False, b.CONTROLLER_FORCE_UNITS, "SMC", 0, args.timestep)})
        jamming.append({"name": "0.3 mm sphere, controller load", **b.run_jamming(True, b.CONTROLLER_FORCE_UNITS, "SMC", 0, args.timestep)})
    if args.only in ("all", "force"):
        for test in ("A", "B", "C"):
            for load in (0.001, 0.01, 0.1, 1.18):
                force.append(b.run_force_balance(test, load, "SMC", 0, args.timestep))

    report = {
        "engine": "Project Chrono / PyChrono 10.0.0",
        "formulation": "ChSystemSMC",
        "contactForceModel": args.force_model,
        "normalStiffness": args.stiffness,
        "normalDamping": args.damping,
        "timestepS": args.timestep,
        "lengthUnit": "millimetre",
        "collisionEnvelopeUm": b.ENVELOPE * b.UM_PER_LENGTH_UNIT,
        "collisionMarginUm": b.MARGIN * b.UM_PER_LENGTH_UNIT,
        "sphereMassKg": b.SPHERE_MASS,
        "jamming": jamming,
        "forceBalance": force,
    }
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2))

    for r in jamming:
        print(" | ".join([
            r["name"], r["outcome"],
            f"piston {r['pistonStartMm']:.3f} -> {r['pistonFinalMm']:.3f} mm",
            f"velocity {r['pistonFinalVelocityMmS']:.4f} mm/s",
            f"sphere final {r['sphereFinalMm']}",
            f"channel overlap {r['maximumOverlapWhileOverFloorUm']:.3f} µm",
            f"piston-sphere overlap {r['maximumPistonSphereOverlapUm']:.3f} µm",
            f"stopped {r['stoppedForFinalHalfSecond']}",
            f"applied final {r['meanAppliedActuatorForceDuringFinalHalfSecondN']:.5f} N",
            f"piston-sphere force final {r['meanPistonSphereForceDuringFinalHalfSecondN']:.5f} N",
            f"channel force final {r['meanSphereChannelForceDuringFinalHalfSecondN']:.5f} N",
            f"runtime {r['runtimeS']:.2f} s",
        ]))
    for r in force:
        print(" | ".join([
            f"{r['test']} load {r['appliedLoadN']} N", r["outcome"],
            f"eq overlap {r['equilibriumOverlapUm']:.3f} µm",
            f"max overlap {r['maximumOverlapUm']:.3f} µm",
            f"reaction {r['reactionForceAtFixedCuboidN']:.6f} N ({100 * r['reactionForceAsFractionOfLoad']:.1f}%)",
            f"pusher-sphere {r['forceBetweenPusherAndSphereN']}",
            f"motion {r['drivenBodyMotionDuringFinalHalfSecondUm']:.6f} µm",
            f"velocity {r['drivenBodyFinalVelocityMmS']:.6f} mm/s",
            f"runtime {r['runtimeS']:.2f} s",
        ]))
    print(f"wrote {output}")


if __name__ == "__main__":
    main()
