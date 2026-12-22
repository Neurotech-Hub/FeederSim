"""
Short NSC/ADMM check near the pinch point with a gradually applied external force.
Compares millimetre/kilogram/second units with millimetre/milligram/millisecond units.
"""

import json
import math
import sys
import time
from pathlib import Path

import pychrono as chrono

import benchmarks as b

UNIT_SYSTEM = sys.argv[1]
OUTPUT = Path(sys.argv[2])

if UNIT_SYSTEM == "mm-kg-s":
    MASS_UNITS_PER_KG = 1.0
    TIME_UNITS_PER_S = 1.0
elif UNIT_SYSTEM == "mm-mg-ms":
    MASS_UNITS_PER_KG = 1e6
    TIME_UNITS_PER_S = 1e3
else:
    raise ValueError(UNIT_SYSTEM)

LENGTH_UNITS_PER_M = 1000.0
FORCE_UNITS_PER_N = MASS_UNITS_PER_KG * LENGTH_UNITS_PER_M / TIME_UNITS_PER_S**2
# Impulse is force times time.
IMPULSE_UNITS = FORCE_UNITS_PER_N * TIME_UNITS_PER_S

DURATION_S = float(sys.argv[3]) if len(sys.argv) > 3 else 0.15
TOLERANCE_MODE = sys.argv[4] if len(sys.argv) > 4 else "impulse"
RAMP_S = 0.05
DT_S = 7.8125e-6
WALL_LIMIT_S = 30.0
FORCE_N = b.CONTROLLER_FORCE_N

SPHERE_START_X = 2.40
PISTON_HALF_X = 0.1
PISTON_START_X = SPHERE_START_X - b.SPHERE_RADIUS - 0.02 - PISTON_HALF_X


def material(friction, restitution):
    mat = chrono.ChContactMaterialNSC()
    mat.SetFriction(friction)
    mat.SetRestitution(restitution)
    return mat


def inertia_scale():
    return MASS_UNITS_PER_KG


class Reporter(chrono.ReportContactCallback):
    def __init__(self):
        super().__init__()
        self.contacts = []

    def OnReportContact(self, pA, pB, plane_coord, distance, eff_radius, cforce, ctorque, modA, modB, cnstr_offset):
        a = chrono.CastToChBody(modA)
        c = chrono.CastToChBody(modB)
        # The contact plane's x axis is the contact normal.
        normal = plane_coord * chrono.ChVector3d(1, 0, 0)
        world_force = plane_coord * cforce
        self.contacts.append({
            "a": a.GetName() if a else "",
            "b": c.GetName() if c else "",
            "normal": [normal.x, normal.y, normal.z],
            "pointA_mm": [pA.x, pA.y, pA.z],
            "pointB_mm": [pB.x, pB.y, pB.z],
            "distanceUm": distance * 1000,
            "normalForceN": cforce.x / FORCE_UNITS_PER_N,
            "forceMagnitudeN": math.sqrt(cforce.x**2 + cforce.y**2 + cforce.z**2) / FORCE_UNITS_PER_N,
            "worldForceN": [world_force.x / FORCE_UNITS_PER_N, world_force.y / FORCE_UNITS_PER_N, world_force.z / FORCE_UNITS_PER_N],
        })
        return True


def add_box(system, mat, size, position, rotation=None, fixed=True, mass=None, family=b.FAMILY_CHANNEL, mask=None, name=""):
    body = chrono.ChBody()
    body.SetName(name)
    body.SetFixed(fixed)
    body.SetPos(chrono.ChVector3d(*position))
    if rotation is not None:
        body.SetRot(rotation)
    if mass is not None:
        m = mass * MASS_UNITS_PER_KG
        body.SetMass(m)
        sx, sy, sz = size
        body.SetInertiaXX(chrono.ChVector3d(
            m * (sy**2 + sz**2) / 12,
            m * (sx**2 + sz**2) / 12,
            m * (sx**2 + sy**2) / 12,
        ))
    body.AddCollisionShape(chrono.ChCollisionShapeBox(mat, size[0], size[1], size[2]))
    body.EnableCollision(True)
    model = body.GetCollisionModel()
    model.SetEnvelope(b.ENVELOPE)
    model.SetSafeMargin(b.MARGIN)
    model.SetFamily(family)
    if mask is not None:
        model.SetFamilyMask(sum(1 << other for other in mask))
    system.Add(body)
    return body


def anchor(system, position):
    body = chrono.ChBody()
    body.SetName("anchor")
    body.SetFixed(True)
    body.SetPos(chrono.ChVector3d(*position))
    body.EnableCollision(False)
    system.Add(body)
    return body


def build():
    chrono.ChCollisionModel.SetDefaultSuggestedEnvelope(b.ENVELOPE)
    chrono.ChCollisionModel.SetDefaultSuggestedMargin(b.MARGIN)
    system = chrono.ChSystemNSC()
    system.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)
    gravity = 9.81 * LENGTH_UNITS_PER_M / TIME_UNITS_PER_S**2
    system.SetGravitationalAcceleration(chrono.ChVector3d(0, -gravity, 0))
    solver = chrono.ChSolverADMM()
    solver.SetMaxIterations(50)
    # Dual tolerance has impulse dimensions. Keep the same physical tolerance.
    reference_impulse_units = 1000.0  # mm-kg-s: force unit is 1e-3 N, time is seconds
    if TOLERANCE_MODE == "impulse":
        solver.SetToleranceDual(1e-6 * IMPULSE_UNITS / reference_impulse_units)
    elif TOLERANCE_MODE == "inverse-impulse":
        solver.SetToleranceDual(1e-6 * reference_impulse_units / IMPULSE_UNITS)
    else:
        solver.SetToleranceDual(1e-6)
    system.SetSolver(solver)
    system.SetTimestepperType(chrono.ChTimestepper.Type_EULER_IMPLICIT_PROJECTED)

    mat = material(b.SURFACE_FRICTION, b.SURFACE_RESTITUTION)
    thickness = 1.0
    floor_start = -3.0
    floor_end = b.CHANNEL_LENGTH + 3.0
    mask = {b.FAMILY_SPHERE}
    add_box(system, mat, (floor_end - floor_start, thickness, 4.0),
            ((floor_start + floor_end) / 2, -thickness / 2, 0), mask=mask, name="floor")
    angle = math.atan(b.SLOPE)
    slab_length = b.CHANNEL_LENGTH / math.cos(angle)
    mid_x = b.CHANNEL_LENGTH / 2
    mid_gap = b.ceiling_gap(mid_x)
    add_box(system, mat, (slab_length, thickness, 4.0),
            (mid_x + math.sin(angle) * thickness / 2, mid_gap + math.cos(angle) * thickness / 2, 0),
            rotation=chrono.QuatFromAngleZ(-angle), mask=mask, name="ceiling")
    add_box(system, mat, (3.0, thickness, 4.0),
            (b.CHANNEL_LENGTH + 1.5, b.MIN_GAP + thickness / 2, 0), mask=mask, name="ceiling-exit")
    add_box(system, mat, (3.0, thickness, 4.0),
            (-1.5, b.ENTRANCE_GAP + thickness / 2, 0), mask=mask, name="ceiling-entrance")
    for sign in (-1, 1):
        add_box(system, mat, (floor_end - floor_start, 4.0, thickness),
                ((floor_start + floor_end) / 2, 1.0, sign * (b.SIDE_HALF_WIDTH + thickness / 2)),
                mask=mask, name=f"side{sign}")

    piston_half_y = (b.ENTRANCE_GAP / 2) * 0.95
    piston_half_z = b.SIDE_HALF_WIDTH * 0.95
    piston = add_box(
        system, material(b.SURFACE_FRICTION, b.SURFACE_RESTITUTION),
        (2 * PISTON_HALF_X, 2 * piston_half_y, 2 * piston_half_z),
        (PISTON_START_X, b.ENTRANCE_GAP / 2, 0),
        fixed=False, mass=b.PISTON_MASS, family=b.FAMILY_PISTON, mask={b.FAMILY_SPHERE}, name="piston",
    )
    guide = chrono.ChLinkLockPrismatic()
    guide.Initialize(piston, anchor(system, piston.GetPos()),
                     chrono.ChFramed(piston.GetPos(), chrono.Q_ROTATE_Z_TO_X))
    system.AddLink(guide)

    smat = material(b.SPHERE_FRICTION, b.SPHERE_RESTITUTION)
    sphere = chrono.ChBody()
    sphere.SetName("sphere")
    sphere.SetPos(chrono.ChVector3d(SPHERE_START_X, b.SPHERE_RADIUS, 0))
    mass = b.SPHERE_MASS * MASS_UNITS_PER_KG
    sphere.SetMass(mass)
    inertia = 0.4 * mass * b.SPHERE_RADIUS**2
    sphere.SetInertiaXX(chrono.ChVector3d(inertia, inertia, inertia))
    sphere.AddCollisionShape(chrono.ChCollisionShapeSphere(smat, b.SPHERE_RADIUS))
    sphere.EnableCollision(True)
    model = sphere.GetCollisionModel()
    model.SetEnvelope(b.ENVELOPE)
    model.SetSafeMargin(b.MARGIN)
    model.SetFamily(b.FAMILY_SPHERE)
    model.SetFamilyMask(sum(1 << other for other in (b.FAMILY_CHANNEL, b.FAMILY_PISTON)))
    system.Add(sphere)
    return system, piston, sphere, piston_half_y, piston_half_z, solver


def overlaps(sphere, piston, piston_half_y, piston_half_z):
    p = sphere.GetPos()
    floor = max(0.0, b.SPHERE_RADIUS - p.y)
    ceiling = max(0.0, b.SPHERE_RADIUS - b.ceiling_distance(p.x, p.y))
    sides = max(0.0, b.SPHERE_RADIUS - (b.SIDE_HALF_WIDTH - abs(p.z)))
    q = piston.GetPos()
    dx = max(abs(p.x - q.x) - PISTON_HALF_X, 0.0)
    dy = max(abs(p.y - b.ENTRANCE_GAP / 2) - piston_half_y, 0.0)
    dz = max(abs(p.z) - piston_half_z, 0.0)
    if dx == 0 and dy == 0 and dz == 0:
        piston_overlap = b.SPHERE_RADIUS
    else:
        piston_overlap = max(0.0, b.SPHERE_RADIUS - math.hypot(dx, dy, dz))
    return floor, ceiling, sides, piston_overlap


def main():
    system, piston, sphere, piston_half_y, piston_half_z, solver = build()
    index = piston.AddAccumulator()
    reporter = Reporter()
    dt = DT_S * TIME_UNITS_PER_S
    steps = round(DURATION_S / DT_S)
    initial_sphere = (sphere.GetPos().x, sphere.GetPos().y, sphere.GetPos().z)
    initial = overlaps(sphere, piston, piston_half_y, piston_half_z)
    samples = []
    first_trapped = None
    max_overlap = 0.0
    max_piston_overlap = 0.0
    limited = False
    started = time.perf_counter()
    pinch_x = (b.ENTRANCE_GAP - 2 * b.SPHERE_RADIUS) / b.SLOPE

    for step in range(steps + 1):
        t_s = step * DT_S
        applied_n = FORCE_N * min(1.0, t_s / RAMP_S)
        contacts = []
        if step > 0:
            piston.EmptyAccumulator(index)
            piston.AccumulateForce(index, chrono.ChVector3d(applied_n * FORCE_UNITS_PER_N, 0, 0), piston.GetPos(), False)
            system.DoStepDynamics(dt)
            reporter.contacts = []
            system.GetContactContainer().ReportAllContacts(reporter)
            contacts = reporter.contacts

        floor, ceiling, sides, piston_overlap = overlaps(sphere, piston, piston_half_y, piston_half_z)
        channel_overlap = max(floor, ceiling, sides)
        max_overlap = max(max_overlap, channel_overlap)
        max_piston_overlap = max(max_piston_overlap, piston_overlap)
        sp = sphere.GetPos()
        pp = piston.GetPos()
        trapped_contacts = [c for c in contacts if "sphere" in (c["a"], c["b"]) and ({c["a"], c["b"]} & {"ceiling", "floor", "ceiling-exit"})]
        touches_ceiling = any("ceiling" in (c["a"], c["b"]) and "sphere" in (c["a"], c["b"]) for c in contacts)
        touches_piston = any({c["a"], c["b"]} == {"piston", "sphere"} for c in contacts)
        sample = {
            "timeS": t_s,
            "appliedForceN": applied_n,
            "pistonXMm": pp.x,
            "pistonVelocityMmS": piston.GetPosDt().x * TIME_UNITS_PER_S,
            "sphereXMm": sp.x,
            "sphereYMm": sp.y,
            "sphereZMm": sp.z,
            "sphereDisplacementMm": math.dist((sp.x, sp.y, sp.z), initial_sphere),
            "sphereVelocityMmS": [sphere.GetPosDt().x * TIME_UNITS_PER_S, sphere.GetPosDt().y * TIME_UNITS_PER_S, sphere.GetPosDt().z * TIME_UNITS_PER_S],
            "localGapMm": b.ceiling_gap(sp.x),
            "channelOverlapUm": channel_overlap * 1000,
            "ceilingOverlapUm": ceiling * 1000,
            "floorOverlapUm": floor * 1000,
            "pistonSphereOverlapUm": piston_overlap * 1000,
            "contacts": contacts,
        }
        if first_trapped is None and touches_ceiling and touches_piston:
            first_trapped = sample
        if step % max(1, round(0.001 / DT_S)) == 0 or step == steps or (first_trapped is sample):
            samples.append(sample)
        if time.perf_counter() - started > WALL_LIMIT_S:
            limited = True
            if samples[-1] is not sample:
                samples.append(sample)
            break

    runtime = time.perf_counter() - started
    end = samples[-1]
    result = {
        "unitSystem": UNIT_SYSTEM,
        "massUnitsPerKg": MASS_UNITS_PER_KG,
        "timeUnitsPerS": TIME_UNITS_PER_S,
        "forceUnitsPerN": FORCE_UNITS_PER_N,
        "sphereMassInSimulationUnits": b.SPHERE_MASS * MASS_UNITS_PER_KG,
        "pistonMassInSimulationUnits": b.PISTON_MASS * MASS_UNITS_PER_KG,
        "gravityInSimulationUnits": 9.81 * LENGTH_UNITS_PER_M / TIME_UNITS_PER_S**2,
        "timestepInSimulationUnits": dt,
        "dualTolerance": solver.GetToleranceDual(),
        "dualToleranceMode": TOLERANCE_MODE,
        "primalTolerance": solver.GetTolerancePrimal(),
        "formulation": "ChSystemNSC",
        "solver": "ADMM",
        "iterations": 50,
        "pinchPointXMm": pinch_x,
        "sphereStartXMm": SPHERE_START_X,
        "pistonStartXMm": PISTON_START_X,
        "initialOverlapUm": max(initial) * 1000,
        "requestedDurationS": DURATION_S,
        "simulatedDurationS": end["timeS"],
        "wallClockLimitReached": limited,
        "runtimeS": runtime,
        "maximumChannelOverlapUm": max_overlap * 1000,
        "maximumPistonSphereOverlapUm": max_piston_overlap * 1000,
        "firstTrapped": first_trapped,
        "final": end,
        "samples": samples,
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(result, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k not in ("samples", "firstTrapped", "final")}, indent=2))
    print("first trapped:", None if first_trapped is None else {k: first_trapped[k] for k in first_trapped if k != "contacts"})
    if first_trapped:
        for c in first_trapped["contacts"]:
            print("  contact", c)
    print("final:", {k: end[k] for k in end if k != "contacts"})
    for c in end["contacts"]:
        print("  final contact", c)


if __name__ == "__main__":
    main()
