"""
Project Chrono minimum-viability benchmarks, replicating the Rapier diagnostics.

- Negative control without the sphere.
- Static force-balance tests A, B, and C at 1, 10, 100, and 1,180 mN.
- Converging-channel jamming benchmark with a 0.300 mm sphere and a 0.132 mm minimum gap.

Simulation lengths are in millimetres; reported quantities are converted to millimetres,
micrometres, and newtons. Geometry and acceptance criteria match rapier/src/cli/jamming.ts and
rapier/src/cli/force-balance.ts. Contact formulation is ChSystemNSC.
"""

import argparse
import json
import math
import time
from pathlib import Path

import pychrono as chrono

# Lengths are expressed in millimetres. In SI metres, the Bullet collision
# system in this PyChrono build did not generate contacts for the 0.15 mm
# sphere. With millimetres, the same sphere contacts the surfaces and the
# reaction matches the applied load. Mass stays in kilograms and time in seconds,
# so forces are in kg·mm/s², which is 1/1000 N.
LENGTH_UNITS_PER_M = 1000.0
MM = 1.0
FORCE_UNITS_PER_N = LENGTH_UNITS_PER_M
UM_PER_LENGTH_UNIT = 1000.0

SPHERE_DIAMETER = 0.3 * MM
SPHERE_RADIUS = SPHERE_DIAMETER / 2
MIN_GAP = 0.132 * MM
ENTRANCE_GAP = 0.6 * MM
CHANNEL_LENGTH = 4 * MM
SIDE_HALF_WIDTH = 0.25 * MM
DURATION_S = 2.0
HOLD_S = 0.5
STOP_DISPLACEMENT_M = 1e-6 * LENGTH_UNITS_PER_M
OVERLAP_LIMIT_M = 10e-6 * LENGTH_UNITS_PER_M

DRUM_RADIUS_M = 0.007
CONTROLLER_TORQUE_NM = 0.02 * 0.35 + 0.0008 * ((15 * 2 * math.pi) / 60)
CONTROLLER_FORCE_N = CONTROLLER_TORQUE_NM / DRUM_RADIUS_M
TARGET_SPEED_M_S = ((15 * 2 * math.pi) / 60) * DRUM_RADIUS_M * LENGTH_UNITS_PER_M
CONTROLLER_FORCE_UNITS = CONTROLLER_FORCE_N * FORCE_UNITS_PER_N
# The velocity controller reaches the force limit when the piston is stopped.
# A larger gain makes the discrete controller oscillate between the force limits.
GAIN = CONTROLLER_FORCE_UNITS / TARGET_SPEED_M_S

# Same pair coefficients as the Rapier benchmark.
FRICTION_PELLET_PELLET = 0.6
FRICTION_PELLET_HOUSING = 0.5
FRICTION_DEBRIS = 0.6
RESTITUTION_PELLET_PELLET = 0.3
RESTITUTION_PELLET_HOPPER = 0.3
RESTITUTION_DEBRIS = 0.2
SURFACE_FRICTION = max(0.0, 2 * FRICTION_PELLET_HOUSING - FRICTION_PELLET_PELLET)
SURFACE_RESTITUTION = max(0.0, 2 * RESTITUTION_PELLET_HOPPER - RESTITUTION_PELLET_PELLET)
SPHERE_FRICTION = FRICTION_DEBRIS
SPHERE_RESTITUTION = max(0.0, 2 * RESTITUTION_DEBRIS - RESTITUTION_PELLET_PELLET)

PELLET_VOLUME_M3 = math.pi * (3.5e-3 / 2) ** 2 * 2.5e-3
SPHERE_MASS = (0.00002 / PELLET_VOLUME_M3) * (4 / 3) * math.pi * (0.15e-3) ** 3
PISTON_MASS = 0.001

SLOPE = (ENTRANCE_GAP - MIN_GAP) / CHANNEL_LENGTH
CEILING_NORMAL_LENGTH = math.hypot(SLOPE, 1)

# Collision envelope and margin, explicit for submillimetre geometry.
ENVELOPE = 1e-6 * LENGTH_UNITS_PER_M
MARGIN = 0.5e-6 * LENGTH_UNITS_PER_M

FAMILY_CHANNEL = 1
FAMILY_SPHERE = 2
FAMILY_PISTON = 3


def ceiling_gap(x):
    if x <= 0:
        return ENTRANCE_GAP
    if x >= CHANNEL_LENGTH:
        return MIN_GAP
    return ENTRANCE_GAP - SLOPE * x


def ceiling_distance(x, y):
    if x >= CHANNEL_LENGTH:
        return MIN_GAP - y
    if x <= 0:
        return ENTRANCE_GAP - y
    return (ENTRANCE_GAP - SLOPE * x - y) / CEILING_NORMAL_LENGTH


def material(friction, restitution):
    mat = chrono.ChContactMaterialNSC()
    mat.SetFriction(friction)
    mat.SetRestitution(restitution)
    return mat


def make_system(solver_name, max_iterations, gravity):
    chrono.ChCollisionModel.SetDefaultSuggestedEnvelope(ENVELOPE)
    chrono.ChCollisionModel.SetDefaultSuggestedMargin(MARGIN)
    system = chrono.ChSystemNSC()
    system.SetCollisionSystemType(chrono.ChCollisionSystem.Type_BULLET)
    system.SetGravitationalAcceleration(chrono.ChVector3d(0, -gravity * LENGTH_UNITS_PER_M, 0))
    if solver_name == "ADMM":
        solver = chrono.ChSolverADMM()
    elif solver_name == "APGD":
        solver = chrono.ChSolverAPGD()
    elif solver_name == "PSOR":
        solver = chrono.ChSolverPSOR()
    else:
        raise ValueError(solver_name)
    solver.SetMaxIterations(max_iterations)
    system.SetSolver(solver)
    # Non-projected implicit Euler leaves the 1.176e-8 kg sphere unaffected by gravity.
    system.SetTimestepperType(chrono.ChTimestepper.Type_EULER_IMPLICIT_PROJECTED)
    return system


def add_box(system, mat, size, position, rotation=None, fixed=True, mass=None, family=FAMILY_CHANNEL, mask=None, name=""):
    body = chrono.ChBody()
    body.SetName(name)
    body.SetFixed(fixed)
    body.SetPos(chrono.ChVector3d(*position))
    if rotation is not None:
        body.SetRot(rotation)
    if mass is not None:
        body.SetMass(mass)
        sx, sy, sz = size
        body.SetInertiaXX(chrono.ChVector3d(
            mass * (sy**2 + sz**2) / 12,
            mass * (sx**2 + sz**2) / 12,
            mass * (sx**2 + sy**2) / 12,
        ))
    shape = chrono.ChCollisionShapeBox(mat, size[0], size[1], size[2])
    body.AddCollisionShape(shape)
    body.EnableCollision(True)
    model = body.GetCollisionModel()
    model.SetEnvelope(ENVELOPE)
    model.SetSafeMargin(MARGIN)
    model.SetFamily(family)
    if mask is not None:
        model.SetFamilyMask(sum(1 << other for other in mask))
    system.Add(body)
    return body


def add_sphere(system, position, family_mask):
    mat = material(SPHERE_FRICTION, SPHERE_RESTITUTION)
    body = chrono.ChBody()
    body.SetName("sphere")
    body.SetPos(chrono.ChVector3d(*position))
    body.SetMass(SPHERE_MASS)
    inertia = 0.4 * SPHERE_MASS * SPHERE_RADIUS**2
    body.SetInertiaXX(chrono.ChVector3d(inertia, inertia, inertia))
    body.AddCollisionShape(chrono.ChCollisionShapeSphere(mat, SPHERE_RADIUS))
    body.EnableCollision(True)
    model = body.GetCollisionModel()
    model.SetEnvelope(ENVELOPE)
    model.SetSafeMargin(MARGIN)
    model.SetFamily(FAMILY_SPHERE)
    model.SetFamilyMask(sum(1 << other for other in family_mask))
    system.Add(body)
    return body


class ContactReporter(chrono.ReportContactCallback):
    def __init__(self):
        super().__init__()
        self.contacts = []

    def reset(self):
        self.contacts = []

    def OnReportContact(self, pA, pB, plane_coord, distance, eff_radius, cforce, ctorque, modA, modB, cnstr_offset):
        name_a = chrono.CastToChBody(modA).GetName() if chrono.CastToChBody(modA) else ""
        name_b = chrono.CastToChBody(modB).GetName() if chrono.CastToChBody(modB) else ""
        force = plane_coord.transpose() * cforce if hasattr(plane_coord, "transpose") else cforce
        self.contacts.append({
            "a": name_a,
            "b": name_b,
            "distance": distance,
            "force": math.sqrt(cforce.x**2 + cforce.y**2 + cforce.z**2),
            "normal_force": abs(cforce.x),
            "world_force": (force.x, force.y, force.z),
        })
        return True


def pair_force(contacts, first, second):
    total = 0.0
    for c in contacts:
        if {c["a"], c["b"]} == {first, second}:
            total += c["force"]
    return total


def min_contact_distance(contacts):
    if not contacts:
        return None
    return min(c["distance"] for c in contacts)


def build_channel(system):
    mat = material(SURFACE_FRICTION, SURFACE_RESTITUTION)
    thickness = 1 * MM
    floor_start = -3 * MM
    floor_end = CHANNEL_LENGTH + 3 * MM
    mask = {FAMILY_SPHERE}
    add_box(system, mat, (floor_end - floor_start, thickness, 4 * MM),
            ((floor_start + floor_end) / 2, -thickness / 2, 0), mask=mask, name="floor")

    angle = math.atan(SLOPE)
    slab_length = CHANNEL_LENGTH / math.cos(angle)
    mid_x = CHANNEL_LENGTH / 2
    mid_gap = ceiling_gap(mid_x)
    nx = math.sin(angle)
    ny = math.cos(angle)
    rotation = chrono.QuatFromAngleZ(-angle)
    add_box(system, mat, (slab_length, thickness, 4 * MM),
            (mid_x + nx * thickness / 2, mid_gap + ny * thickness / 2, 0),
            rotation=rotation, mask=mask, name="ceiling")
    add_box(system, mat, (3 * MM, thickness, 4 * MM),
            (CHANNEL_LENGTH + 1.5 * MM, MIN_GAP + thickness / 2, 0), mask=mask, name="ceiling-exit")
    add_box(system, mat, (3 * MM, thickness, 4 * MM),
            (-1.5 * MM, ENTRANCE_GAP + thickness / 2, 0), mask=mask, name="ceiling-entrance")
    for sign in (-1, 1):
        add_box(system, mat, (floor_end - floor_start, 4 * MM, thickness),
                ((floor_start + floor_end) / 2, 1 * MM, sign * (SIDE_HALF_WIDTH + thickness / 2)),
                mask=mask, name=f"side{sign}")
    return floor_start, floor_end


def run_jamming(include_sphere, force_limit, solver_name, max_iterations, timestep):
    system = make_system(solver_name, max_iterations, 9.81)
    floor_start, floor_end = build_channel(system)

    piston_half_x = 0.1 * MM
    piston_start_x = -1.2 * MM
    piston_half_y = (ENTRANCE_GAP / 2) * 0.95
    piston_half_z = SIDE_HALF_WIDTH * 0.95
    piston = add_box(
        system,
        material(SURFACE_FRICTION, SURFACE_RESTITUTION),
        (2 * piston_half_x, 2 * piston_half_y, 2 * piston_half_z),
        (piston_start_x, ENTRANCE_GAP / 2, 0),
        fixed=False,
        mass=PISTON_MASS,
        family=FAMILY_PISTON,
        mask={FAMILY_SPHERE},
        name="piston",
    )
    guide = chrono.ChLinkLockPrismatic()
    guide.Initialize(piston, build_anchor(system, (piston_start_x, ENTRANCE_GAP / 2, 0)),
                     chrono.ChFramed(chrono.ChVector3d(piston_start_x, ENTRANCE_GAP / 2, 0), chrono.Q_ROTATE_Z_TO_X))
    system.AddLink(guide)

    sphere = None
    sphere_start_x = -0.5 * MM
    if include_sphere:
        sphere = add_sphere(system, (sphere_start_x, SPHERE_RADIUS, 0), {FAMILY_CHANNEL, FAMILY_PISTON})

    reporter = ContactReporter()
    force_index = piston.AddAccumulator()

    steps = round(DURATION_S / timestep)
    samples = []
    max_overlap = 0.0
    max_overlap_over_floor = 0.0
    max_piston_sphere_overlap = 0.0
    max_sphere_x_over_floor = -math.inf
    peak_piston_sphere_force = 0.0
    peak_sphere_channel_force = 0.0
    peak_applied_force = 0.0
    unstable = False
    min_reported_distance = math.inf
    started = time.perf_counter()

    initial_overlap = None
    for step in range(steps + 1):
        t = step * timestep
        applied = 0.0
        contacts = []
        if step > 0:
            velocity = piston.GetPosDt().x
            applied = max(-force_limit, min(force_limit, GAIN * (TARGET_SPEED_M_S - velocity)))
            piston.EmptyAccumulator(force_index)
            piston.AccumulateForce(force_index, chrono.ChVector3d(applied, 0, 0), piston.GetPos(), False)
            system.DoStepDynamics(timestep)
            reporter.reset()
            system.GetContactContainer().ReportAllContacts(reporter)
            contacts = reporter.contacts

        px = piston.GetPos().x
        pv = piston.GetPosDt().x
        overlap_floor = overlap_ceiling = overlap_sides = 0.0
        sx = sy = sz = None
        piston_overlap = 0.0
        if sphere is not None:
            pos = sphere.GetPos()
            sx, sy, sz = pos.x, pos.y, pos.z
            overlap_floor = max(0.0, SPHERE_RADIUS - sy)
            overlap_ceiling = max(0.0, SPHERE_RADIUS - ceiling_distance(sx, sy))
            overlap_sides = max(0.0, SPHERE_RADIUS - (SIDE_HALF_WIDTH - abs(sz)))
            dx = max(abs(sx - px) - piston_half_x, 0.0)
            dy = max(abs(sy - ENTRANCE_GAP / 2) - piston_half_y, 0.0)
            dz = max(abs(sz) - piston_half_z, 0.0)
            if dx == 0 and dy == 0 and dz == 0:
                piston_overlap = SPHERE_RADIUS + min(piston_half_x - abs(sx - px), piston_half_y - abs(sy - ENTRANCE_GAP / 2))
            else:
                piston_overlap = max(0.0, SPHERE_RADIUS - math.hypot(dx, dy, dz))
            max_piston_sphere_overlap = max(max_piston_sphere_overlap, piston_overlap)
        overlap_max = max(overlap_floor, overlap_ceiling, overlap_sides)
        if step == 0:
            initial_overlap = overlap_max
        max_overlap = max(max_overlap, overlap_max)
        if sphere is not None and floor_start <= sx <= floor_end:
            max_overlap_over_floor = max(max_overlap_over_floor, overlap_max)
            max_sphere_x_over_floor = max(max_sphere_x_over_floor, sx)

        piston_sphere_force = pair_force(contacts, "piston", "sphere")
        channel_force = 0.0
        for c in contacts:
            names = {c["a"], c["b"]}
            if "sphere" in names and "piston" not in names:
                channel_force += c["force"]
            min_reported_distance = min(min_reported_distance, c["distance"])
        peak_piston_sphere_force = max(peak_piston_sphere_force, piston_sphere_force)
        peak_sphere_channel_force = max(peak_sphere_channel_force, channel_force)
        peak_applied_force = max(peak_applied_force, abs(applied))

        if not all(math.isfinite(v) for v in (px, pv, sx or 0.0, sy or 0.0)):
            unstable = True
        if step % max(1, round(0.001 / timestep)) == 0 or step == steps:
            samples.append({
                "timeS": t,
                "pistonXMm": px / MM,
                "pistonVelocityMmS": pv / MM,
                "appliedForceN": applied / FORCE_UNITS_PER_N,
                "sphereXMm": None if sx is None else sx / MM,
                "sphereYMm": None if sy is None else sy / MM,
                "overlapUm": overlap_max * UM_PER_LENGTH_UNIT,
                "pistonSphereOverlapUm": piston_overlap * UM_PER_LENGTH_UNIT,
                "pistonSphereForceN": piston_sphere_force / FORCE_UNITS_PER_N,
                "sphereChannelForceN": channel_force / FORCE_UNITS_PER_N,
                "contacts": len(contacts),
            })
        if unstable:
            break
    runtime = time.perf_counter() - started

    end = samples[-1]
    hold = [s for s in samples if s["timeS"] >= end["timeS"] - HOLD_S]
    hold_displacement = max(abs(s["pistonXMm"] - end["pistonXMm"]) for s in hold) * MM
    stopped = hold_displacement <= STOP_DISPLACEMENT_M and abs(end["pistonVelocityMmS"]) < 1e-4 * LENGTH_UNITS_PER_M
    hold_applied = sum(s["appliedForceN"] for s in hold) / len(hold)
    hold_piston_force = sum(s["pistonSphereForceN"] for s in hold) / len(hold)
    hold_channel_force = sum(s["sphereChannelForceN"] for s in hold) / len(hold)
    hold_overlap = max(max(s["overlapUm"], s["pistonSphereOverlapUm"]) for s in hold)

    sphere_final_x = end["sphereXMm"]
    passed_narrow = sphere_final_x is not None and sphere_final_x * MM > CHANNEL_LENGTH
    passed_section = math.isfinite(max_sphere_x_over_floor) and max_sphere_x_over_floor > CHANNEL_LENGTH + SPHERE_RADIUS

    if not include_sphere:
        outcome = "actuator moved freely" if end["pistonXMm"] * MM > CHANNEL_LENGTH and abs(end["pistonVelocityMmS"] * MM - TARGET_SPEED_M_S) < 0.05 * TARGET_SPEED_M_S else "actuator did not move freely"
    elif unstable:
        outcome = "numerical instability"
    elif passed_narrow or max_overlap_over_floor > OVERLAP_LIMIT_M or max_piston_sphere_overlap > OVERLAP_LIMIT_M:
        outcome = "failed: sphere passed through or overlap exceeded 10 µm"
    elif stopped and hold_piston_force > 0:
        outcome = "sustained jam"
    else:
        outcome = "failed: no sustained jam"

    return {
        "includeSphere": include_sphere,
        "solver": solver_name,
        "solverMaxIterations": max_iterations,
        "timestepS": timestep,
        "actuatorForceLimitN": force_limit / FORCE_UNITS_PER_N,
        "outcome": outcome,
        "sphereMassKg": SPHERE_MASS if include_sphere else None,
        "pistonMassKg": PISTON_MASS,
        "initialOverlapUm": (initial_overlap or 0) * UM_PER_LENGTH_UNIT,
        "pistonStartMm": piston_start_x / MM,
        "pistonFinalMm": end["pistonXMm"],
        "pistonFinalVelocityMmS": end["pistonVelocityMmS"],
        "pistonDisplacementDuringFinalHalfSecondUm": hold_displacement * UM_PER_LENGTH_UNIT,
        "stoppedForFinalHalfSecond": stopped,
        "sphereFinalMm": None if sphere_final_x is None else {"x": sphere_final_x, "y": end["sphereYMm"]},
        "spherePassedBeyondNarrowEnd": passed_narrow,
        "spherePassedThroughMinimumGapSection": passed_section,
        "farthestSphereXWhileOverFloorMm": None if not math.isfinite(max_sphere_x_over_floor) else max_sphere_x_over_floor / MM,
        "maximumOverlapWhileOverFloorUm": max_overlap_over_floor * UM_PER_LENGTH_UNIT,
        "maximumPistonSphereOverlapUm": max_piston_sphere_overlap * UM_PER_LENGTH_UNIT,
        "maximumOverlapDuringFinalHalfSecondUm": hold_overlap,
        "peakAppliedActuatorForceN": peak_applied_force / FORCE_UNITS_PER_N,
        "meanAppliedActuatorForceDuringFinalHalfSecondN": hold_applied / FORCE_UNITS_PER_N,
        "peakPistonSphereForceN": peak_piston_sphere_force / FORCE_UNITS_PER_N,
        "peakSphereChannelForceN": peak_sphere_channel_force / FORCE_UNITS_PER_N,
        "meanPistonSphereForceDuringFinalHalfSecondN": hold_piston_force / FORCE_UNITS_PER_N,
        "meanSphereChannelForceDuringFinalHalfSecondN": hold_channel_force / FORCE_UNITS_PER_N,
        "minimumReportedContactDistanceUm": None if not math.isfinite(min_reported_distance) else min_reported_distance * UM_PER_LENGTH_UNIT,
        "unstable": unstable,
        "runtimeS": runtime,
        "samples": samples[::10],
    }


def build_anchor(system, position):
    anchor = chrono.ChBody()
    anchor.SetName("anchor")
    anchor.SetFixed(True)
    anchor.SetPos(chrono.ChVector3d(*position))
    anchor.EnableCollision(False)
    system.Add(anchor)
    return anchor


def run_force_balance(test, load, solver_name, max_iterations, timestep):
    system = make_system(solver_name, max_iterations, 0.0)
    surface_mat = material(SURFACE_FRICTION, SURFACE_RESTITUTION)
    half = 1 * MM
    gap = 0.02 * MM
    ramp = 0.5
    duration = 2.0

    fixed_mask = {FAMILY_SPHERE} if test in ("B", "C") else {FAMILY_PISTON}
    fixed = add_box(system, surface_mat, (2 * half, 2 * half, 2 * half), (half, 0, 0),
                    family=FAMILY_CHANNEL, mask=fixed_mask, name="fixed")

    sphere = None
    pusher = None
    pusher_half_x = half if test == "A" else 0.5 * MM
    if test in ("B", "C"):
        sphere = add_sphere(system, (-(SPHERE_RADIUS + gap), 0, 0),
                            {FAMILY_CHANNEL, FAMILY_PISTON} if test == "C" else {FAMILY_CHANNEL})
        sphere.SetName("sphere")
    if test in ("A", "C"):
        face = -gap if test == "A" else -(2 * SPHERE_RADIUS + 2 * gap)
        pusher = add_box(system, surface_mat, (2 * pusher_half_x, 2 * half, 2 * half),
                         (face - pusher_half_x, 0, 0), fixed=False, mass=PISTON_MASS,
                         family=FAMILY_PISTON, mask={FAMILY_CHANNEL} if test == "A" else {FAMILY_SPHERE}, name="pusher")

    driven = sphere if test == "B" else pusher
    # Constrain motion to x, matching the Rapier force-balance setup.
    for body in (sphere, pusher):
        if body is None:
            continue
        lock = chrono.ChLinkLockPrismatic()
        lock.Initialize(body, build_anchor(system, (body.GetPos().x, body.GetPos().y, body.GetPos().z)),
                        chrono.ChFramed(body.GetPos(), chrono.Q_ROTATE_Z_TO_X))
        system.AddLink(lock)

    driven_start = driven.GetPos().x
    index = driven.AddAccumulator()
    reporter = ContactReporter()
    steps = round(duration / timestep)
    samples = []
    max_overlap = 0.0
    unstable = False
    started = time.perf_counter()
    for step in range(steps + 1):
        t = step * timestep
        applied = load * FORCE_UNITS_PER_N * min(1.0, t / ramp)
        contacts = []
        if step > 0:
            driven.EmptyAccumulator(index)
            driven.AccumulateForce(index, chrono.ChVector3d(applied, 0, 0), driven.GetPos(), False)
            system.DoStepDynamics(timestep)
            reporter.reset()
            system.GetContactContainer().ReportAllContacts(reporter)
            contacts = reporter.contacts

        dx = driven.GetPos().x
        overlap_fixed = 0.0
        overlap_pusher = 0.0
        sphere_x = None
        if test == "A":
            overlap_fixed = max(0.0, dx + pusher_half_x - fixed.GetPos().x + half)
        else:
            sphere_x = sphere.GetPos().x
            overlap_fixed = max(0.0, SPHERE_RADIUS - (fixed.GetPos().x - half - sphere_x))
            if test == "C":
                pusher_face = dx + pusher_half_x
                overlap_pusher = max(0.0, SPHERE_RADIUS - (sphere_x - pusher_face))
        max_overlap = max(max_overlap, overlap_fixed, overlap_pusher)
        force_fixed = 0.0
        force_pusher = 0.0
        for c in contacts:
            names = {c["a"], c["b"]}
            if "fixed" in names:
                force_fixed += c["force"]
            if names == {"pusher", "sphere"}:
                force_pusher += c["force"]
        if not math.isfinite(dx) or (sphere_x is not None and not math.isfinite(sphere_x)):
            unstable = True
        samples.append({
            "t": t,
            "applied": applied,
            "drivenX": dx,
            "velocity": driven.GetPosDt().x,
            "sphereX": sphere_x,
            "overlapFixed": overlap_fixed,
            "overlapPusher": overlap_pusher,
            "forceFixed": force_fixed,
            "forcePusher": force_pusher,
            "contacts": len(contacts),
        })
        if unstable:
            break
    runtime = time.perf_counter() - started

    end = samples[-1]
    eq = [s for s in samples if s["t"] >= duration - 0.5]
    avg = lambda key: sum(s[key] for s in eq) / len(eq)
    equilibrium_overlap = max(avg("overlapFixed"), avg("overlapPusher"))
    reaction = avg("forceFixed")
    reaction_pusher = avg("forcePusher")
    eq_motion = max(abs(s["drivenX"] - end["drivenX"]) for s in eq)
    # Rapier uses a displacement tolerance of 1e-6 m and a velocity tolerance of 1e-5 m/s.
    at_rest = eq_motion <= 1e-6 * LENGTH_UNITS_PER_M and abs(end["velocity"]) < 1e-5 * LENGTH_UNITS_PER_M
    if test == "A":
        passed_through = end["drivenX"] + pusher_half_x > 2 * half
    else:
        passed_through = (end["sphereX"] or -1) - SPHERE_RADIUS > 2 * half
    force_matches = abs(reaction / FORCE_UNITS_PER_N - load) <= 0.05 * load
    overlap_ok = equilibrium_overlap <= OVERLAP_LIMIT_M and max_overlap <= OVERLAP_LIMIT_M

    if unstable:
        outcome = "numerical instability"
    elif passed_through:
        outcome = "failed: body passed through the fixed cuboid"
    elif not at_rest:
        outcome = "failed: no equilibrium reached"
    elif not overlap_ok:
        outcome = "failed: overlap exceeded 10 µm"
    elif not force_matches:
        outcome = "failed: reaction force differs from applied load"
    else:
        outcome = "passed: equilibrium with overlap below 10 µm and reaction force matching the load"

    return {
        "test": test,
        "solver": solver_name,
        "solverMaxIterations": max_iterations,
        "timestepS": timestep,
        "appliedLoadN": load,
        "outcome": outcome,
        "passed": outcome.startswith("passed"),
        "equilibriumOverlapUm": equilibrium_overlap * UM_PER_LENGTH_UNIT,
        "maximumOverlapUm": max_overlap * UM_PER_LENGTH_UNIT,
        "reactionForceAtFixedCuboidN": reaction / FORCE_UNITS_PER_N,
        "reactionForceAsFractionOfLoad": reaction / FORCE_UNITS_PER_N / load,
        "forceBetweenPusherAndSphereN": reaction_pusher / FORCE_UNITS_PER_N if test == "C" else None,
        "drivenBodyDisplacementMm": (end["drivenX"] - driven_start) / MM,
        "drivenBodyFinalPositionMm": end["drivenX"] / MM,
        "sphereFinalPositionMm": None if end["sphereX"] is None else end["sphereX"] / MM,
        "atRestDuringFinalHalfSecond": at_rest,
        "drivenBodyMotionDuringFinalHalfSecondUm": eq_motion * UM_PER_LENGTH_UNIT,
        "drivenBodyFinalVelocityMmS": end["velocity"],
        "passedThroughFixedCuboid": passed_through,
        "unstable": unstable,
        "runtimeS": runtime,
        "samples": [
            {
                "timeS": round(s["t"], 4),
                "appliedForceN": s["applied"] / FORCE_UNITS_PER_N,
                "drivenXMm": s["drivenX"] / MM,
                "sphereXMm": None if s["sphereX"] is None else s["sphereX"] / MM,
                "overlapFixedUm": s["overlapFixed"] * UM_PER_LENGTH_UNIT,
                "overlapPusherUm": s["overlapPusher"] * UM_PER_LENGTH_UNIT,
                "forceAtFixedCuboidN": s["forceFixed"] / FORCE_UNITS_PER_N,
                "forcePusherToSphereN": s["forcePusher"] / FORCE_UNITS_PER_N,
                "contacts": s["contacts"],
            }
            for i, s in enumerate(samples) if i % max(1, round(0.01 / timestep)) == 0
        ],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--solver", default="ADMM")
    parser.add_argument("--iterations", type=int, default=50)
    parser.add_argument("--timestep", type=float, default=0.000125)
    parser.add_argument("--only", default="all", choices=["all", "jamming", "force"])
    parser.add_argument("--output", default=None)
    args = parser.parse_args()

    jamming = []
    force = []
    if args.only in ("all", "jamming"):
        jamming.append({"name": "Negative control, no sphere", **run_jamming(False, CONTROLLER_FORCE_UNITS, args.solver, args.iterations, args.timestep)})
        jamming.append({"name": "0.3 mm sphere, controller load", **run_jamming(True, CONTROLLER_FORCE_UNITS, args.solver, args.iterations, args.timestep)})
    if args.only in ("all", "force"):
        for test in ("A", "B", "C"):
            for load in (0.001, 0.01, 0.1, 1.18):
                force.append(run_force_balance(test, load, args.solver, args.iterations, args.timestep))

    report = {
        "engine": "Project Chrono / PyChrono 10.0.0",
        "formulation": "ChSystemNSC",
        "solver": args.solver,
        "solverMaxIterations": args.iterations,
        "timestepS": args.timestep,
        "lengthUnit": "millimetre",
        "collisionEnvelopeUm": ENVELOPE * UM_PER_LENGTH_UNIT,
        "collisionMarginUm": MARGIN * UM_PER_LENGTH_UNIT,
        "collisionMarginM": MARGIN,
        "sphereMassKg": SPHERE_MASS,
        "pistonMassKg": PISTON_MASS,
        "actuator": {
            "type": "External force on the piston, proportional to velocity error and clamped to the force limit",
            "targetSpeedMmS": TARGET_SPEED_M_S / MM,
            "forceLimitN": CONTROLLER_FORCE_N,
            "gainNsPerM": GAIN,
        },
        "jamming": jamming,
        "forceBalance": force,
    }
    output = Path(args.output or f"results/nsc-{args.solver.lower()}-it{args.iterations}-dt{args.timestep * 1e6:g}us.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2))

    for r in jamming:
        print(" | ".join([
            r["name"], r["outcome"],
            f"piston {r['pistonStartMm']:.3f} -> {r['pistonFinalMm']:.3f} mm",
            f"sphere final {r['sphereFinalMm']}",
            f"channel overlap {r['maximumOverlapWhileOverFloorUm']:.3f} µm",
            f"piston-sphere overlap {r['maximumPistonSphereOverlapUm']:.3f} µm",
            f"stopped {r['stoppedForFinalHalfSecond']}",
            f"applied final {r['meanAppliedActuatorForceDuringFinalHalfSecondN']:.5f} N, peak {r['peakAppliedActuatorForceN']:.5f} N",
            f"piston-sphere force final {r['meanPistonSphereForceDuringFinalHalfSecondN']:.5f} N, peak {r['peakPistonSphereForceN']:.5f} N",
            f"channel force final {r['meanSphereChannelForceDuringFinalHalfSecondN']:.5f} N",
            f"unstable {r['unstable']}",
            f"runtime {r['runtimeS']:.2f} s",
        ]))
    for r in force:
        print(" | ".join([
            f"{r['test']} load {r['appliedLoadN']} N", r["outcome"],
            f"eq overlap {r['equilibriumOverlapUm']:.3f} µm",
            f"max overlap {r['maximumOverlapUm']:.3f} µm",
            f"reaction {r['reactionForceAtFixedCuboidN']:.6f} N ({100 * r['reactionForceAsFractionOfLoad']:.1f}%)",
            f"pusher-sphere {r['forceBetweenPusherAndSphereN']}",
            f"driven final {r['drivenBodyFinalPositionMm']:.5f} mm",
            f"sphere final {r['sphereFinalPositionMm']}",
            f"runtime {r['runtimeS']:.2f} s",
        ]))
    print(f"wrote {output}")


if __name__ == "__main__":
    main()
