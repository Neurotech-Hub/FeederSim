import { cross, dot, quatConjugate, quatFromAxisAngle, quatMul, rotateByQuat } from "../math";
import type { Quat, Vec3 } from "../types";
import {
  particleClearance,
  particlePairClearance,
  particleSurfaceContacts,
  withPose,
  worldSpheres,
  type ParticleGeometry,
  type SurfaceGeometry,
} from "./geometry";

const LIMIT_M = 10e-6;
const ADMISSIBLE_M = LIMIT_M - 1e-9;
const CONTACT_MARGIN_M = 5e-6;

export interface LocalContactPose {
  position: Vec3;
  rotation: Quat;
}

export interface LocalContactBody {
  pose: LocalContactPose;
  linvel: Vec3;
  angvel: Vec3;
  massKg: number;
  principalInertia: Vec3;
  inertiaFrame: Quat;
}

export interface LocalContactDrum {
  axis: Vec3;
  pivot: Vec3;
  previousAngle: number;
  proposedAngle: number;
  omega: Vec3;
  inertiaAxis: number;
}

export interface LocalContactResult {
  pose: LocalContactPose;
  linvel: Vec3;
  angvel: Vec3;
  drumOmega: Vec3;
  drumAngle: number;
  penetrationM: number;
  admissible: boolean;
  contactCount: number;
  drumImpulseNs: Vec3;
  /** Angular impulse applied to the drum, in N·m·s. */
  drumReactionImpulseNms: number;
  /** Reaction torque over the contact step, in N·m. */
  drumReactionTorqueNm: number;
  usedEscapeOrientation: false;
}

interface Contact {
  point: Vec3;
  normal: Vec3;
  clearance: number;
  friction: number;
  surfaceVelocity: Vec3;
  drum: boolean;
}

function add(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

function scale(a: Vec3, s: number): Vec3 {
  return [a[0] * s, a[1] * s, a[2] * s];
}

function normalizeQuat(q: Quat): Quat {
  const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

function integrateRotation(rotation: Quat, omega: Vec3, dt: number): Quat {
  const speed = Math.hypot(omega[0], omega[1], omega[2]);
  if (speed < 1e-12) return rotation;
  return normalizeQuat(quatMul(quatFromAxisAngle(omega, speed * dt), rotation));
}

function inverseInertia(body: LocalContactBody, torque: Vec3): Vec3 {
  const principal = normalizeQuat(quatMul(body.pose.rotation, body.inertiaFrame));
  const local = rotateByQuat(quatConjugate(principal), torque);
  const spun: Vec3 = [
    local[0] / Math.max(body.principalInertia[0], 1e-30),
    local[1] / Math.max(body.principalInertia[1], 1e-30),
    local[2] / Math.max(body.principalInertia[2], 1e-30),
  ];
  return rotateByQuat(principal, spun);
}

function pointVelocity(linvel: Vec3, angvel: Vec3, point: Vec3, origin: Vec3): Vec3 {
  return add(linvel, cross(angvel, [point[0] - origin[0], point[1] - origin[1], point[2] - origin[2]]));
}

function tangentBasis(n: Vec3): [Vec3, Vec3] {
  const helper: Vec3 = Math.abs(n[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
  const t1 = cross(n, helper);
  const length = Math.hypot(t1[0], t1[1], t1[2]) || 1;
  const a: Vec3 = [t1[0] / length, t1[1] / length, t1[2] / length];
  return [a, cross(n, a)];
}

function collectContacts(
  particle: ParticleGeometry,
  surfaces: SurfaceGeometry[],
  drum: LocalContactDrum,
  neighbors: ParticleGeometry[],
  drumFriction: number,
  hopperFriction: number,
  neighborFriction: number,
): Contact[] {
  const contacts: Contact[] = [];
  for (const surface of surfaces) {
    for (const contact of particleSurfaceContacts(particle, surface, CONTACT_MARGIN_M).contacts) {
      if (contact.clearance > CONTACT_MARGIN_M) continue;
      const drumContact = surface.role === "drum";
      contacts.push({
        point: contact.point,
        normal: contact.normal,
        clearance: contact.clearance,
        friction: drumContact ? drumFriction : hopperFriction,
        surfaceVelocity: drumContact
          ? cross(drum.omega, [contact.point[0] - drum.pivot[0], contact.point[1] - drum.pivot[1], contact.point[2] - drum.pivot[2]])
          : [0, 0, 0],
        drum: drumContact,
      });
    }
  }
  const spheres = worldSpheres(particle);
  for (const neighbor of neighbors) {
    for (const sphere of spheres) {
      for (const other of worldSpheres(neighbor)) {
        const delta: Vec3 = [sphere.center[0] - other.center[0], sphere.center[1] - other.center[1], sphere.center[2] - other.center[2]];
        const distance = Math.hypot(delta[0], delta[1], delta[2]);
        const clearance = distance - sphere.radius - other.radius;
        if (clearance > CONTACT_MARGIN_M || distance < 1e-12) continue;
        const normal: Vec3 = [delta[0] / distance, delta[1] / distance, delta[2] / distance];
        contacts.push({
          point: [sphere.center[0] - normal[0] * sphere.radius, sphere.center[1] - normal[1] * sphere.radius, sphere.center[2] - normal[2] * sphere.radius],
          normal,
          clearance,
          friction: neighborFriction,
          surfaceVelocity: [0, 0, 0],
          drum: false,
        });
      }
    }
  }
  return contacts;
}

function effectiveMass(body: LocalContactBody, drum: LocalContactDrum, contact: Contact, direction: Vec3): number {
  const r: Vec3 = [contact.point[0] - body.pose.position[0], contact.point[1] - body.pose.position[1], contact.point[2] - body.pose.position[2]];
  const angular = inverseInertia(body, cross(r, direction));
  let mass = 1 / body.massKg + dot(direction, cross(angular, r));
  if (contact.drum && drum.inertiaAxis > 0) {
    const axial = dot(cross([contact.point[0] - drum.pivot[0], contact.point[1] - drum.pivot[1], contact.point[2] - drum.pivot[2]], direction), drum.axis);
    mass += (axial * axial) / drum.inertiaAxis;
  }
  return Math.max(mass, 1e-12);
}

function applyImpulse(
  body: LocalContactBody,
  drum: LocalContactDrum,
  contact: Contact,
  impulse: Vec3,
  drumImpulse: Vec3,
) {
  body.linvel = add(body.linvel, scale(impulse, 1 / body.massKg));
  const r: Vec3 = [contact.point[0] - body.pose.position[0], contact.point[1] - body.pose.position[1], contact.point[2] - body.pose.position[2]];
  body.angvel = add(body.angvel, inverseInertia(body, cross(r, impulse)));
  if (!contact.drum || drum.inertiaAxis <= 0) return;
  drumImpulse[0] -= impulse[0];
  drumImpulse[1] -= impulse[1];
  drumImpulse[2] -= impulse[2];
  const torque = cross(
    [contact.point[0] - drum.pivot[0], contact.point[1] - drum.pivot[1], contact.point[2] - drum.pivot[2]],
    scale(impulse, -1),
  );
  drum.omega = add(drum.omega, scale(drum.axis, dot(torque, drum.axis) / drum.inertiaAxis));
}

function solveVelocities(body: LocalContactBody, drum: LocalContactDrum, contacts: Contact[], dt: number, drumImpulse: Vec3) {
  const accumulated = contacts.map(() => ({ normal: 0, tangent: [0, 0] as [number, number] }));
  for (let iteration = 0; iteration < 16; iteration++) {
    contacts.forEach((contact, index) => {
      const relative = add(pointVelocity(body.linvel, body.angvel, contact.point, body.pose.position), scale(contact.surfaceVelocity, -1));
      // Penetration already within the limit is not pushed out. Only further approach is removed.
      const bias = contact.clearance < -ADMISSIBLE_M ? (contact.clearance + ADMISSIBLE_M) / dt : 0;
      const closing = dot(relative, contact.normal) + bias;
      const mass = effectiveMass(body, drum, contact, contact.normal);
      const nextNormal = Math.max(0, accumulated[index].normal - closing / mass);
      const deltaNormal = nextNormal - accumulated[index].normal;
      accumulated[index].normal = nextNormal;
      if (deltaNormal !== 0) applyImpulse(body, drum, contact, scale(contact.normal, deltaNormal), drumImpulse);

      const [t1, t2] = tangentBasis(contact.normal);
      const after = add(pointVelocity(body.linvel, body.angvel, contact.point, body.pose.position), scale(contact.surfaceVelocity, -1));
      const limit = contact.friction * accumulated[index].normal;
      for (const [axis, slot] of [[t1, 0], [t2, 1]] as [Vec3, 0 | 1][]) {
        const slip = dot(after, axis);
        const tangentMass = effectiveMass(body, drum, contact, axis);
        const next = Math.max(-limit, Math.min(limit, accumulated[index].tangent[slot] - slip / tangentMass));
        const delta = next - accumulated[index].tangent[slot];
        accumulated[index].tangent[slot] = next;
        if (delta !== 0) applyImpulse(body, drum, contact, scale(axis, delta), drumImpulse);
      }
    });
  }
}

function projectPose(
  particle: ParticleGeometry,
  body: LocalContactBody,
  drum: LocalContactDrum,
  surfaces: SurfaceGeometry[],
  neighbors: ParticleGeometry[],
  drumFriction: number,
  hopperFriction: number,
  neighborFriction: number,
) {
  for (let iteration = 0; iteration < 32; iteration++) {
    const posed = withPose(particle, body.pose.position, body.pose.rotation);
    const surfaceClearance = particleClearance(posed, surfaces);
    const neighborClear = neighbors.every((neighbor) => particlePairClearance(posed, neighbor).clearance >= -ADMISSIBLE_M);
    if (surfaceClearance >= -ADMISSIBLE_M && neighborClear) return;
    const contacts = collectContacts(posed, surfaces, drum, neighbors, drumFriction, hopperFriction, neighborFriction).filter((contact) => contact.clearance < -ADMISSIBLE_M);
    if (contacts.length === 0) return;
    for (const contact of contacts) {
      const depth = -contact.clearance - ADMISSIBLE_M;
      const r: Vec3 = [contact.point[0] - body.pose.position[0], contact.point[1] - body.pose.position[1], contact.point[2] - body.pose.position[2]];
      const angular = inverseInertia(body, cross(r, contact.normal));
      const mass = Math.max(1 / body.massKg + dot(contact.normal, cross(angular, r)), 1e-12);
      const step = depth / mass;
      body.pose = {
        position: add(body.pose.position, scale(contact.normal, step / body.massKg)),
        rotation: integrateRotation(body.pose.rotation, inverseInertia(body, cross(r, scale(contact.normal, step))), 1),
      };
    }
  }
}

function clearanceOf(particle: ParticleGeometry, pose: LocalContactPose, surfaces: SurfaceGeometry[], neighbors: ParticleGeometry[]) {
  const posed = withPose(particle, pose.position, pose.rotation);
  let clearance = particleClearance(posed, surfaces);
  for (const neighbor of neighbors) clearance = Math.min(clearance, particlePairClearance(posed, neighbor).clearance);
  return clearance;
}

/**
 * Local six-degree-of-freedom contact solve for one debris fragment.
 * The pose comes from contact impulses, friction, and inertia. It is not steered
 * toward a previously discovered escape orientation.
 */
export function solveLocalRigidContact(
  particle: ParticleGeometry,
  body: LocalContactBody,
  drumInput: LocalContactDrum,
  surfaces: SurfaceGeometry[],
  neighbors: ParticleGeometry[],
  dt: number,
  gravity: Vec3,
  angularDamping: number,
  drumFriction: number,
  hopperFriction: number,
  neighborFriction: number,
): LocalContactResult {
  const drum: LocalContactDrum = {
    axis: [...drumInput.axis] as Vec3,
    pivot: [...drumInput.pivot] as Vec3,
    previousAngle: drumInput.previousAngle,
    proposedAngle: drumInput.proposedAngle,
    omega: [...drumInput.omega] as Vec3,
    inertiaAxis: drumInput.inertiaAxis,
  };
  const state: LocalContactBody = {
    pose: { position: [...body.pose.position] as Vec3, rotation: [...body.pose.rotation] as Quat },
    linvel: [...body.linvel] as Vec3,
    angvel: [...body.angvel] as Vec3,
    massKg: body.massKg,
    principalInertia: [...body.principalInertia] as Vec3,
    inertiaFrame: [...body.inertiaFrame] as Quat,
  };
  state.linvel = add(state.linvel, scale(gravity, dt));
  state.angvel = scale(state.angvel, 1 / (1 + Math.max(0, angularDamping) * dt));

  const stepOmega = (drum.proposedAngle - drum.previousAngle) / dt;
  drum.omega = scale(drum.axis, stepOmega);
  const drumImpulse: Vec3 = [0, 0, 0];
  let contacts = collectContacts(withPose(particle, state.pose.position, state.pose.rotation), surfaces, drum, neighbors, drumFriction, hopperFriction, neighborFriction);
  solveVelocities(state, drum, contacts, dt, drumImpulse);

  state.pose = {
    position: add(state.pose.position, scale(state.linvel, dt)),
    rotation: integrateRotation(state.pose.rotation, state.angvel, dt),
  };
  contacts = collectContacts(withPose(particle, state.pose.position, state.pose.rotation), surfaces, drum, neighbors, drumFriction, hopperFriction, neighborFriction);
  solveVelocities(state, drum, contacts, dt, drumImpulse);
  projectPose(particle, state, drum, surfaces, neighbors, drumFriction, hopperFriction, neighborFriction);

  const clearance = clearanceOf(particle, state.pose, surfaces, neighbors);
  const deltaOmega = dot(drum.omega, drum.axis) - stepOmega;
  return {
    pose: state.pose,
    linvel: state.linvel,
    angvel: state.angvel,
    drumOmega: drum.omega,
    drumAngle: drum.proposedAngle + deltaOmega * dt,
    penetrationM: Math.max(0, -clearance),
    admissible: clearance >= -ADMISSIBLE_M,
    contactCount: contacts.length,
    drumImpulseNs: drumImpulse,
    drumReactionImpulseNms: deltaOmega * drum.inertiaAxis,
    drumReactionTorqueNm: (deltaOmega * drum.inertiaAxis) / dt,
    usedEscapeOrientation: false,
  };
}
