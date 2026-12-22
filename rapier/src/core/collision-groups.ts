/**
 * Collision groups for the dispenser.
 *
 * Rapier stores membership in the upper 16 bits and the filter in the lower 16 bits.
 * Two colliders interact only when each one's membership overlaps the other's filter.
 *
 * The drum and the hopper, including the axial closure disks, are excluded from
 * direct collision with each other. Pellets and debris remain able to collide with
 * the drum, the hopper, the closure disks, the validation blocker, and each other.
 * The blocker remains able to collide with the drum.
 */
const DRUM = 0x0001;
const PARTICLE = 0x0002;
const HOPPER = 0x0004;
const BLOCKER = 0x0008;

function groups(membership: number, filter: number): number {
  return (((membership & 0xffff) << 16) | (filter & 0xffff)) >>> 0;
}

export const collisionGroups = {
  drum: groups(DRUM, PARTICLE | BLOCKER),
  hopper: groups(HOPPER, PARTICLE),
  particle: groups(PARTICLE, DRUM | PARTICLE | HOPPER | BLOCKER),
  blocker: groups(BLOCKER, DRUM | PARTICLE),
};

export function collisionGroupsInteract(a: number, b: number): boolean {
  const membershipA = (a >>> 16) & 0xffff;
  const filterA = a & 0xffff;
  const membershipB = (b >>> 16) & 0xffff;
  const filterB = b & 0xffff;
  return (membershipA & filterB) !== 0 && (membershipB & filterA) !== 0;
}
