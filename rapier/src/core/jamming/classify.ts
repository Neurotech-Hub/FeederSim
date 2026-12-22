import type { Vec3 } from "../types";
import type { EquilibriumResult } from "./contact";
import type { EscapeResult } from "./escape";
import type { SurfaceContact } from "./geometry";

export type JamClassification =
  | "Free"
  | "Displaceable debris"
  | "Frictional binding"
  | "Geometric obstruction"
  | "Unresolved";

export interface ClassificationInput {
  candidate: boolean;
  /** Whether the proposed actuator increment causes interference if the particle stays in place. */
  interference: boolean;
  penetrationM: number;
  penetrationLimitM: number;
  escape: EscapeResult | null;
  equilibrium: EquilibriumResult | null;
  availableTorqueNm: number;
  contacts: SurfaceContact[];
}

export interface ClassificationResult {
  classification: JamClassification;
  behavior: string;
  resistanceTorqueNm: number;
  resistanceBoundsNm: [number, number];
  uncertain: boolean;
}

export function classifyCondition(input: ClassificationInput): ClassificationResult {
  const equilibrium = input.equilibrium;
  const resistance = equilibrium?.feasible ? Math.max(0, equilibrium.resistanceTorqueNm) : 0;
  const bounds: [number, number] = equilibrium?.feasible
    ? [Math.max(0, equilibrium.resistanceBoundsNm[0]), Math.max(0, equilibrium.resistanceBoundsNm[1])]
    : [0, 0];
  const uncertain = Boolean(equilibrium?.underdetermined);

  if (!input.candidate || (!input.interference && input.penetrationM <= input.penetrationLimitM)) {
    return {
      classification: "Free",
      behavior: "Continue normal Rapier simulation.",
      resistanceTorqueNm: 0,
      resistanceBoundsNm: [0, 0],
      uncertain: false,
    };
  }

  if (!input.escape || input.escape.outcome === "unresolved") {
    return {
      classification: "Unresolved",
      behavior: "Flag for diagnostic review.",
      resistanceTorqueNm: resistance,
      resistanceBoundsNm: bounds,
      uncertain: true,
    };
  }

  if (input.escape.outcome === "geometrically-blocked") {
    return {
      classification: "Geometric obstruction",
      behavior: "Prevent further interfering rotation.",
      resistanceTorqueNm: resistance,
      resistanceBoundsNm: bounds,
      uncertain,
    };
  }

  if (equilibrium && equilibrium.feasible && bounds[0] > 1e-9 && input.contacts.some((contact) => contact.friction > 0)) {
    const frictionContacts = input.contacts.filter((contact) => contact.friction > 0);
    if (frictionContacts.length >= 2 && bounds[0] > input.availableTorqueNm) {
      return {
        classification: "Frictional binding",
        behavior: "Increase motor resistance. The estimated resistance exceeds the available motor torque.",
        resistanceTorqueNm: resistance,
        resistanceBoundsNm: bounds,
        uncertain,
      };
    }
    if (frictionContacts.length >= 2) {
      return {
        classification: "Frictional binding",
        behavior: "Increase motor resistance.",
        resistanceTorqueNm: resistance,
        resistanceBoundsNm: bounds,
        uncertain,
      };
    }
  }

  return {
    classification: "Displaceable debris",
    behavior: "Allow physically feasible movement.",
    resistanceTorqueNm: resistance,
    resistanceBoundsNm: bounds,
    uncertain,
  };
}

export function escapeDirections(escape: EscapeResult | null): Vec3[] {
  return escape?.directions ?? [];
}
