import type { SimulationParams } from "./types";

/**
 * Defaults use the dispenser geometry, pellet dimensions, and contact settings chosen for this project.
 * Contact coefficients and the motor torque limit are provisional.
 */
export const defaultParams: SimulationParams = {
  cadUnits: "mm",
  unitsConfirmed: true,
  rotorAxis: [0, 0, 1],
  rotorPivotMm: [0, 0, 0],
  gravityDirection: [-1, 0, 0],
  gravity: 9.81,

  pelletCount: 50,
  pelletMassKg: 0.00002,
  pelletDiameterMm: 3.5,
  pelletHeightMm: 2.5,
  pelletFilletMm: 1.0,
  pelletSizeVariation: 0.05,
  pelletShape: "filleted-cylinder",
  pelletRingCount: 12,
  pelletCollider: "spheres-8",

  debrisCount: 100,
  debrisMinMm: 0.2,
  debrisMaxMm: 1.5,
  debrisShape: "irregular",

  frictionPelletPellet: 0.6,
  frictionPelletRotor: 0.5,
  frictionPelletHousing: 0.5,
  frictionDebris: 0.6,
  restitutionPelletPellet: 0.3,
  restitutionPelletPla: 0.3,
  restitutionPelletRotor: 0.3,
  restitutionPelletHopper: 0.3,
  drumMaterial: "pla",
  hopperMaterial: "pla",
  restitutionDebris: 0.2,
  linearDamping: 0,
  angularDamping: 0.05,

  motorSpeedRpm: 15,
  indexAngleDeg: 180,
  rotationDirection: 1,
  // Provisional. 34.3 mN·m is a commonly published 28BYJ-48 holding torque at 5 V.
  // It is not a measured running torque for this dispenser.
  torqueLimitNm: 0.0343,
  pauseBetweenIndexesS: 0,
  controllerKp: 0.02,
  controllerKd: 0.0008,
  stallAngleLagDeg: 15,
  stallDurationS: 0.25,
  indexes: 8,

  timestepS: 1 / 2000,
  solverIterations: 8,
  internalPgsIterations: 2,
  // Rapier 0.21 limits linear speed to 400 times the length unit. A length unit of 0.01 m
  // allows 4 m/s, above the speeds reached by falling pellets. Tolerances are scaled below.
  lengthUnitM: 0.01,
  normalizedAllowedLinearError: 0.001,
  contactNaturalFrequency: 8000,
  hopperConfiguration: "provisional",
  ccd: true,
  seed: 1,

  settleTimeS: 0.5,
  settleUntilRest: false,
  rotorCollider: "trimesh",
  closeAxialEnds: true,
  rotorDensity: 1240,
  replaySampleHz: 30,
  recordReplay: false,
  hybridJamming: false,
  heuristicDebrisResistance: false,
  heuristicConfinementUm: 25,
  heuristicForceN: 0.1,
  resistanceThresholdMicroNm: 100,
  contactLoadSampleHz: 1000,
  forceCrossCheck: false,
  torqueSampleHz: 500,
  contactLoadThresholdN: 0.02,
  outlets: [
    { name: "reward_outlet", role: "reward", planeXmm: -10, yRangeMm: [-4, 4], zRangeMm: [-4, 4] },
    { name: "lower_slot", role: "debris", planeXmm: -10, yRangeMm: [-4, 4], zRangeMm: [-23, -7] },
    { name: "upper_slot", role: "debris", planeXmm: -10, yRangeMm: [-4, 4], zRangeMm: [7, 23] },
  ],
};

/**
 * Contact coefficients embedded for each drum or hopper material.
 * Friction and restitution are effective pellet contact-pair coefficients,
 * after Rapier's averaging operation. Contact coefficients are provisional.
 * Densities are published solid-material values: NatureWorks Ingeo 3D850 for
 * PLA and Ensinger TECAFORM AH natural for POM-C.
 */
export const materialPresets = {
  pla: {
    label: "PLA, 3D printed",
    available: true,
    status: "Provisional pellet-contact coefficients. Density is a published solid-resin value.",
    densityKgM3: 1240,
    frictionPellet: 0.5,
    restitutionPellet: 0.3,
  },
  "pom-c": {
    label: "POM-C",
    available: true,
    status: "Provisional pellet-contact coefficients. Density is a published solid-material value.",
    densityKgM3: 1410,
    frictionPellet: 0.4,
    restitutionPellet: 0.3,
  },
} as const;

export type MaterialId = keyof typeof materialPresets;

export function mergeParams(partial?: Partial<SimulationParams> | null): SimulationParams {
  const merged: SimulationParams = { ...defaultParams, ...(partial ?? {}) };
  // STL files are always in millimetres.
  merged.cadUnits = "mm";
  merged.unitsConfirmed = true;
  if (partial && partial.restitutionPelletPla !== undefined) {
    if (partial.restitutionPelletRotor === undefined) merged.restitutionPelletRotor = partial.restitutionPelletPla;
    if (partial.restitutionPelletHopper === undefined) merged.restitutionPelletHopper = partial.restitutionPelletPla;
  }
  merged.outlets = (partial?.outlets ?? defaultParams.outlets).map((o) => ({
    ...o,
    yRangeMm: [...o.yRangeMm] as [number, number],
    zRangeMm: [...o.zRangeMm] as [number, number],
    ...(o.xRangeMm ? { xRangeMm: [...o.xRangeMm] as [number, number] } : {}),
  }));
  if (merged.placementRegionMm) {
    merged.placementRegionMm = {
      normal: {
        minMm: [...merged.placementRegionMm.normal.minMm] as [number, number, number],
        maxMm: [...merged.placementRegionMm.normal.maxMm] as [number, number, number],
      },
      wide: {
        minMm: [...merged.placementRegionMm.wide.minMm] as [number, number, number],
        maxMm: [...merged.placementRegionMm.wide.maxMm] as [number, number, number],
      },
    };
  }
  merged.rotorAxis = [...merged.rotorAxis] as [number, number, number];
  merged.rotorPivotMm = [...merged.rotorPivotMm] as [number, number, number];
  merged.gravityDirection = [...merged.gravityDirection] as [number, number, number];
  return merged;
}

export const benchmarkCases = {
  clean: {
    label: "Clean, lightly loaded test: 20 intact pellets, 10 reward cycles",
    params: { pelletCount: 20, debrisCount: 0, indexes: 10 },
  },
  loaded: {
    label: "Representative loaded test: 200 intact pellets plus 100 fragments, 10 reward cycles",
    params: { pelletCount: 200, debrisCount: 100, indexes: 10 },
  },
  baseline: {
    label: "Baseline: 15 intact pellets, 4 indexes of 180 degrees",
    params: { pelletCount: 15, debrisCount: 0, indexes: 4, seed: 1, settleTimeS: 1.5 },
  },
  debrisRotation: {
    label: "Debris rotation: 15 pellets and 15 fragments, 60 degree rotation",
    params: { pelletCount: 15, debrisCount: 15, indexes: 1, indexAngleDeg: 60, seed: 1, settleTimeS: 0.6 },
  },
} as const;
