import { strFromU8, strToU8, unzipSync, zipSync } from "fflate";
import { mergeParams } from "./params";
import type { SimulationParams } from "./types";

export interface ProjectBundle {
  format: "fed4-rapier-project";
  version: 1;
  created: string;
  params: SimulationParams;
  geometry: {
    rotorFile: string;
    hopperFile: string;
    rotorColliderFile?: string;
    cadUnits: SimulationParams["cadUnits"];
  };
  rotor: Uint8Array;
  hopper: Uint8Array;
  rotorCollider?: Uint8Array;
  settledState?: unknown;
  results?: unknown;
  replay?: unknown;
}

export function encodeBundle(bundle: Omit<ProjectBundle, "format" | "version" | "created"> & { created?: string }): Uint8Array {
  const manifest = {
    format: "fed4-rapier-project",
    version: 1,
    created: bundle.created ?? new Date().toISOString(),
    params: bundle.params,
    seed: bundle.params.seed,
    geometry: {
      rotorFile: "geometry/rotor.stl",
      hopperFile: "geometry/hopper.stl",
      rotorColliderFile: bundle.rotorCollider ? "geometry/rotor-collider.stl" : undefined,
      cadUnits: bundle.params.cadUnits,
      rotorColliderMode: bundle.params.rotorCollider,
    },
    includes: {
      settledState: Boolean(bundle.settledState),
      results: Boolean(bundle.results),
      replay: Boolean(bundle.replay),
    },
  };
  const files: Record<string, Uint8Array> = {
    "project.json": strToU8(JSON.stringify(manifest, null, 2)),
    "geometry/rotor.stl": bundle.rotor,
    "geometry/hopper.stl": bundle.hopper,
  };
  if (bundle.rotorCollider) files["geometry/rotor-collider.stl"] = bundle.rotorCollider;
  if (bundle.settledState) files["settled-state.json"] = strToU8(JSON.stringify(bundle.settledState));
  if (bundle.results) files["results/results.json"] = strToU8(JSON.stringify(bundle.results, null, 2));
  if (bundle.replay) files["results/replay.json"] = strToU8(JSON.stringify(bundle.replay));
  return zipSync(files, { level: 6 });
}

export function decodeBundle(data: Uint8Array): ProjectBundle {
  const files = unzipSync(data);
  const manifestFile = files["project.json"];
  if (!manifestFile) throw new Error("The bundle has no project.json.");
  const manifest = JSON.parse(strFromU8(manifestFile));
  if (manifest.format !== "fed4-rapier-project") throw new Error("This file is not a FED4 Rapier project bundle.");
  const rotor = files[manifest.geometry?.rotorFile ?? "geometry/rotor.stl"];
  const hopper = files[manifest.geometry?.hopperFile ?? "geometry/hopper.stl"];
  if (!rotor || !hopper) throw new Error("The bundle is missing the rotor or hopper STL.");
  const readJson = (name: string) => (files[name] ? JSON.parse(strFromU8(files[name])) : undefined);
  return {
    format: "fed4-rapier-project",
    version: 1,
    created: manifest.created,
    params: mergeParams(manifest.params),
    geometry: manifest.geometry,
    rotor,
    hopper,
    rotorCollider: manifest.geometry?.rotorColliderFile ? files[manifest.geometry.rotorColliderFile] : undefined,
    settledState: readJson("settled-state.json"),
    results: readJson("results/results.json"),
    replay: readJson("results/replay.json"),
  };
}

export function replayToJson(replay: { timeS: number; rotorRotation: number[]; particles: Float32Array }[]) {
  return {
    format: "fed4-rapier-replay",
    frames: replay.map((frame) => ({
      t: frame.timeS,
      rotor: frame.rotorRotation,
      particles: Array.from(frame.particles, (v) => Number(v.toPrecision(7))),
    })),
  };
}
