import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { mergeParams, defaultParams, benchmarkCases, materialPresets } from "../core/params";
import { parseStl } from "../core/stl";
import type { SimulationParams } from "../core/types";
import "./style.css";
import packageJson from "../../package.json";

const appVersion = packageJson.version;

const worker = new Worker(new URL("../worker/physics.worker.ts", import.meta.url), { type: "module" });
let params: SimulationParams = mergeParams();
let particles: { id: number; kind: "pellet" | "debris"; spheres: number[]; hull: number[]; scale: number; sizeMm?: number }[] = [];
let pelletCadGeometry: THREE.BufferGeometry | null = null;
let pelletCadScale: [number, number, number] = [1, 1, 1];
let showParticleColliders = false;
let collectionTrayMesh: THREE.Mesh | null = null;
const collectionTrayMaterial = new THREE.MeshStandardMaterial({ color: 0x5a5a5a, roughness: 0.8, transparent: true, opacity: 0.45, depthWrite: false, side: THREE.DoubleSide, clippingPlanes: [] });
let latestTorque: any[] = [];
let latestStallEvents: { startS: number; actualAngleDeg: number }[] = [];
let debrisTotal = 0;
let debrisExits: { timeS: number; rotorAngleDeg: number }[] = [];

function debrisClearancePercent(timeS: number) {
  if (debrisTotal <= 0) return 0;
  let cleared = 0;
  for (const exit of debrisExits) if (exit.timeS <= timeS + 1e-12) cleared++;
  return (100 * cleared) / debrisTotal;
}
let batchRuns: any[] = [];
let importedResults: any = null;

const status = document.getElementById("status")!;
const left = document.getElementById("leftPanel")!;
const right = document.getElementById("runResults")!;
const viewTools = document.getElementById("viewTools")!;
const sceneHost = document.getElementById("scene")!;

function setStatus(text: string, tone: "neutral" | "success" | "warning" | "danger" = "neutral") {
  status.textContent = text;
  status.title = text;
  status.dataset.tone = tone;
}

// ---------- 3D view ----------
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.localClippingEnabled = true;
sceneHost.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x101010);
const camera = new THREE.PerspectiveCamera(40, 1, 0.001, 10);
const assemblyFitRadiusM = 0.048;
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
const groundGrid = new THREE.GridHelper(0.24, 24, 0x2a2a2a, 0x1a1a1a);
groundGrid.position.y = -0.048;
scene.add(groundGrid);

// Display rotation: the direction opposite gravity points upward on screen.
// For Crowned - Loose Fit, gravity is toward -X, so CAD +X points upward.
const display = new THREE.Group();
display.rotation.z = Math.PI / 2;
scene.add(display);

function orientDisplayToGravity() {
  const gravity = new THREE.Vector3(...params.gravityDirection);
  if (gravity.lengthSq() === 0) gravity.set(-1, 0, 0);
  const up = gravity.normalize().negate();
  display.quaternion.setFromUnitVectors(up, new THREE.Vector3(0, 1, 0));
}

scene.add(new THREE.HemisphereLight(0xe6e6e6, 0x1a1a1a, 1.15));
const key = new THREE.DirectionalLight(0xffffff, 1.85);
key.position.set(0.12, 0.22, 0.16);
scene.add(key);
const fill = new THREE.DirectionalLight(0xc8c4bc, 0.45);
fill.position.set(-0.12, 0.04, -0.18);
scene.add(fill);
const rim = new THREE.DirectionalLight(0xd4d0c8, 0.35);
rim.position.set(0.02, -0.08, 0.2);
scene.add(rim);

const clipPlane = new THREE.Plane(new THREE.Vector3(0, 0, -1), 0);
let clipping = false;
let hopperMesh: THREE.Mesh | null = null;
let rotorMesh: THREE.Mesh | null = null;
let rotorColliderGroup = new THREE.Group();
display.add(rotorColliderGroup);
const particleGroup = new THREE.Group();
display.add(particleGroup);
const loadGroup = new THREE.Group();
display.add(loadGroup);
const outletGroup = new THREE.Group();
display.add(outletGroup);
let particleMeshes: THREE.Object3D[] = [];
let displayedParticles: Float32Array | number[] | null = null;
let displayedRotor: number[] | null = null;
const sphereGeometry = new THREE.SphereGeometry(1, 12, 8);
const pelletMaterial = new THREE.MeshStandardMaterial({ color: 0xf5c64c, roughness: 0.48, metalness: 0.04, clippingPlanes: [] });
const debrisMaterial = new THREE.MeshStandardMaterial({ color: 0xba794c, roughness: 0.62, clippingPlanes: [] });
const hopperMaterial = new THREE.MeshStandardMaterial({ color: 0x9a9894, roughness: 0.42, metalness: 0.02, transparent: true, opacity: 0.32, depthWrite: false, side: THREE.DoubleSide, clippingPlanes: [] });
const rotorMaterial = new THREE.MeshStandardMaterial({ color: 0x7899b9, roughness: 0.38, metalness: 0.18, side: THREE.DoubleSide, clippingPlanes: [] });
const colliderMaterial = new THREE.MeshBasicMaterial({ color: 0x4bd7a0, wireframe: true, transparent: true, opacity: 0.45, clippingPlanes: [] });
const hopperEdgeMaterial = new THREE.LineBasicMaterial({ color: 0xc4c4c4, transparent: true, opacity: 0.38, clippingPlanes: [] });
const rotorEdgeMaterial = new THREE.LineBasicMaterial({ color: 0xd8d8d8, transparent: true, opacity: 0.42, clippingPlanes: [] });
let hopperOpacity = 0.32;

function applyClipping() {
  const planes = clipping ? [clipPlane] : [];
  for (const material of [pelletMaterial, debrisMaterial, hopperMaterial, rotorMaterial, colliderMaterial, collectionTrayMaterial, hopperEdgeMaterial, rotorEdgeMaterial]) {
    material.clippingPlanes = planes;
    material.needsUpdate = true;
  }
}

function meshFrom(vertices: Float32Array | number[], indices: Uint32Array | number[], material: THREE.Material) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(vertices), 3));
  geometry.setIndex(new THREE.BufferAttribute(new Uint32Array(indices), 1));
  geometry.computeVertexNormals();
  return new THREE.Mesh(geometry, material);
}

function attachEdges(mesh: THREE.Mesh, material: THREE.LineBasicMaterial) {
  const existing = mesh.getObjectByName("cad-edges");
  if (existing) mesh.remove(existing);
  const edges = new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry, 28), material);
  edges.name = "cad-edges";
  mesh.add(edges);
}

function applyHopperOpacity(value: number) {
  hopperOpacity = Math.min(0.9, Math.max(0.08, value));
  hopperMaterial.opacity = hopperOpacity;
  hopperMaterial.needsUpdate = true;
}

function drumWorldCenter() {
  display.updateMatrixWorld(true);
  return display.localToWorld(new THREE.Vector3(
    params.rotorPivotMm[0] / 1000,
    params.rotorPivotMm[1] / 1000,
    params.rotorPivotMm[2] / 1000,
  ));
}

function resetCamera() {
  setCameraPreset("iso");
}

function setChecked(id: string, checked: boolean) {
  const input = document.getElementById(id) as HTMLInputElement | null;
  if (input) input.checked = checked;
}

function resetViewer() {
  setChecked("showHopper", true);
  setChecked("showRotor", true);
  setChecked("showColliders", false);
  setChecked("showOutlets", true);
  setChecked("showLoads", true);
  setChecked("clip", false);
  const heatSource = document.getElementById("heatSource") as HTMLSelectElement | null;
  const heatThreshold = document.getElementById("heatThreshold") as HTMLInputElement | null;
  if (heatSource) heatSource.value = "both";
  if (heatThreshold) heatThreshold.value = "0";
  const heatThresholdValue = document.getElementById("heatThresholdValue");
  if (heatThresholdValue) heatThresholdValue.textContent = "0%";
  const clipZ = document.getElementById("clipZ") as HTMLInputElement | null;
  if (clipZ) clipZ.value = "0";
  const opacity = document.getElementById("hopperOpacity") as HTMLInputElement | null;
  if (opacity) opacity.value = "32";
  const opacityLabel = document.getElementById("hopperOpacityValue");
  if (opacityLabel) opacityLabel.textContent = "32%";

  if (hopperMesh) {
    hopperMesh.visible = true;
    (hopperMesh.material as THREE.MeshStandardMaterial).wireframe = false;
  }
  if (rotorMesh) rotorMesh.visible = true;
  rotorColliderGroup.visible = false;
  outletGroup.visible = true;
  if (showParticleColliders) {
    showParticleColliders = false;
    buildParticles();
  }
  clipping = false;
  clipPlane.constant = 0;
  applyClipping();
  const clipRow = document.getElementById("clipZ")?.closest("label");
  if (clipRow) clipRow.hidden = true;
  applyHopperOpacity(0.32);
  drawFrictionHeatmap();
  resetCamera();
}

function setCameraPreset(preset: "front" | "side" | "top" | "iso") {
  const target = drumWorldCenter();
  const offset = preset === "front" ? new THREE.Vector3(0.133, 0.018, 0)
    : preset === "side" ? new THREE.Vector3(0, 0.02, 0.145)
    : preset === "top" ? new THREE.Vector3(0, 0.16, 0.001)
    : new THREE.Vector3(0.078, 0.07, 0.11);
  camera.position.copy(target).add(offset);
  controls.target.copy(target);
  controls.update();
  resize();
}
resetCamera();

function buildParticles() {
  particleGroup.clear();
  particleMeshes = [];
  for (const particle of particles) {
    const group = new THREE.Group();
    const material = particle.kind === "pellet" ? pelletMaterial : debrisMaterial;
    const useCad = particle.kind === "pellet" && params.pelletShape !== "sphere" && pelletCadGeometry && !showParticleColliders;
    if (useCad && pelletCadGeometry) {
      const mesh = new THREE.Mesh(pelletCadGeometry, material);
      const scale = particle.scale ?? 1;
      mesh.scale.set(pelletCadScale[0] * scale, pelletCadScale[1] * scale, pelletCadScale[2] * scale);
      group.add(mesh);
    } else {
      for (let i = 0; i < particle.spheres.length; i += 4) {
        const sphere = new THREE.Mesh(sphereGeometry, material);
        sphere.position.set(particle.spheres[i], particle.spheres[i + 1], particle.spheres[i + 2]);
        sphere.scale.setScalar(particle.spheres[i + 3]);
        group.add(sphere);
      }
    }
    particleGroup.add(group);
    particleMeshes.push(group);
  }
  if (displayedParticles && displayedRotor && displayedParticles.length >= particleMeshes.length * 7) {
    applyParticleState(displayedParticles, displayedRotor);
  }
}

async function loadPelletCad() {
  try {
    const response = await fetch(`${import.meta.env.BASE_URL}sample/Pellet.stl`);
    if (!response.ok) return;
    const mesh = parseStl(await response.arrayBuffer(), "Pellet.stl", "mm");
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(mesh.vertices, 3));
    geometry.setIndex(new THREE.BufferAttribute(mesh.indices, 1));
    geometry.computeBoundingBox();
    const box = geometry.boundingBox!;
    const center = box.getCenter(new THREE.Vector3());
    const size = box.getSize(new THREE.Vector3());
    geometry.translate(-center.x, -center.y, -center.z);
    geometry.computeVertexNormals();
    pelletCadGeometry = geometry;
    const radial = Math.max(size.x, size.z);
    pelletCadScale = [
      params.pelletDiameterMm / 1000 / radial,
      params.pelletHeightMm / 1000 / size.y,
      params.pelletDiameterMm / 1000 / radial,
    ];
    buildParticles();
  } catch {
    pelletCadGeometry = null;
  }
}

// Display-only collection area. Released particles otherwise continue falling until the
// physics disables them about 250 mm below the dispenser. The simulated positions and
// outlet counts are unchanged.
let collectionGravity = new THREE.Vector3(-1, 0, 0);
let collectionSurfaceLevel = 0.025;
let collectionLateralCenter = new THREE.Vector3();
let collectionBasisU = new THREE.Vector3(0, 1, 0);
let collectionBasisV = new THREE.Vector3(0, 0, 1);

function placeCollectionSurface(vertices: ArrayLike<number>) {
  const g = new THREE.Vector3(...params.gravityDirection).normalize();
  if (g.lengthSq() === 0) g.set(-1, 0, 0);
  collectionGravity.copy(g);
  const box = new THREE.Box3();
  const point = new THREE.Vector3();
  let lowest = -Infinity;
  for (let i = 0; i < vertices.length; i += 3) {
    point.set(vertices[i], vertices[i + 1], vertices[i + 2]);
    box.expandByPoint(point);
    lowest = Math.max(lowest, point.dot(g));
  }
  const gap = 0.015;
  collectionSurfaceLevel = lowest + gap;
  const center = box.getCenter(new THREE.Vector3());
  const size = box.getSize(new THREE.Vector3());
  collectionLateralCenter.copy(center).addScaledVector(g, -center.dot(g));

  const reference = Math.abs(g.z) < 0.9 ? new THREE.Vector3(0, 0, 1) : new THREE.Vector3(0, 1, 0);
  collectionBasisU.crossVectors(g, reference).normalize();
  collectionBasisV.crossVectors(g, collectionBasisU).normalize();

  const halfThickness = 0.001;
  const lateral = 0.03;
  if (collectionTrayMesh) {
    display.remove(collectionTrayMesh);
    collectionTrayMesh.geometry.dispose();
  }
  collectionTrayMesh = new THREE.Mesh(new THREE.BoxGeometry(lateral * 2, halfThickness * 2, lateral * 2), collectionTrayMaterial);
  const up = g.clone().negate();
  collectionTrayMesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), up);
  collectionTrayMesh.position.copy(center).addScaledVector(g, collectionSurfaceLevel - center.dot(g) + halfThickness);
  display.add(collectionTrayMesh);
}

function applyParticleState(data: Float32Array | number[], rotor: number[]) {
  displayedParticles = data;
  displayedRotor = rotor;
  const collected: number[] = [];
  for (let i = 0; i < particleMeshes.length; i++) {
    const o = i * 7;
    const mesh = particleMeshes[i];
    mesh.position.set(data[o], data[o + 1], data[o + 2]);
    mesh.quaternion.set(data[o + 3], data[o + 4], data[o + 5], data[o + 6]);
    const particle = particles[i];
    const radius = particle?.kind === "debris" ? Math.max(0.0002, ((particle.sizeMm ?? 1) / 1000) / 2) : 0.0018;
    if (collectionTrayMesh && mesh.position.dot(collectionGravity) > collectionSurfaceLevel - radius) collected.push(i);
  }
  const spacing = 0.0045;
  const columns = Math.max(1, Math.ceil(Math.sqrt(collected.length)));
  const rows = Math.max(1, Math.ceil(collected.length / columns));
  collected.forEach((index, slot) => {
    const particle = particles[index];
    const radius = particle?.kind === "debris" ? Math.max(0.0002, ((particle.sizeMm ?? 1) / 1000) / 2) : 0.0018;
    const column = slot % columns;
    const row = Math.floor(slot / columns);
    const u = (column - (columns - 1) / 2) * spacing;
    const v = (row - (rows - 1) / 2) * spacing;
    particleMeshes[index].position
      .copy(collectionLateralCenter)
      .addScaledVector(collectionBasisU, u)
      .addScaledVector(collectionBasisV, v)
      .addScaledVector(collectionGravity, collectionSurfaceLevel - radius);
  });
  if (rotorMesh) rotorMesh.quaternion.set(rotor[0], rotor[1], rotor[2], rotor[3]);
  rotorColliderGroup.quaternion.set(rotor[0], rotor[1], rotor[2], rotor[3]);
}

function drawOutlets() {
  outletGroup.clear();
  for (const outlet of params.outlets) {
    const axis = outlet.planeAxis ?? "x";
    const firstRange = axis === "x" ? outlet.yRangeMm : (outlet.xRangeMm ?? outlet.yRangeMm);
    const secondRange = axis === "z" ? outlet.yRangeMm : outlet.zRangeMm;
    const width = (firstRange[1] - firstRange[0]) / 1000;
    const height = (secondRange[1] - secondRange[0]) / 1000;
    const geometry = new THREE.PlaneGeometry(width, height);
    const material = new THREE.MeshBasicMaterial({
      color: outlet.role === "reward" ? 0x4fd18b : 0xe08a4f,
      transparent: true,
      opacity: 0.25,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const plane = new THREE.Mesh(geometry, material);
    const position = (outlet.planePositionMm ?? outlet.planeXmm) / 1000;
    const firstCenter = ((firstRange[0] + firstRange[1]) / 2) / 1000;
    const secondCenter = ((secondRange[0] + secondRange[1]) / 2) / 1000;
    if (axis === "y") {
      plane.rotation.x = Math.PI / 2;
      plane.position.set(firstCenter, position, secondCenter);
    } else if (axis === "z") {
      plane.position.set(firstCenter, secondCenter, position);
    } else {
      plane.rotation.y = Math.PI / 2;
      plane.position.set(position, firstCenter, secondCenter);
    }
    outletGroup.add(plane);
  }
}

type FrictionBin = { surface: "drum" | "hopper"; x: number; y: number; z: number; pellet: number; debris: number };
let latestFrictionHeatmap: { dispensing: FrictionBin[]; stall: FrictionBin[] } = { dispensing: [], stall: [] };
const drumHeatGroup = new THREE.Group();
const hopperHeatGroup = new THREE.Group();
display.add(hopperHeatGroup);
const heatCellM = 0.0005;

function softHeatTexture() {
  const canvas = document.createElement("canvas");
  canvas.width = 64;
  canvas.height = 64;
  const ctx = canvas.getContext("2d")!;
  const gradient = ctx.createRadialGradient(32, 32, 0, 32, 32, 32);
  gradient.addColorStop(0, "rgba(255,255,255,1)");
  gradient.addColorStop(0.35, "rgba(255,255,255,0.65)");
  gradient.addColorStop(0.7, "rgba(255,255,255,0.18)");
  gradient.addColorStop(1, "rgba(255,255,255,0)");
  ctx.fillStyle = gradient;
  ctx.fillRect(0, 0, 64, 64);
  return new THREE.CanvasTexture(canvas);
}
const heatTexture = softHeatTexture();

function heatColor(fraction: number) {
  const stops = [
    new THREE.Color(0x2b4cff),
    new THREE.Color(0x20d6c7),
    new THREE.Color(0xf2e14c),
    new THREE.Color(0xff3b30),
  ];
  const scaled = Math.min(0.999, Math.max(0, fraction)) * (stops.length - 1);
  const index = Math.floor(scaled);
  return stops[index].clone().lerp(stops[index + 1], scaled - index);
}

function clearHeatGroup(group: THREE.Group) {
  for (const child of [...group.children]) {
    group.remove(child);
    const points = child as THREE.Points;
    points.geometry?.dispose();
    const material = points.material as THREE.Material | undefined;
    material?.dispose();
  }
}

function selectedHeatValue(bin: FrictionBin) {
  const source = (document.getElementById("heatSource") as HTMLSelectElement | null)?.value ?? "both";
  if (source === "pellet") return bin.pellet;
  if (source === "debris") return bin.debris;
  return bin.pellet + bin.debris;
}

function smoothingRadiusM() {
  return 0.0005;
}

/** Spread each accumulated value over nearby cells with a Gaussian kernel. */
function diffuseHeat(bins: { x: number; y: number; z: number; value: number }[], radius: number) {
  const sigma = radius / 2;
  const reach = Math.max(1, Math.ceil(radius / heatCellM));
  const offsets: { dx: number; dy: number; dz: number; weight: number }[] = [];
  let weightSum = 0;
  for (let dx = -reach; dx <= reach; dx++) {
    for (let dy = -reach; dy <= reach; dy++) {
      for (let dz = -reach; dz <= reach; dz++) {
        const distance = Math.hypot(dx, dy, dz) * heatCellM;
        if (distance > radius) continue;
        const weight = Math.exp(-(distance * distance) / (2 * sigma * sigma));
        offsets.push({ dx, dy, dz, weight });
        weightSum += weight;
      }
    }
  }
  const cells = new Map<string, { x: number; y: number; z: number; value: number }>();
  for (const bin of bins) {
    const ix = Math.floor(bin.x / heatCellM);
    const iy = Math.floor(bin.y / heatCellM);
    const iz = Math.floor(bin.z / heatCellM);
    const contribution = bin.value / weightSum;
    for (const offset of offsets) {
      const cx = ix + offset.dx;
      const cy = iy + offset.dy;
      const cz = iz + offset.dz;
      const key = `${cx}:${cy}:${cz}`;
      let cell = cells.get(key);
      if (!cell) {
        cell = { x: (cx + 0.5) * heatCellM, y: (cy + 0.5) * heatCellM, z: (cz + 0.5) * heatCellM, value: 0 };
        cells.set(key, cell);
      }
      cell.value += contribution * offset.weight;
    }
  }
  return [...cells.values()];
}

function heatPoints(cells: { x: number; y: number; z: number; value: number }[], maxValue: number, radius: number) {
  const positions = new Float32Array(cells.length * 3);
  const colors = new Float32Array(cells.length * 3);
  const strengths = new Float32Array(cells.length);
  cells.forEach((cell, i) => {
    positions[i * 3] = cell.x;
    positions[i * 3 + 1] = cell.y;
    positions[i * 3 + 2] = cell.z;
    const fraction = maxValue > 0 ? Math.log1p((cell.value / maxValue) * 99) / Math.log(100) : 0;
    const color = heatColor(fraction);
    colors[i * 3] = color.r;
    colors[i * 3 + 1] = color.g;
    colors[i * 3 + 2] = color.b;
    strengths[i] = Math.min(1, 0.15 + 0.85 * fraction);
  });
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  geometry.setAttribute("strength", new THREE.BufferAttribute(strengths, 1));
  const pointSize = Math.max(heatCellM * 2.4, radius * 0.9);
  const material = new THREE.ShaderMaterial({
    uniforms: {
      map: { value: heatTexture },
      pointSize: { value: pointSize },
      scale: { value: renderer.getSize(new THREE.Vector2()).y * renderer.getPixelRatio() * 0.5 },
    },
    vertexShader: `
      attribute float strength;
      uniform float pointSize;
      uniform float scale;
      varying vec3 vColor;
      varying float vStrength;
      void main() {
        vColor = color;
        vStrength = strength;
        vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
        gl_PointSize = pointSize * scale * projectionMatrix[1][1] / max(0.0001, -mvPosition.z);
        gl_Position = projectionMatrix * mvPosition;
      }
    `,
    fragmentShader: `
      uniform sampler2D map;
      varying vec3 vColor;
      varying float vStrength;
      void main() {
        float alpha = texture2D(map, gl_PointCoord).a * vStrength;
        if (alpha < 0.01) discard;
        gl_FragColor = vec4(vColor, alpha);
      }
    `,
    vertexColors: true,
    transparent: true,
    depthTest: false,
    depthWrite: false,
  });
  const points = new THREE.Points(geometry, material);
  points.renderOrder = 10;
  return points;
}

function heatThresholdFraction() {
  const input = document.getElementById("heatThreshold") as HTMLInputElement | null;
  const value = Number(input?.value ?? 0);
  return Number.isFinite(value) ? Math.min(1, Math.max(0, value / 100)) : 0;
}

function drawFrictionHeatmap() {
  clearHeatGroup(drumHeatGroup);
  clearHeatGroup(hopperHeatGroup);
  const legend = document.getElementById("frictionLegend");
  const enabled = (document.getElementById("showLoads") as HTMLInputElement | null)?.checked ?? false;
  const selected = latestFrictionHeatmap.dispensing
    .map((bin) => ({ surface: bin.surface, x: bin.x, y: bin.y, z: bin.z, value: selectedHeatValue(bin) }))
    .filter((bin) => bin.value > 0);
  const hasData = enabled && selected.length > 0;
  const controls = document.getElementById("heatControls");
  if (controls) controls.hidden = !enabled;
  const thresholdLabel = document.getElementById("heatThresholdValue");
  if (thresholdLabel) thresholdLabel.textContent = `${Math.round(heatThresholdFraction() * 100)}%`;

  const radius = smoothingRadiusM();
  const diffuse: Record<"drum" | "hopper", { x: number; y: number; z: number; value: number }[]> = { drum: [], hopper: [] };
  let minValue = Infinity;
  let maxValue = 0;
  if (hasData) {
    for (const surface of ["drum", "hopper"] as const) {
      diffuse[surface] = diffuseHeat(selected.filter((bin) => bin.surface === surface), radius);
      for (const cell of diffuse[surface]) {
        if (!(cell.value > 0)) continue;
        minValue = Math.min(minValue, cell.value);
        maxValue = Math.max(maxValue, cell.value);
      }
    }
  }
  const threshold = heatThresholdFraction();
  const span = maxValue - minValue;
  const cutoff = Number.isFinite(minValue) ? minValue + threshold * (span > 0 ? span : 0) : 0;
  let shown = 0;
  for (const surface of ["drum", "hopper"] as const) {
    diffuse[surface] = diffuse[surface].filter((cell) => {
      if (!(cell.value > 0)) return false;
      const normalized = span > 0 ? (cell.value - minValue) / span : 1;
      return normalized + 1e-12 >= threshold && cell.value + 1e-18 >= cutoff;
    });
    shown += diffuse[surface].length;
  }
  const visible = hasData && shown > 0;
  drumHeatGroup.visible = visible;
  hopperHeatGroup.visible = visible;
  if (legend) legend.hidden = !hasData;
  const note = document.getElementById("heatNote");
  if (note) {
    note.hidden = !hasData || visible;
    note.textContent = hasData && !visible
      ? "No resistance above the threshold."
      : "Resistance accumulates while the drum is dispensing.";
  }
  if (!visible) return;

  for (const surface of ["drum", "hopper"] as const) {
    const group = surface === "drum" ? drumHeatGroup : hopperHeatGroup;
    if (diffuse[surface].length) group.add(heatPoints(diffuse[surface], maxValue, radius));
  }
  let total = 0;
  for (const bin of selected) total += bin.value;
  const maxLabel = document.getElementById("frictionMax");
  if (maxLabel) maxLabel.textContent = `total ${(total * 1e6).toPrecision(3)} µN·m·s`;
  const title = document.getElementById("heatLegendTitle");
  if (title) title.textContent = "Cumulative resistance to drum rotation";
}

function drawLoads(points: { x: number; y: number; z: number; impulseNs: number }[]) {
  void points;
  drawFrictionHeatmap();
}

let timelineShare = 0.4;
let timelineExpanded = false;

function syncTimelineHeight() {
  const timeline = document.getElementById("torqueTimeline");
  const divider = document.getElementById("splitDivider");
  const height = (timeline?.getBoundingClientRect().height ?? 0) + (timelineExpanded ? 0 : divider?.getBoundingClientRect().height ?? 0);
  document.documentElement.style.setProperty("--timeline-height", `${Math.ceil(height)}px`);
}

function setTimelineShare(share: number) {
  timelineShare = Math.min(0.75, Math.max(0.22, share));
  const workspace = document.getElementById("workspace");
  workspace?.style.setProperty("--timeline-share", `${(timelineShare * 100).toFixed(2)}%`);
  document.getElementById("splitDivider")?.setAttribute("aria-valuenow", String(Math.round(timelineShare * 100)));
  syncTimelineHeight();
  resize();
  drawPlot();
}

function setTimelineExpanded(expanded: boolean) {
  timelineExpanded = expanded;
  document.getElementById("workspace")?.classList.toggle("timeline-expanded", expanded);
  document.body.classList.toggle("timeline-expanded", expanded);
  const button = document.getElementById("timelineExpand");
  if (button) {
    button.setAttribute("aria-pressed", String(expanded));
    button.setAttribute("aria-label", expanded ? "Return to split view" : "Expand timeline to full workspace");
    button.textContent = expanded ? "Split view" : "Expand";
  }
  syncTimelineHeight();
  resize();
  drawPlot();
}

function refitCameraToViewport() {
  const width = sceneHost.clientWidth;
  const height = sceneHost.clientHeight;
  if (width < 40 || height < 40) return;
  renderer.setSize(width, height);
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
  const vFov = THREE.MathUtils.degToRad(camera.fov);
  const hFov = 2 * Math.atan(Math.tan(vFov / 2) * camera.aspect);
  const fitDistance = Math.max(
    assemblyFitRadiusM / Math.sin(vFov / 2),
    assemblyFitRadiusM / Math.sin(hFov / 2),
  ) * 1.18;
  const offset = camera.position.clone().sub(controls.target);
  if (offset.length() < fitDistance) {
    camera.position.copy(controls.target).add(offset.normalize().multiplyScalar(fitDistance));
    controls.update();
  }
}

function resize() {
  refitCameraToViewport();
}
window.addEventListener("resize", () => {
  syncTimelineHeight();
  resize();
  drawPlot();
});
syncTimelineHeight();
resize();
if (typeof ResizeObserver !== "undefined") {
  new ResizeObserver(() => resize()).observe(sceneHost);
  const timeline = document.getElementById("torqueTimeline");
  if (timeline) new ResizeObserver(() => {
    syncTimelineHeight();
    drawPlot();
  }).observe(timeline);
}

function animate(now: number) {
  requestAnimationFrame(animate);
  void now;
  controls.update();
  renderer.render(scene, camera);
}
requestAnimationFrame(animate);

// ---------- Controls ----------
type Field = { key: keyof SimulationParams; label: string; step?: number; provisional?: boolean; options?: string[]; optionLabels?: Record<string, string> };

const parameterGroups: { title: string; fields: Field[] }[] = [
  {
    title: "Particles",
    fields: [
      { key: "pelletCount", label: "Pellet count", step: 1 },
      { key: "pelletShape", label: "Pellet shape", options: ["filleted-cylinder", "sphere"] },
      { key: "pelletDiameterMm", label: "Pellet diameter, mm", step: 0.01 },
      { key: "pelletHeightMm", label: "Pellet height, mm", step: 0.01 },
      { key: "pelletFilletMm", label: "Pellet fillet, mm", step: 0.01 },
      { key: "pelletSizeVariation", label: "Size variation, fraction", step: 0.01 },
      { key: "pelletRingCount", label: "Spheres per fillet ring", step: 1 },
      { key: "debrisCount", label: "Debris count", step: 1 },
      { key: "debrisMinMm", label: "Debris minimum, mm", step: 0.05 },
      { key: "debrisMaxMm", label: "Debris maximum, mm", step: 0.05 },
      { key: "debrisShape", label: "Debris shape", options: ["irregular", "sphere"] },
      { key: "seed", label: "Random seed", step: 1 },
    ],
  },
  {
    title: "Contacts",
    fields: [
      { key: "frictionPelletPellet", label: "Friction, pellet–pellet", step: 0.05, provisional: true },
      { key: "frictionPelletRotor", label: "Friction, pellet–drum", step: 0.05, provisional: true },
      { key: "frictionPelletHousing", label: "Friction, pellet–hopper", step: 0.05, provisional: true },
      { key: "frictionDebris", label: "Friction, debris", step: 0.05, provisional: true },
      { key: "restitutionPelletPellet", label: "Restitution, pellet–pellet", step: 0.05, provisional: true },
      { key: "restitutionPelletRotor", label: "Restitution, pellet–drum", step: 0.05, provisional: true },
      { key: "restitutionPelletHopper", label: "Restitution, pellet–hopper", step: 0.05, provisional: true },
      { key: "restitutionDebris", label: "Restitution, debris", step: 0.05, provisional: true },
      { key: "linearDamping", label: "Linear damping", step: 0.01, provisional: true },
      { key: "angularDamping", label: "Angular damping", step: 0.01, provisional: true },
    ],
  },
  {
    title: "Motor",
    fields: [
      { key: "motorSpeedRpm", label: "Speed, rpm", step: 0.5 },
      { key: "indexAngleDeg", label: "Index angle, degrees", step: 1 },
      { key: "indexes", label: "Reward cycles", step: 1 },
      { key: "torqueLimitNm", label: "Torque limit, N·m", step: 0.001, provisional: true },
      { key: "pauseBetweenIndexesS", label: "Pause between indexes, s", step: 0.1 },
      { key: "rotationDirection", label: "Direction (+1 or −1)", step: 2 },
      { key: "stallAngleLagDeg", label: "Stall lag, degrees", step: 1 },
    ],
  },
  {
    title: "Solver",
    fields: [
      { key: "timestepS", label: "Timestep, s", step: 0.0001 },
      { key: "solverIterations", label: "Solver iterations", step: 1 },
      { key: "internalPgsIterations", label: "Internal PGS iterations", step: 1 },
      { key: "lengthUnitM", label: "Length unit, m", step: 0.001 },
      {
        key: "hopperConfiguration",
        label: "Hopper contact configuration",
        options: ["provisional", "legacy"],
        optionLabels: {
          provisional: "Provisional default: stationary kinematic hopper, 8 kHz",
          legacy: "Legacy: fixed hopper, 120 Hz",
        },
      },
      { key: "settleTimeS", label: "Settling time, s", step: 0.1 },
      { key: "rotorCollider", label: "Rotor collider", options: ["trimesh", "prism-compound", "vhacd"] },
    ],
  },
];

function cumulativeResistanceRows(metrics: any): [string, string][] {
  if (!metrics || !metrics.steps) return [];
  const torque = (value: number | null) => (value === null ? "—" : `${(value * 1e6).toFixed(1)} µN·m`);
  return [
    ["Mean resistance during rotation (unvalidated)", torque(metrics.meanResistanceNm)],
    ["95th-percentile resistance during rotation (unvalidated)", torque(metrics.percentile95ResistanceNm)],
    ["Cumulative resisting work (unvalidated)", `${(metrics.resistingWorkJ * 1e6).toFixed(2)} µJ`],
    [`Time above ${metrics.resistanceThresholdMicroNm.toFixed(0)} µN·m resistance`, `${metrics.timeAboveResistanceThresholdS.toFixed(3)} s of ${metrics.durationS.toFixed(3)} s`],
    ["Cumulative confined-fragment exposure", metrics.confinedFragmentExposureFragmentS === null ? "—" : `${metrics.confinedFragmentExposureFragmentS.toFixed(3)} fragment·s`],
    [
      "Normalized confined-fragment exposure",
      metrics.normalizedConfinedFragmentExposure === null || metrics.normalizedConfinedFragmentExposure === undefined
        ? "—"
        : `${metrics.normalizedConfinedFragmentExposure.toFixed(4)} (exposure / initial debris count / rotation duration)`,
    ],
  ];
}

function fieldHtml(field: Field) {
  const value = params[field.key] as unknown;
  const label = `<label for="p-${field.key}">${field.label}</label>`;
  if (field.options) {
    return `<div class="field">${label}<select id="p-${field.key}" data-key="${field.key}">${field.options
      .map((o) => `<option value="${o}" ${o === value ? "selected" : ""}>${field.optionLabels?.[o] ?? o}</option>`)
      .join("")}</select></div>`;
  }
  if (typeof defaultParams[field.key] === "boolean") {
    return `<div class="field">${label}<input id="p-${field.key}" data-key="${field.key}" data-bool="true" type="checkbox" ${value ? "checked" : ""}></div>`;
  }
  return `<div class="field">${label}<input id="p-${field.key}" data-key="${field.key}" type="number" step="${field.step ?? "any"}" value="${value}"></div>`;
}

function vectorField(key: "rotorAxis" | "rotorPivotMm" | "gravityDirection", label: string) {
  const v = params[key];
  const axes = ["X", "Y", "Z"];
  return `<div class="field vector-field"><label>${label}</label><div class="vector-inputs">${v
    .map((value, i) => `<label class="vector-axis"><span>${axes[i]}</span><input data-vector="${key}" data-index="${i}" type="number" step="any" value="${value}" aria-label="${label} ${axes[i]}"></label>`)
    .join("")}</div></div>`;
}

function materialMatches(part: "drum" | "hopper") {
  const id = part === "drum" ? params.drumMaterial : params.hopperMaterial;
  const preset = materialPresets[id as keyof typeof materialPresets];
  if (!preset || !preset.available || preset.frictionPellet === null || preset.restitutionPellet === null) return false;
  const friction = part === "drum" ? params.frictionPelletRotor : params.frictionPelletHousing;
  const restitution = part === "drum" ? params.restitutionPelletRotor : params.restitutionPelletHopper;
  const densityMatches = part === "hopper" || preset.densityKgM3 === null || Math.abs(params.rotorDensity - preset.densityKgM3) < 1e-9;
  return Math.abs(friction - preset.frictionPellet) < 1e-9 && Math.abs(restitution - preset.restitutionPellet) < 1e-9 && densityMatches;
}

function materialOptions(selected: string, matches: boolean) {
  const options = Object.entries(materialPresets).map(([id, preset]) => {
    const disabled = preset.available ? "" : " disabled";
    const suffix = preset.available ? "" : " · pending";
    return `<option value="${id}" ${matches && id === selected ? "selected" : ""}${disabled}>${preset.label}${suffix}</option>`;
  });
  if (!matches) options.unshift(`<option value="custom" selected>Custom coefficients</option>`);
  return options.join("");
}

function applyMaterial(part: "drum" | "hopper", id: string) {
  const preset = materialPresets[id as keyof typeof materialPresets];
  if (!preset || !preset.available || preset.frictionPellet === null || preset.restitutionPellet === null) return;
  readParamsFromForm();
  if (part === "drum") {
    params.drumMaterial = id;
    params.frictionPelletRotor = preset.frictionPellet;
    params.restitutionPelletRotor = preset.restitutionPellet;
    if (preset.densityKgM3 !== null) params.rotorDensity = preset.densityKgM3;
  } else {
    params.hopperMaterial = id;
    params.frictionPelletHousing = preset.frictionPellet;
    params.restitutionPelletHopper = preset.restitutionPellet;
  }
  renderLeft();
  worker.postMessage({ type: "params", params, rebuild: true });
  setStatus("Updated");
}

let inspectorTab: "setup" | "materials" | "advanced" = "setup";

function pairOptionsHtml() {
  return partPairs.map((pair) => `<option value="${pair.id}" ${pair.id === selectedPairId ? "selected" : ""}>${escapeHtml(pair.name)}</option>`).join("");
}

function loadPreset(): "singulation" | "clearance" | "mixed" | null {
  if (params.pelletCount === 25 && params.debrisCount === 0) return "singulation";
  if (params.pelletCount === 0 && params.debrisCount === 150) return "clearance";
  if (params.pelletCount === defaultParams.pelletCount && params.debrisCount === defaultParams.debrisCount) return "mixed";
  return null;
}

function colliderMode(): "fast" | "accurate" | null {
  if (params.pelletCollider === "spheres-8") return "fast";
  if (params.pelletCollider === "spheres-38") return "accurate";
  return null;
}

function renderLeft() {
  const particles = parameterGroups.find((group) => group.title === "Particles")!;
  const contacts = parameterGroups.find((group) => group.title.startsWith("Contacts"))!;
  const motor = parameterGroups.find((group) => group.title === "Motor")!;
  const solver = parameterGroups.find((group) => group.title === "Solver")!;
  const accuracy = colliderMode();
  const preset = loadPreset();
  left.innerHTML = `
    <div class="inspector-brand"><h1>FeederSim</h1><span class="app-version">${escapeHtml(appVersion)}</span></div>
    <div class="model-select">
      <div class="field field-wide"><label for="partPair">Hopper and drum pair</label>
        <select id="partPair">${pairOptionsHtml()}</select>
      </div>
      <pre id="placementWarnings" hidden></pre>
    </div>
    <div class="run-modes">
      <div class="mode-toggle" role="group" aria-label="Pellet collider">
        <button type="button" data-accuracy="fast" aria-pressed="${accuracy === "fast"}">Fast</button>
        <button type="button" data-accuracy="accurate" aria-pressed="${accuracy === "accurate"}">Accurate</button>
      </div>
      <div class="mode-toggle" role="group" aria-label="Particle load">
        <button type="button" data-load="singulation" aria-pressed="${preset === "singulation"}">Singulation</button>
        <button type="button" data-load="clearance" aria-pressed="${preset === "clearance"}">Clearance</button>
        <button type="button" data-load="mixed" aria-pressed="${preset === "mixed"}">Mixed</button>
      </div>
    </div>
    <div class="inspector-tabs" role="tablist" aria-label="Setup inspector">
      <button type="button" role="tab" data-tab="setup" aria-selected="${inspectorTab === "setup"}">Setup</button>
      <button type="button" role="tab" data-tab="materials" aria-selected="${inspectorTab === "materials"}">Materials</button>
      <button type="button" role="tab" data-tab="advanced" aria-selected="${inspectorTab === "advanced"}">Advanced</button>
    </div>
    <div class="tab-panel" data-panel="setup" ${inspectorTab === "setup" ? "" : "hidden"}>
      <details open><summary>Particles</summary><div class="body">${particles.fields.map(fieldHtml).join("")}</div></details>
    </div>
    <div class="tab-panel" data-panel="materials" ${inspectorTab === "materials" ? "" : "hidden"}>
      <details open><summary>Materials</summary><div class="body">
        <div class="field field-wide"><label for="drumMaterial">Drum material</label>
          <select id="drumMaterial">${materialOptions(params.drumMaterial, materialMatches("drum"))}</select>
        </div>
        <div class="field field-wide"><label for="hopperMaterial">Hopper material</label>
          <select id="hopperMaterial">${materialOptions(params.hopperMaterial, materialMatches("hopper"))}</select>
        </div>
        <div class="field"><label for="p-rotorDensity">Drum density, kg/m³</label>
          <input id="p-rotorDensity" data-key="rotorDensity" type="number" step="1" value="${params.rotorDensity}">
        </div>
        <p class="tech-note">Pellet–pellet coefficients stay the same. Drum and hopper materials set the pellet friction and restitution against that part. PLA uses pellet friction 0.50 and drum density 1240 kg/m³. POM-C uses pellet friction 0.40 and drum density 1410 kg/m³. Both use pellet restitution 0.30.</p>
      </div></details>
      <details open><summary>${contacts.title}</summary><div class="body">${contacts.fields.map(fieldHtml).join("")}</div></details>
    </div>
    <div class="tab-panel" data-panel="advanced" ${inspectorTab === "advanced" ? "" : "hidden"}>
      <details open><summary>Motor</summary><div class="body">${motor.fields.map(fieldHtml).join("")}
        ${fieldHtml({ key: "controllerKp", label: "Controller Kp", step: 0.001 })}
        ${fieldHtml({ key: "controllerKd", label: "Controller Kd", step: 0.0001 })}
        ${fieldHtml({ key: "stallDurationS", label: "Stall duration, s", step: 0.05 })}
      </div></details>
      <details class="advanced-geometry"><summary>Geometry alignment</summary><div class="body">
        ${vectorField("rotorAxis", "Rotor axis")}
        ${vectorField("rotorPivotMm", "Pivot, mm")}
        ${vectorField("gravityDirection", "Gravity direction")}
        <p class="tech-note">Relative CAD coordinates are preserved. STL files are in millimetres. Axial closures represent the motor and bearing.</p>
      </div></details>
      <details><summary>Solver</summary><div class="body">${solver.fields.map(fieldHtml).join("")}
        ${fieldHtml({ key: "gravity", label: "Gravity, m/s²", step: 0.01 })}
        ${fieldHtml({ key: "pelletMassKg", label: "Pellet mass, kg", step: 0.000001 })}
        ${fieldHtml({ key: "normalizedAllowedLinearError", label: "Allowed linear error", step: 0.0001 })}
        ${fieldHtml({ key: "ccd", label: "Continuous collision detection" })}
        ${fieldHtml({ key: "settleUntilRest", label: "Settle until rest" })}
        ${fieldHtml({ key: "closeAxialEnds", label: "Close axial ends" })}
      </div></details>
      <details><summary>Diagnostics</summary><div class="body">
        ${fieldHtml({ key: "torqueSampleHz", label: "Torque sample rate, Hz", step: 10 })}
        ${fieldHtml({ key: "resistanceThresholdMicroNm", label: "Resistance threshold for time above threshold, µN·m", step: 10 })}
        ${fieldHtml({ key: "contactLoadThresholdN", label: "Contact load threshold, N", step: 0.001 })}
        ${fieldHtml({ key: "replaySampleHz", label: "Pose sample rate, Hz", step: 1 })}
        <div class="field"><label for="recordReplay">Record poses for inspection</label>
          <input id="recordReplay" type="checkbox" ${params.recordReplay ? "checked" : ""}>
        </div>
        <p class="tech-note">Pose recording is off by default. Enable it only when you need timeline-to-3D inspection. Headless runs keep the existing replay default.</p>
        <div class="buttons"><button type="button" id="defaults">Restore defaults</button></div>
      </div></details>
      <details><summary>Experimental debris resistance</summary><div class="body">
        ${fieldHtml({ key: "heuristicDebrisResistance", label: "Experimental debris resistance (off by default)" })}
        ${fieldHtml({ key: "heuristicConfinementUm", label: "Confinement threshold, µm", step: 1 })}
        ${fieldHtml({ key: "heuristicForceN", label: "Effective resisting force, N", step: 0.01 })}
        <p class="tech-note">Uncalibrated confinement-based resistance estimate. It estimates additional resistance from debris confined between the drum and the hopper. It is not a validated prediction of binding or crushing.</p>
      </div></details>
    </div>
  `;
  bindLeft();
}

function readFieldValue(input: HTMLInputElement | HTMLSelectElement, key: keyof SimulationParams) {
  if (input instanceof HTMLInputElement && input.dataset.bool === "true") return input.checked;
  if (input instanceof HTMLSelectElement && typeof defaultParams[key] === "string") return input.value;
  return Number(input.value);
}

function formParams(): SimulationParams {
  const next: any = { ...params };
  left.querySelectorAll<HTMLInputElement | HTMLSelectElement>("[data-key]").forEach((input) => {
    const key = input.dataset.key as keyof SimulationParams;
    next[key] = readFieldValue(input, key);
  });
  left.querySelectorAll<HTMLInputElement>("[data-vector]").forEach((input) => {
    const key = input.dataset.vector!;
    next[key] = [...next[key]];
    next[key][Number(input.dataset.index)] = Number(input.value);
  });
  next.cadUnits = "mm";
  next.unitsConfirmed = true;
  if (next.rotationDirection !== -1) next.rotationDirection = 1;
  return mergeParams(next);
}

function readParamsFromForm() {
  const next: any = { ...params };
  left.querySelectorAll<HTMLInputElement | HTMLSelectElement>("[data-key]").forEach((input) => {
    const key = input.dataset.key as keyof SimulationParams;
    next[key] = readFieldValue(input, key);
  });
  const record = document.getElementById("recordReplay") as HTMLInputElement | null;
  if (record) next.recordReplay = record.checked;
  left.querySelectorAll<HTMLInputElement>("[data-vector]").forEach((input) => {
    const key = input.dataset.vector!;
    next[key] = [...next[key]];
    next[key][Number(input.dataset.index)] = Number(input.value);
  });
  next.cadUnits = "mm";
  next.unitsConfirmed = true;
  if (next.rotationDirection !== -1) next.rotationDirection = 1;
  params = mergeParams(next);
}

async function fileBytes(file: File) {
  return new Uint8Array(await file.arrayBuffer());
}

function download(name: string, data: BlobPart, type: string) {
  const url = URL.createObjectURL(new Blob([data], { type }));
  const a = document.createElement("a");
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

let pendingRotor: Uint8Array | null = null;
let pendingHopper: Uint8Array | null = null;
function selectInspectorTab(tab: "setup" | "materials" | "advanced") {
  inspectorTab = tab;
  left.querySelectorAll<HTMLButtonElement>("[data-tab]").forEach((button) => {
    button.setAttribute("aria-selected", String(button.dataset.tab === tab));
  });
  left.querySelectorAll<HTMLElement>("[data-panel]").forEach((panel) => {
    panel.hidden = panel.dataset.panel !== tab;
  });
}

function applyAccuracy(mode: "fast" | "accurate") {
  if (modelLoaded) readParamsFromForm();
  params.pelletCollider = mode === "fast" ? "spheres-8" : "spheres-38";
  renderLeft();
  updateAuxiliaryButtons();
  if (modelLoaded) worker.postMessage({ type: "params", params, rebuild: true });
}

function applyLoadPreset(preset: "singulation" | "clearance" | "mixed") {
  const collider = params.pelletCollider === "spheres-38" ? "spheres-38" : "spheres-8";
  const pair = partPairs.find((item) => item.id === selectedPairId);
  if (preset === "mixed") {
    if (modelLoaded) readParamsFromForm();
    params.pelletCount = defaultParams.pelletCount;
    params.debrisCount = defaultParams.debrisCount;
  } else {
    params = mergeParams();
    params.pelletCollider = collider;
    if (pair) applyPairSettings(pair);
    params.pelletCount = preset === "singulation" ? 25 : 0;
    params.debrisCount = preset === "singulation" ? 0 : 150;
  }
  renderLeft();
  updateAuxiliaryButtons();
  if (modelLoaded) worker.postMessage({ type: "params", params, rebuild: true });
}

function bindLeft() {
  left.querySelectorAll<HTMLButtonElement>("[data-tab]").forEach((button) => {
    button.addEventListener("click", () => selectInspectorTab(button.dataset.tab as typeof inspectorTab));
  });
  left.querySelectorAll<HTMLButtonElement>("[data-accuracy]").forEach((button) => {
    button.addEventListener("click", () => applyAccuracy(button.dataset.accuracy as "fast" | "accurate"));
  });
  left.querySelectorAll<HTMLButtonElement>("[data-load]").forEach((button) => {
    button.addEventListener("click", () => applyLoadPreset(button.dataset.load as "singulation" | "clearance" | "mixed"));
  });
  document.getElementById("drumMaterial")?.addEventListener("change", (event) => applyMaterial("drum", (event.target as HTMLSelectElement).value));
  document.getElementById("hopperMaterial")?.addEventListener("change", (event) => applyMaterial("hopper", (event.target as HTMLSelectElement).value));
  document.getElementById("partPair")?.addEventListener("change", (event) => {
    selectedPairId = (event.target as HTMLSelectElement).value;
    void loadSample();
  });
  document.getElementById("recordReplay")?.addEventListener("change", (event) => {
    params.recordReplay = (event.target as HTMLInputElement).checked;
    worker.postMessage({ type: "recordReplay", enabled: params.recordReplay });
    setStatus(params.recordReplay ? "Recording on" : "Recording off");
  });
  document.getElementById("defaults")?.addEventListener("click", () => {
    params = mergeParams();
    renderLeft();
    updateAuxiliaryButtons();
    worker.postMessage({ type: "params", params, rebuild: true });
  });
}

type PartPair = {
  id: string;
  name: string;
  description: string;
  drum: string;
  hopper: string;
  rotorColliderFile: string | null;
  settings: Partial<SimulationParams>;
};

let partPairs: PartPair[] = [];
let selectedPairId = "";
let loadedPairId: string | null = null;

function isAppliedSetting(target: EventTarget | null) {
  if (!(target instanceof HTMLElement)) return false;
  return target.matches("[data-key], [data-vector]");
}

// Apply a setting when its edit is committed: after leaving the field, pressing Enter, or choosing an option.
left.addEventListener("change", (event) => {
  if (!isAppliedSetting(event.target) || !modelLoaded) return;
  readParamsFromForm();
  drawOutlets();
  worker.postMessage({ type: "params", params, rebuild: true });
});

const geometrySettingKeys = ["cadUnits", "rotorAxis", "rotorPivotMm", "gravityDirection", "closeAxialEnds", "rotorCollider", "outlets", "placementRegionMm", "timestepS"] as const;

function escapeHtml(value: string) {
  return value.replace(/[&<>"']/g, (char) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[char]!);
}

async function loadPartPairs() {
  try {
    const response = await fetch(`${import.meta.env.BASE_URL}parts/manifest.json`, { cache: "no-store" });
    if (!response.ok) throw new Error(`Pair list request failed (${response.status})`);
    partPairs = await response.json();
  } catch {
    partPairs = [];
  }
  if (!partPairs.some((pair) => pair.id === selectedPairId)) {
    selectedPairId = partPairs.find((pair) => pair.name === "Crowned - Loose Fit")?.id ?? partPairs[0]?.id ?? "";
  }
  renderLeft();
}

function applyPairSettings(pair: PartPair) {
  const next: any = { ...params };
  for (const key of geometrySettingKeys) next[key] = structuredClone(defaultParams[key]);
  for (const key of geometrySettingKeys) {
    if (pair.settings && pair.settings[key] !== undefined) next[key] = structuredClone(pair.settings[key]);
  }
  params = mergeParams(next);
}

async function fetchBytes(url: string) {
  const response = await fetch(`${import.meta.env.BASE_URL}${url.split("/").map(encodeURIComponent).join("/")}`);
  if (!response.ok) throw new Error(`Could not load ${url} (${response.status})`);
  return new Uint8Array(await response.arrayBuffer());
}

async function loadSample() {
  const pair = partPairs.find((item) => item.id === selectedPairId);
  try {
    if (!pair) {
      const base = import.meta.env.BASE_URL;
      const [rotor, hopper] = await Promise.all([
        fetch(`${base}sample/Drum.stl`).then((r) => r.arrayBuffer()),
        fetch(`${base}sample/Hopper.stl`).then((r) => r.arrayBuffer()),
      ]);
      pendingRotor = new Uint8Array(rotor);
      pendingHopper = new Uint8Array(hopper);
      loadedPairId = selectedPairId;
      worker.postMessage({ type: "geometry", rotor: pendingRotor, hopper: pendingHopper, rotorCollider: null, params });
      setStatus("Loading…");
      return;
    }
    setStatus("Loading…");
    const [rotor, hopper, collider] = await Promise.all([
      fetchBytes(pair.drum),
      fetchBytes(pair.hopper),
      pair.rotorColliderFile ? fetchBytes(pair.rotorColliderFile) : Promise.resolve(null),
    ]);
    pendingRotor = rotor;
    pendingHopper = hopper;
    loadedPairId = pair.id;
    readParamsFromForm();
    applyPairSettings(pair);
    renderLeft();
    worker.postMessage({
      type: "geometry",
      rotor: pendingRotor,
      hopper: pendingHopper,
      rotorCollider: collider,
      params,
    });
    setStatus("Loading…");
  } catch (error) {
    setStatus("Error", "danger");
    status.title = error instanceof Error ? error.message : String(error);
  }
}

type SimPhase = "loading" | "initial" | "settling" | "settled" | "rotating" | "finished";
let simPhase: SimPhase = "loading";
let simPaused = true;
let hasSettledState = false;

type PhaseClock = {
  simElapsedS: number;
  simTargetS: number | null;
  wallMs: number;
  wallAnchor: number | null;
  active: boolean;
  done: boolean;
};

function emptyClock(): PhaseClock {
  return { simElapsedS: 0, simTargetS: null, wallMs: 0, wallAnchor: null, active: false, done: false };
}

let settleClock = emptyClock();
let dispenseClock = emptyClock();
let lastTrackedPhase: SimPhase = "loading";
let lastRotationStartS: number | null = null;
let requestedDispenseCycles = 1;
let timerTick: number | null = null;

let modelLoaded = false;
let batchRunning = false;

function setAvailable(id: string, available: boolean) {
  const element = document.getElementById(id);
  if (element) element.hidden = !available;
}

function updateAuxiliaryButtons() {
  setAvailable("exportCsv", modelLoaded);
  setAvailable("exportResults", modelLoaded);
}

function setControl(id: string, enabled: boolean, title: string, primary = false) {
  const button = document.getElementById(id) as HTMLButtonElement | null;
  if (!button) return;
  button.hidden = !enabled;
  button.disabled = !enabled;
  button.title = title;
  button.setAttribute("aria-disabled", String(!enabled));
  button.classList.toggle("primary", enabled && primary);
}

function syncTransportGroups() {
  document.querySelectorAll<HTMLElement>("#transport .run-group").forEach((group) => {
    const visible = [...group.querySelectorAll("button")].filter((button) => !button.hidden);
    group.hidden = visible.length === 0;
    group.classList.toggle("single", visible.length !== 2);
    group.classList.toggle("pair", visible.length === 2);
  });
}

function placeSettleButton() {
  const settle = document.getElementById("settle");
  const primary = document.getElementById("runPrimary");
  const reset = document.getElementById("runReset");
  if (!settle || !primary || !reset) return;
  if (simPhase === "initial" || simPhase === "loading") primary.prepend(settle);
  else reset.prepend(settle);
}

function formatWallTime(ms: number) {
  const seconds = Math.max(0, ms) / 1000;
  if (seconds < 60) return `${seconds.toFixed(1)} s`;
  const minutes = Math.floor(seconds / 60);
  const remain = seconds - minutes * 60;
  return `${minutes}:${remain.toFixed(1).padStart(4, "0")}`;
}

function clockWallMs(clock: PhaseClock) {
  if (clock.wallAnchor === null) return clock.wallMs;
  return clock.wallMs + (performance.now() - clock.wallAnchor);
}

function pauseClock(clock: PhaseClock) {
  if (clock.wallAnchor !== null) {
    clock.wallMs += performance.now() - clock.wallAnchor;
    clock.wallAnchor = null;
  }
  clock.active = false;
}

function startClock(clock: PhaseClock, simTargetS: number | null) {
  clock.simElapsedS = 0;
  clock.simTargetS = simTargetS;
  clock.wallMs = 0;
  clock.wallAnchor = performance.now();
  clock.active = true;
  clock.done = false;
}

function dispenseTargetS(cycles: number) {
  const speed = (params.motorSpeedRpm * 2 * Math.PI) / 60;
  const indexAngle = (params.indexAngleDeg * Math.PI) / 180;
  if (!(speed > 0)) return null;
  return cycles * (indexAngle / speed + params.pauseBetweenIndexesS) + 0.5;
}

function formatClock(clock: PhaseClock) {
  if (!clock.done && !clock.active && clock.wallMs === 0 && clock.simElapsedS === 0) return "—";
  const sim = clock.simTargetS !== null && !clock.done
    ? `${clock.simElapsedS.toFixed(3)} / ${clock.simTargetS.toFixed(3)} s sim`
    : `${clock.simElapsedS.toFixed(3)} s sim`;
  return `${sim} · ${formatWallTime(clockWallMs(clock))} wall`;
}

function clockProgress(clock: PhaseClock) {
  if (clock.simTargetS === null || clock.simTargetS <= 0) return clock.done ? 100 : 0;
  return Math.max(0, Math.min(100, (clock.simElapsedS / clock.simTargetS) * 100));
}

function renderRunTimer() {
  const settleRow = document.getElementById("settleTimerRow");
  const dispenseRow = document.getElementById("dispenseTimerRow");
  const settleValue = document.getElementById("settleTimer");
  const dispenseValue = document.getElementById("dispenseTimer");
  const settleBar = document.getElementById("settleTimerBar");
  const dispenseBar = document.getElementById("dispenseTimerBar");
  if (settleValue) settleValue.textContent = formatClock(settleClock);
  if (dispenseValue) dispenseValue.textContent = formatClock(dispenseClock);
  if (settleBar) settleBar.style.width = `${clockProgress(settleClock).toFixed(1)}%`;
  if (dispenseBar) dispenseBar.style.width = `${clockProgress(dispenseClock).toFixed(1)}%`;
  settleRow?.classList.toggle("active", settleClock.active);
  settleRow?.classList.toggle("done", settleClock.done);
  dispenseRow?.classList.toggle("active", dispenseClock.active);
  dispenseRow?.classList.toggle("done", dispenseClock.done);
}

function syncTimerTick() {
  const running = settleClock.active || dispenseClock.active;
  if (running && timerTick === null) {
    timerTick = window.setInterval(renderRunTimer, 200);
  } else if (!running && timerTick !== null) {
    window.clearInterval(timerTick);
    timerTick = null;
  }
}

function resetRunTimers() {
  settleClock = emptyClock();
  dispenseClock = emptyClock();
  lastTrackedPhase = simPhase;
  lastRotationStartS = null;
  renderRunTimer();
  syncTimerTick();
}

function updateRunTimers(snapshot: { timeS: number; rotationStartS?: number | null; phase: SimPhase }, paused: boolean) {
  const phase = snapshot.phase;
  const running = !paused && (phase === "settling" || phase === "rotating");
  const rotationStartS = snapshot.rotationStartS ?? null;

  if (phase === "initial" || phase === "loading") {
    resetRunTimers();
    lastTrackedPhase = phase;
    return;
  }

  if (phase === "settling" && lastTrackedPhase !== "settling") {
    startClock(settleClock, params.settleTimeS);
    dispenseClock = emptyClock();
  }
  if (phase === "rotating" && (lastTrackedPhase !== "rotating" || rotationStartS !== lastRotationStartS)) {
    startClock(dispenseClock, dispenseTargetS(requestedDispenseCycles));
  }
  if (phase === "settled" && (lastTrackedPhase === "settling" || settleClock.active)) {
    settleClock.simElapsedS = snapshot.timeS;
    settleClock.done = true;
    pauseClock(settleClock);
  }
  if (phase === "finished" && (lastTrackedPhase === "rotating" || dispenseClock.active)) {
    const start = snapshot.rotationStartS ?? 0;
    dispenseClock.simElapsedS = Math.max(0, snapshot.timeS - start);
    dispenseClock.done = true;
    pauseClock(dispenseClock);
  }
  if (phase === "settled") {
    dispenseClock = emptyClock();
  }

  if (phase === "settling") {
    settleClock.simElapsedS = snapshot.timeS;
    settleClock.simTargetS = params.settleTimeS;
  }
  if (phase === "rotating" || phase === "finished") {
    const start = snapshot.rotationStartS ?? 0;
    dispenseClock.simElapsedS = Math.max(0, snapshot.timeS - start);
  }

  if (running && phase === "settling") {
    if (settleClock.wallAnchor === null) settleClock.wallAnchor = performance.now();
    settleClock.active = true;
  } else if (settleClock.active) {
    pauseClock(settleClock);
  }
  if (running && phase === "rotating") {
    if (dispenseClock.wallAnchor === null) dispenseClock.wallAnchor = performance.now();
    dispenseClock.active = true;
  } else if (dispenseClock.active) {
    pauseClock(dispenseClock);
  }

  lastTrackedPhase = phase;
  lastRotationStartS = rotationStartS;
  renderRunTimer();
  syncTimerTick();
}

function updateTransportState() {
  if (!document.getElementById("settle")) return;
  const running = !simPaused && (simPhase === "settling" || simPhase === "rotating");
  const canSettle = simPhase === "initial" || simPhase === "settled" || simPhase === "finished";
  const canDispense = simPhase === "settled" || simPhase === "finished";
  const canResume = simPaused && (simPhase === "settling" || simPhase === "rotating");
  const canPause = running;
  const canStep = simPaused && (simPhase === "settling" || simPhase === "rotating");
  const canResetSettled = hasSettledState && simPhase !== "loading" && simPhase !== "settled";
  const canResetStart = simPhase !== "loading" && simPhase !== "initial";

  placeSettleButton();
  const settleButton = document.getElementById("settle");
  if (settleButton) settleButton.textContent = simPhase === "initial" ? "Settle pellets" : "Settle again";
  setControl("settle", canSettle, simPhase === "initial" ? "Let the pellets fall and come to rest." : "Settle the pellets again from their starting positions.", simPhase === "initial");
  setControl("once", canDispense, simPhase === "initial" || simPhase === "settling" ? "Available after the pellets have settled." : "Rotate the rotor through one index.", simPhase === "settled" || simPhase === "finished");
  setControl("continuous", canDispense, simPhase === "initial" || simPhase === "settling" ? "Available after the pellets have settled." : `Rotate through all ${params.indexes} reward cycles.`);
  setControl("play", canResume, canResume ? "Continue the paused simulation." : "Available while a simulation is paused.", canResume);
  setControl("pause", canPause, canPause ? "Pause the running simulation." : "Available while the simulation is running.", canPause);
  setControl("step", canStep, canStep ? "Advance the paused simulation by one physics step." : "Available while the simulation is paused and unfinished.");
  setControl("resetSettled", canResetSettled, canResetSettled ? "Return the pellets and rotor to the saved settled state." : "Available after the pellets have left the settled state.");
  setControl("reset", canResetStart, "Return to the initial pellet placement, before settling.");
  syncTransportGroups();

  const hint = document.getElementById("transportHint");
  if (!hint) return;
  let text = "";
  let hintText = "";
  if (simPhase === "loading") {
    text = "Loading…";
    hintText = "Loading the model…";
  } else if (simPhase === "initial") {
    text = "Ready";
    hintText = "Next: settle the pellets so they come to rest before dispensing.";
  } else if (simPhase === "settling" && running) {
    text = "Settling";
    hintText = "Settling the pellets. Dispensing becomes available when settling finishes.";
  } else if (simPhase === "settling") {
    text = "Paused";
    hintText = "Settling is paused. Resume to continue, or single-step one physics step.";
  } else if (simPhase === "settled") {
    text = "Settled";
    hintText = "Pellets are settled. Dispense once or dispense all cycles.";
  } else if (simPhase === "rotating" && running) {
    text = "Dispensing";
    hintText = "Dispensing. Pause to stop the rotor motion.";
  } else if (simPhase === "rotating") {
    text = "Paused";
    hintText = "Dispensing is paused. Resume to continue, or single-step one physics step.";
  } else if (simPhase === "finished") {
    text = "Finished";
    hintText = "Dispensing finished. Dispense again from the settled state, or reset.";
  }
  hint.textContent = hintText;
  const tone = simPhase === "finished" ? "success" : simPhase === "settling" || simPhase === "rotating" ? "warning" : "neutral";
  if (text) setStatus(text, tone);
  updateAuxiliaryButtons();
}

function renderTransport() {
  const transport = document.getElementById("transport")!;
  transport.innerHTML = `
    <p id="transportHint" class="sr-only" aria-live="polite">Loading the model…</p>
    <label class="speed-field">Speed
      <select id="speed" aria-label="Simulation speed"><option value="max">Maximum speed</option><option value="realtime">Real time</option></select>
    </label>
    <div class="run-group" id="runPrimary">
      <button id="settle">Settle pellets</button>
      <button id="once">Dispense once</button>
      <button id="play">Resume</button>
      <button id="pause">Pause</button>
    </div>
    <div class="run-group" id="runSecondary">
      <button id="continuous">Dispense all cycles</button>
      <button id="step">Single step</button>
    </div>
    <div class="run-group" id="runReset">
      <button id="resetSettled">Reset to settled</button>
      <button id="reset">Reset to start</button>
    </div>
    <div class="run-timer" id="runTimer" aria-live="polite">
      <div class="run-timer-row" id="settleTimerRow">
        <span class="label">Settling</span>
        <span class="value" id="settleTimer">—</span>
        <div class="run-timer-bar" aria-hidden="true"><span id="settleTimerBar"></span></div>
      </div>
      <div class="run-timer-row" id="dispenseTimerRow">
        <span class="label">Dispense</span>
        <span class="value" id="dispenseTimer">—</span>
        <div class="run-timer-bar" aria-hidden="true"><span id="dispenseTimerBar"></span></div>
      </div>
    </div>
  `;
  updateTransportState();
  renderRunTimer();
  const send = (id: string, message: unknown) => document.getElementById(id)!.addEventListener("click", () => worker.postMessage(message));
  send("settle", { type: "settle" });
  send("play", { type: "play" });
  send("pause", { type: "pause" });
  send("step", { type: "step" });
  document.getElementById("once")!.addEventListener("click", () => {
    requestedDispenseCycles = 1;
    worker.postMessage({ type: "dispenseOnce" });
  });
  document.getElementById("continuous")!.addEventListener("click", () => {
    readParamsFromForm();
    requestedDispenseCycles = params.indexes;
    worker.postMessage({ type: "continuous", cycles: params.indexes });
  });
  send("resetSettled", { type: "reset", toSettled: true });
  send("reset", { type: "reset" });
  document.getElementById("speed")!.addEventListener("change", (event) => worker.postMessage({ type: "speed", mode: (event.target as HTMLSelectElement).value }));

  viewTools.innerHTML = `
    <div class="tool-row">
      <label><input type="checkbox" id="showHopper" checked> Hopper</label>
      <label><input type="checkbox" id="showRotor" checked> Drum</label>
      <label><input type="checkbox" id="showColliders"> Colliders</label>
      <label><input type="checkbox" id="showOutlets" checked> Outlets</label>
      <label><input type="checkbox" id="showLoads" checked> Heatmap</label>
      <label><input type="checkbox" id="clip"> Section</label>
    </div>
    <div class="tool-row">
      <span id="heatControls" class="legend">
        <select id="heatSource" aria-label="Heatmap contacts">
          <option value="both">Pellets and debris</option>
          <option value="pellet">Pellets</option>
          <option value="debris">Debris</option>
        </select>
        <label>Threshold <input type="range" id="heatThreshold" min="0" max="100" step="1" value="0" aria-label="Heatmap threshold"> <span id="heatThresholdValue">0%</span></label>
      </span>
      <label>Section z <input type="range" id="clipZ" min="-31" max="29" step="0.1" value="0" aria-label="Section position, mm"> mm</label>
    </div>
  `;
  const viewAdjust = document.getElementById("viewAdjust");
  if (viewAdjust) {
    viewAdjust.innerHTML = `
      <label>Opacity <input type="range" id="hopperOpacity" min="8" max="90" step="1" value="${Math.round(hopperOpacity * 100)}" aria-label="Hopper opacity"> <span id="hopperOpacityValue">${Math.round(hopperOpacity * 100)}%</span></label>
    `;
  }
  const toggle = (id: string, fn: (checked: boolean) => void) =>
    document.getElementById(id)!.addEventListener("change", (event) => fn((event.target as HTMLInputElement).checked));
  toggle("showHopper", (checked) => { if (hopperMesh) hopperMesh.visible = checked; });
  toggle("showRotor", (checked) => { if (rotorMesh) rotorMesh.visible = checked; });
  toggle("showColliders", (checked) => {
    rotorColliderGroup.visible = checked;
    if (hopperMesh) (hopperMesh.material as THREE.MeshStandardMaterial).wireframe = checked;
    showParticleColliders = checked;
    buildParticles();
  });
  toggle("showOutlets", (checked) => { outletGroup.visible = checked; });
  toggle("showLoads", () => drawFrictionHeatmap());
  document.getElementById("heatSource")!.addEventListener("change", () => drawFrictionHeatmap());
  document.getElementById("heatThreshold")!.addEventListener("input", () => drawFrictionHeatmap());
  toggle("clip", (checked) => {
    clipping = checked;
    applyClipping();
    const clipRow = document.getElementById("clipZ")?.closest("label");
    if (clipRow) clipRow.hidden = !checked;
  });
  const clipRow = document.getElementById("clipZ")?.closest("label");
  if (clipRow) clipRow.hidden = true;
  document.getElementById("clipZ")!.addEventListener("input", (event) => {
    clipPlane.constant = Number((event.target as HTMLInputElement).value) / 1000;
  });
  document.getElementById("hopperOpacity")!.addEventListener("input", (event) => {
    const value = Number((event.target as HTMLInputElement).value);
    applyHopperOpacity(value / 100);
    const label = document.getElementById("hopperOpacityValue");
    if (label) label.textContent = `${value}%`;
  });
  document.getElementById("viewReset")!.addEventListener("click", resetViewer);
  rotorColliderGroup.visible = false;
}

function renderRight() {
  right.innerHTML = `
    <div class="results-head"><h2>Run results</h2></div>
    <div class="metric-grid" id="headlineMetrics">
      <div class="metric-tile"><span class="value" id="metricRewards">—</span><span class="label">Successful rewards</span></div>
      <div class="metric-tile"><span class="value" id="metricStalls">—</span><span class="label" id="metricStallsLabel">Motor stalls</span></div>
      <div class="metric-tile"><span class="value" id="metricTorqueStall">—</span><span class="label">Torque-limited stall (unvalidated)</span></div>
      <div class="metric-tile"><span class="value" id="metricObstruction">—</span><span class="label">Geometric obstruction</span></div>
      <div class="metric-tile"><span class="value" id="metricUnresolved">—</span><span class="label">Unresolved contacts</span></div>
      <div class="metric-tile"><span class="value" id="metricPeak">—</span><span class="label">Peak contact resistance (unvalidated)</span></div>
      <div class="metric-tile"><span class="value" id="metricClearance">—</span><span class="label">Debris clearance</span></div>
    </div>
    <div class="readout" id="motorReadout"></div>
    <div class="util-bar" aria-hidden="true"><span id="torqueUtilBar"></span></div>
    <p class="note" id="torqueUtilLabel">Motor drive torque utilization appears during a run.</p>
    <p class="note" id="torqueValidationNote">Motor resistance and torque predictions are unvalidated. They have not been compared with measurements on a printed dispenser.</p>
    <div class="status-card" id="penetrationCard">
      <strong>Rapier-reported penetration</strong>
      <span id="penetrationText">No penetration sample yet.</span>
    </div>
    <details open><summary>Dispense cycles</summary><div class="body"><div id="cycles"></div><div id="singulation"></div></div></details>
    <details open><summary>Debris outcomes</summary><div class="body"><div id="debrisOutcomes"></div></div></details>
    <details open id="heuristicResistanceSection"><summary>Confinement</summary><div class="body"><div id="heuristicResistance"></div></div></details>
    <details><summary>Inspect recorded sample</summary><div class="body">
      <div class="buttons">
        <button type="button" id="inspectPeak">Inspect peak resistance</button>
        <button type="button" id="returnLive">Return to live view</button>
      </div>
      <p class="note" id="inspectNote">Select a resistance peak to jump to its recorded sample. 3D inspection uses recorded poses only.</p>
    </div></details>
    <details><summary>Live results</summary><div class="body">
      <div class="metrics" id="metrics"></div>
    </div></details>
    <details><summary>Exports</summary><div class="body">
      <div class="buttons"><button id="exportCsv">Export CSV metrics</button><button id="exportResults">Export results JSON</button></div>
    </div></details>
    <details><summary>Run summary</summary><div class="body"><pre id="summary">No completed run yet.</pre></div></details>
  `;
  document.getElementById("exportCsv")!.addEventListener("click", () => worker.postMessage({ type: "exportCsv" }));
  document.getElementById("exportResults")!.addEventListener("click", () => worker.postMessage({ type: "exportCsv" }));
  document.querySelectorAll("input[name=plotAxis]").forEach((input) => input.addEventListener("change", () => drawPlot()));
  document.getElementById("showThresholds")?.addEventListener("change", () => drawPlot());
  document.getElementById("inspectPeak")?.addEventListener("click", () => inspectPeakResistance());
  document.getElementById("returnLive")?.addEventListener("click", () => returnToLiveView());
  document.addEventListener("click", (event) => {
    const id = (event.target as HTMLElement).id;
    if (id === "exportResults") pendingExport = "results";
    if (id === "exportCsv") pendingExport = "csv";
  });
}
let pendingExport = "csv";

function motorAvailableTorqueNm() {
  const commandedSpeed = (params.motorSpeedRpm * 2 * Math.PI) / 60;
  const controllerTorque = params.controllerKp * 0.35 + params.controllerKd * commandedSpeed;
  return Math.max(0, Math.min(Math.max(0, params.torqueLimitNm), controllerTorque));
}

function thresholdsVisible() {
  return (document.getElementById("showThresholds") as HTMLInputElement | null)?.checked ?? true;
}

let cursorSample: any = null;
let inspectingRecordedFrame = false;
let lastLiveParticles: Float32Array | number[] | null = null;
let lastLiveRotor: number[] | null = null;
let recordedFrames: { timeS: number; rotor: number[]; particles: number[] }[] = [];
let pendingInspectTimeS: number | null = null;

function sampleReadout(sample: any) {
  if (!sample) return "Move across a chart to inspect a recorded sample.";
  const lag = Math.abs((sample.commandedAngleDeg ?? sample.rotorAngleDeg) - sample.rotorAngleDeg);
  const speed = Math.abs(sample.angularVelocityRadS ?? 0) * 60 / (2 * Math.PI);
  return `t ${sample.timeS.toFixed(3)} s · angle ${sample.rotorAngleDeg.toFixed(1)}° · drive ${(Math.abs(sample.motorTorqueNm) * 1e6).toFixed(1)} µN·m · resistance ${(Math.abs(sample.contactResistanceTorqueNm) * 1e6).toFixed(1)} µN·m · lag ${lag.toFixed(2)}° · speed ${speed.toFixed(2)} rpm`;
}

function setCursorSample(sample: any) {
  cursorSample = sample;
  const readout = document.getElementById("cursorReadout");
  if (readout) readout.textContent = sampleReadout(sample);
}

function nearestSample(value: number, key: "timeS" | "rotorAngleDeg") {
  if (!latestTorque.length) return null;
  let nearest = latestTorque[0];
  for (const sample of latestTorque) {
    if (Math.abs(sample[key] - value) < Math.abs(nearest[key] - value)) nearest = sample;
  }
  return nearest;
}

function drawCursorOverlay(
  ctx: CanvasRenderingContext2D,
  w: number,
  h: number,
  axis: string,
  layout?: { left: number; right: number; minX: number; maxX: number; plotW: number },
) {
  if (!cursorSample) return;
  if (axis === "polar" || !layout) return;
  const xValue = axis === "angle" ? cursorSample.rotorAngleDeg : cursorSample.timeS;
  const x = layout.left + ((xValue - layout.minX) / Math.max(1e-12, layout.maxX - layout.minX)) * layout.plotW;
  ctx.save();
  ctx.strokeStyle = "#c9a15b";
  ctx.lineWidth = 1;
  ctx.setLineDash([3, 3]);
  ctx.beginPath();
  ctx.moveTo(x, 2);
  ctx.lineTo(x, h - 16);
  ctx.stroke();
  ctx.restore();
}

function returnToLiveView() {
  inspectingRecordedFrame = false;
  pendingInspectTimeS = null;
  if (lastLiveParticles && lastLiveRotor) applyParticleState(lastLiveParticles, lastLiveRotor);
  const note = document.getElementById("inspectNote");
  if (note) note.textContent = "Returned to the live or current paused state.";
}

function seekRecordedFrame(timeS: number) {
  if (!recordedFrames.length) return false;
  let nearest = recordedFrames[0];
  for (const frame of recordedFrames) {
    if (Math.abs(frame.timeS - timeS) < Math.abs(nearest.timeS - timeS)) nearest = frame;
  }
  inspectingRecordedFrame = true;
  applyParticleState(nearest.particles, nearest.rotor);
  const note = document.getElementById("inspectNote");
  if (note) note.textContent = `Showing recorded pose at ${nearest.timeS.toFixed(3)} s. The running experiment was not changed.`;
  return true;
}

function inspectSample(sample: any, seek3d: boolean) {
  if (!sample) return;
  setCursorSample(sample);
  drawPlot();
  if (!seek3d) return;
  if (!simPaused) {
    const note = document.getElementById("inspectNote");
    if (note) note.textContent = "Pause the simulation before inspecting a recorded 3D pose.";
    return;
  }
  pendingInspectTimeS = sample.timeS;
  worker.postMessage({ type: "replay" });
}

function inspectPeakResistance() {
  if (latestTorque.length < 1) {
    setStatus("No samples", "warning");
    return;
  }
  let peak = latestTorque[0];
  for (const sample of latestTorque) {
    if (Math.abs(sample.contactResistanceTorqueNm) > Math.abs(peak.contactResistanceTorqueNm)) peak = sample;
  }
  inspectSample(peak, true);
}

function drawPlot() {
  const canvas = document.getElementById("plot") as HTMLCanvasElement | null;
  if (!canvas) return;
  const rect = canvas.getBoundingClientRect();
  const w = Math.max(200, Math.round(rect.width));
  const h = Math.max(120, Math.round(rect.height));
  const dpr = window.devicePixelRatio || 1;
  const pixelWidth = Math.round(w * dpr);
  const pixelHeight = Math.round(h * dpr);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  const ctx = canvas.getContext("2d")!;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const samples = latestTorque;
  if (samples.length < 2) {
    ctx.fillStyle = "#8a8a8a";
    ctx.font = "13px sans-serif";
    ctx.fillText("Torque samples appear during the run", 16, h / 2);
    return;
  }
  const axis = (document.querySelector("input[name=plotAxis]:checked") as HTMLInputElement | null)?.value ?? "time";
  const availableTorque = motorAvailableTorqueNm();
  const showThresholds = thresholdsVisible();
  const availableLegend = document.getElementById("availableTorqueLegend");
  if (availableLegend) availableLegend.hidden = !showThresholds;
  const lagSamples = samples.map((sample) => ({
    ...sample,
    motorLagDeg: Math.abs((sample.commandedAngleDeg ?? sample.rotorAngleDeg) - sample.rotorAngleDeg),
    motorSpeedRpm: Math.abs(sample.angularVelocityRadS ?? 0) * 60 / (2 * Math.PI),
  }));
  if (axis === "polar") {
    const polarSamples = lagSamples.map((sample) => ({ ...sample, debrisClearancePercent: debrisClearancePercent(sample.timeS) }));
    drawPolarTorque(ctx, w, h, polarSamples);
    drawCursorOverlay(ctx, w, h, axis);
    return;
  }
  const xKey = axis === "angle" ? "rotorAngleDeg" : "timeS";
  const xs = samples.map((s) => s[xKey] as number);
  const minX = Math.min(...xs), maxX = Math.max(...xs);
  const left = 72;
  const right = 70;
  const top = 2;
  const bottom = 22;
  const titleH = 14;
  const gap = 8;
  const plotW = Math.max(1, w - left - right);
  const panelCount = 3;
  const panelH = Math.max(1, (h - top - bottom - titleH * panelCount - gap * (panelCount - 1)) / panelCount);
  const torqueTitleTop = top;
  const torqueTop = torqueTitleTop + titleH;
  const X = (x: number) => left + ((x - minX) / Math.max(1e-12, maxX - minX)) * plotW;
  const xTicks = Math.max(2, Math.min(8, Math.floor(plotW / 110)));

  const torqueSeries = [
    { key: "motorTorqueNm", color: "#55b9e6" },
    { key: "contactResistanceTorqueNm", color: "#ffa44a" },
  ];

  ctx.font = "11px sans-serif";
  ctx.lineWidth = 1;
  {
    const panel = { top: torqueTop };
    const values = torqueSeries.flatMap((series) => samples.map((s) => Math.abs(s[series.key] as number)));
    const minY = 0;
    let maxY = Math.max(...values, 0, showThresholds ? availableTorque : 0);
    if (maxY - minY < 1e-12) maxY = minY + 1e-9;
    const margin = (maxY - minY) * 0.06;
    maxY += margin;
    const Y = (y: number) => panel.top + (1 - (y - minY) / (maxY - minY)) * panelH;

    ctx.fillStyle = "#55b9e6";
    ctx.textAlign = "left";
    ctx.fillText("Motor drive torque", left, torqueTitleTop + 11);
    const motorLabelWidth = ctx.measureText("Motor drive torque").width;
    ctx.fillStyle = "#8a8a8a";
    ctx.fillText(" and ", left + motorLabelWidth, torqueTitleTop + 11);
    const andWidth = ctx.measureText(" and ").width;
    ctx.fillStyle = "#ffa44a";
    ctx.fillText("contact resistance magnitude, µN·m", left + motorLabelWidth + andWidth, torqueTitleTop + 11);

    const yTicks = 2;
    for (let i = 0; i <= yTicks; i++) {
      const value = minY + ((maxY - minY) * i) / yTicks;
      const y = Y(value);
      ctx.strokeStyle = "#242424";
      ctx.beginPath();
      ctx.moveTo(left, y);
      ctx.lineTo(w - right, y);
      ctx.stroke();
      ctx.fillStyle = "#8a8a8a";
      ctx.textAlign = "right";
      ctx.fillText((value * 1e6).toFixed(1), left - 6, y + 4);
    }
    for (let i = 0; i <= xTicks; i++) {
      const value = minX + ((maxX - minX) * i) / xTicks;
      const x = X(value);
      ctx.strokeStyle = "#242424";
      ctx.beginPath();
      ctx.moveTo(x, panel.top);
      ctx.lineTo(x, panel.top + panelH);
      ctx.stroke();
    }
    ctx.strokeStyle = "#2d2d2d";
    ctx.beginPath();
    ctx.moveTo(left, panel.top);
    ctx.lineTo(left, panel.top + panelH);
    ctx.lineTo(w - right, panel.top + panelH);
    ctx.stroke();

    for (const series of torqueSeries) {
      ctx.strokeStyle = series.color;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      samples.forEach((s, i) => {
        const x = X(xs[i]);
        const y = Y(Math.abs(s[series.key] as number));
        if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }

    ctx.save();
    ctx.strokeStyle = "#ff6b6b";
    ctx.lineWidth = 1.5;
    for (const event of latestStallEvents) {
      let nearest = 0;
      for (let i = 1; i < samples.length; i++) {
        if (Math.abs(samples[i].timeS - event.startS) < Math.abs(samples[nearest].timeS - event.startS)) nearest = i;
      }
      const stallX = samples[nearest][xKey] as number;
      if (stallX < Math.min(minX, maxX) || stallX > Math.max(minX, maxX)) continue;
      for (const series of torqueSeries) {
        ctx.beginPath();
        ctx.arc(X(stallX), Y(Math.abs(samples[nearest][series.key] as number)), 4, 0, Math.PI * 2);
        ctx.stroke();
      }
    }
    ctx.restore();

    if (showThresholds && availableTorque > 0) {
      ctx.save();
      ctx.strokeStyle = "#ff6b6b";
      ctx.lineWidth = 1.25;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      ctx.moveTo(left, Y(availableTorque));
      ctx.lineTo(w - right, Y(availableTorque));
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = "#ff6b6b";
      ctx.textAlign = "right";
      ctx.fillText(`Motor available torque ${(availableTorque * 1e6).toFixed(0)} µN·m`, w - right - 4, placeThresholdLabel(Y(availableTorque), panel.top, panelH));
      ctx.restore();
    }
  }

  const lagTitleTop = torqueTop + panelH + gap;
  const lagTop = lagTitleTop + titleH;
  const lagValues = lagSamples.map((s) => s.motorLagDeg);
  const stallLag = Math.max(0, params.stallAngleLagDeg);
  const lagMin = 0;
  let lagMax = Math.max(...lagValues, showThresholds ? stallLag : 0, 1);
  lagMax += lagMax * 0.06;
  const lagY = (value: number) => lagTop + (1 - (value - lagMin) / (lagMax - lagMin)) * panelH;
  const speedValues = lagSamples.map((s) => s.motorSpeedRpm);
  const stallSpeedRpm = 0.25 * Math.abs(params.motorSpeedRpm);
  const speedMin = 0;
  let speedMax = Math.max(...speedValues, showThresholds ? stallSpeedRpm : 0, Math.abs(params.motorSpeedRpm), 1);
  speedMax += speedMax * 0.06;
  const speedY = (value: number) => lagTop + (1 - (value - speedMin) / (speedMax - speedMin)) * panelH;

  ctx.fillStyle = "#c19bf5";
  ctx.textAlign = "left";
  ctx.fillText("Motor lag, degrees", left, lagTitleTop + 11);
  const lagLabelWidth = ctx.measureText("Motor lag, degrees").width;
  ctx.fillStyle = "#8a8a8a";
  ctx.fillText(" and ", left + lagLabelWidth, lagTitleTop + 11);
  ctx.fillStyle = "#4cd8df";
  ctx.fillText("drum speed, rpm", left + lagLabelWidth + ctx.measureText(" and ").width, lagTitleTop + 11);
  for (let i = 0; i <= 2; i++) {
    const value = lagMin + ((lagMax - lagMin) * i) / 2;
    const y = lagY(value);
    ctx.strokeStyle = "#242424";
    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(w - right, y);
    ctx.stroke();
    ctx.fillStyle = "#c19bf5";
    ctx.textAlign = "right";
    ctx.fillText(`${value.toFixed(1)}°`, left - 6, y + 4);

    const speedValue = speedMin + ((speedMax - speedMin) * i) / 2;
    ctx.fillStyle = "#4cd8df";
    ctx.textAlign = "left";
    ctx.fillText(speedValue.toFixed(1), w - right + 6, y + 4);
  }
  for (let i = 0; i <= xTicks; i++) {
    const value = minX + ((maxX - minX) * i) / xTicks;
    const x = X(value);
    ctx.strokeStyle = "#242424";
    ctx.beginPath();
    ctx.moveTo(x, lagTop);
    ctx.lineTo(x, lagTop + panelH);
    ctx.stroke();
  }
  ctx.strokeStyle = "#2d2d2d";
  ctx.beginPath();
  ctx.moveTo(left, lagTop);
  ctx.lineTo(left, lagTop + panelH);
  ctx.lineTo(w - right, lagTop + panelH);
  ctx.stroke();

  ctx.strokeStyle = "#c19bf5";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  lagSamples.forEach((s, i) => {
    const x = X(s[xKey] as number);
    const y = lagY(s.motorLagDeg);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  });
  ctx.stroke();

  ctx.strokeStyle = "#4cd8df";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  lagSamples.forEach((s, i) => {
    const x = X(s[xKey] as number);
    const y = speedY(s.motorSpeedRpm);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  });
  ctx.stroke();

  if (showThresholds && stallSpeedRpm > 0) {
    ctx.save();
    ctx.strokeStyle = "#4cd8df";
    ctx.lineWidth = 1.1;
    ctx.setLineDash([3, 4]);
    ctx.beginPath();
    ctx.moveTo(left, speedY(stallSpeedRpm));
    ctx.lineTo(w - right, speedY(stallSpeedRpm));
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = "#4cd8df";
    ctx.textAlign = "left";
    ctx.fillText(`Stall speed ${stallSpeedRpm.toFixed(2)} rpm`, left + 4, placeThresholdLabel(speedY(stallSpeedRpm), lagTop, panelH));
    ctx.restore();
  }

  if (showThresholds && stallLag > 0) {
    ctx.save();
    ctx.strokeStyle = "#ff6b6b";
    ctx.lineWidth = 1.25;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    ctx.moveTo(left, lagY(stallLag));
    ctx.lineTo(w - right, lagY(stallLag));
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = "#ff6b6b";
    ctx.textAlign = "right";
    ctx.fillText(`Stall lag ${stallLag.toFixed(0)}°`, w - right - 4, placeThresholdLabel(lagY(stallLag), lagTop, panelH));
    ctx.restore();
  }

  ctx.save();
  ctx.strokeStyle = "#ff6b6b";
  ctx.lineWidth = 1.5;
  for (const event of latestStallEvents) {
    let nearest = 0;
    for (let i = 1; i < lagSamples.length; i++) {
      if (Math.abs(lagSamples[i].timeS - event.startS) < Math.abs(lagSamples[nearest].timeS - event.startS)) nearest = i;
    }
    const stallX = lagSamples[nearest][xKey] as number;
    ctx.beginPath();
    ctx.arc(X(stallX), lagY(lagSamples[nearest].motorLagDeg), 4, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(X(stallX), speedY(lagSamples[nearest].motorSpeedRpm), 4, 0, Math.PI * 2);
    ctx.stroke();
  }
  ctx.restore();

  const debrisTitleTop = lagTop + panelH + gap;
  const debrisTop = debrisTitleTop + titleH;
  const debrisY = (percent: number) => debrisTop + (1 - percent / 100) * panelH;
  ctx.fillStyle = "#4bd7a0";
  ctx.textAlign = "left";
  ctx.fillText("Debris clearance, % of debris", left, debrisTitleTop + 11);
  for (const percent of [0, 50, 100]) {
    const y = debrisY(percent);
    ctx.strokeStyle = "#242424";
    ctx.beginPath();
    ctx.moveTo(left, y);
    ctx.lineTo(w - right, y);
    ctx.stroke();
    ctx.fillStyle = "#8a8a8a";
    ctx.textAlign = "right";
    ctx.fillText(`${percent}%`, left - 6, y + 4);
  }
  for (let i = 0; i <= xTicks; i++) {
    const value = minX + ((maxX - minX) * i) / xTicks;
    const x = X(value);
    ctx.strokeStyle = "#242424";
    ctx.beginPath();
    ctx.moveTo(x, debrisTop);
    ctx.lineTo(x, debrisTop + panelH);
    ctx.stroke();
  }
  ctx.strokeStyle = "#2d2d2d";
  ctx.beginPath();
  ctx.moveTo(left, debrisTop);
  ctx.lineTo(left, debrisTop + panelH);
  ctx.lineTo(w - right, debrisTop + panelH);
  ctx.stroke();

  if (debrisTotal <= 0) {
    ctx.fillStyle = "#8a8a8a";
    ctx.textAlign = "center";
    ctx.fillText("No debris in this run", left + plotW / 2, debrisTop + panelH / 2 + 4);
  } else {
    ctx.strokeStyle = "#4bd7a0";
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    let previous = debrisClearancePercent(samples[0].timeS);
    ctx.moveTo(X(samples[0][xKey] as number), debrisY(previous));
    for (let i = 1; i < samples.length; i++) {
      const percent = debrisClearancePercent(samples[i].timeS);
      const x = X(samples[i][xKey] as number);
      ctx.lineTo(x, debrisY(previous));
      if (percent !== previous) ctx.lineTo(x, debrisY(percent));
      previous = percent;
    }
    ctx.lineTo(X(samples[samples.length - 1][xKey] as number), debrisY(previous));
    ctx.stroke();
    ctx.fillStyle = "#4bd7a0";
    ctx.textAlign = "right";
    ctx.fillText(`${previous.toFixed(1)}% (${Math.round((previous / 100) * debrisTotal)} of ${debrisTotal})`, w - right - 4, debrisTitleTop + 11);
  }

  for (let i = 0; i <= xTicks; i++) {
    const value = minX + ((maxX - minX) * i) / xTicks;
    const x = X(value);
    ctx.fillStyle = "#8a8a8a";
    ctx.textAlign = i === 0 ? "left" : i === xTicks ? "right" : "center";
    ctx.fillText(axis === "angle" ? `${value.toFixed(1)}°` : `${value.toFixed(2)} s`, x, h - 7);
  }
  drawCursorOverlay(ctx, w, h, axis, { left, right, minX, maxX, plotW });
  ctx.textAlign = "left";
}

function drawPolarTorque(
  ctx: CanvasRenderingContext2D,
  w: number,
  h: number,
  samples: any[],
) {
  const availableTorque = motorAvailableTorqueNm();
  const showThresholds = thresholdsVisible();
  const stallLag = Math.max(0, params.stallAngleLagDeg);
  const stallSpeedRpm = 0.25 * Math.abs(params.motorSpeedRpm);
  const torqueMax = Math.max(
    showThresholds ? availableTorque : 0,
    ...samples.map((s) => Math.abs(s.motorTorqueNm)),
    ...samples.map((s) => Math.abs(s.contactResistanceTorqueNm)),
    1e-12,
  ) * 1.06;
  const lagMax = Math.max(showThresholds ? stallLag : 0, ...samples.map((s) => s.motorLagDeg as number), 1) * 1.06;
  const speedMax = Math.max(showThresholds ? stallSpeedRpm : 0, Math.abs(params.motorSpeedRpm), ...samples.map((s) => s.motorSpeedRpm as number), 1) * 1.06;

  type PolarSeries = {
    color: string;
    value: (sample: any) => number;
    max: number;
    threshold: number;
    thresholdColor: string;
    tick: (value: number) => string;
  };
  const panels: { title: { text: string; color: string }[]; kind: string; series: PolarSeries[] }[] = [
    {
      kind: "torque",
      title: [
        { text: "Motor drive torque", color: "#55b9e6" },
        { text: " and ", color: "#8a8a8a" },
        { text: "contact resistance, µN·m", color: "#ffa44a" },
      ],
      series: [
        { color: "#55b9e6", value: (s) => Math.abs(s.motorTorqueNm), max: torqueMax, threshold: availableTorque, thresholdColor: "#ff6b6b", tick: (v) => (v * 1e6).toFixed(1) },
        { color: "#ffa44a", value: (s) => Math.abs(s.contactResistanceTorqueNm), max: torqueMax, threshold: 0, thresholdColor: "#ff6b6b", tick: (v) => (v * 1e6).toFixed(1) },
      ],
    },
    {
      kind: "motion",
      title: [
        { text: "Motor lag, degrees", color: "#c19bf5" },
        { text: " and ", color: "#8a8a8a" },
        { text: "drum speed, rpm", color: "#4cd8df" },
      ],
      series: [
        { color: "#c19bf5", value: (s) => s.motorLagDeg, max: lagMax, threshold: stallLag, thresholdColor: "#ff6b6b", tick: (v) => `${v.toFixed(1)}°` },
        { color: "#4cd8df", value: (s) => s.motorSpeedRpm, max: speedMax, threshold: stallSpeedRpm, thresholdColor: "#4cd8df", tick: (v) => v.toFixed(1) },
      ],
    },
    {
      kind: "percent",
      title: [{ text: "Debris clearance, % of debris", color: "#4bd7a0" }],
      series: [
        { color: "#4bd7a0", value: (s) => s.debrisClearancePercent, max: 100, threshold: 0, thresholdColor: "#ff6b6b", tick: (v) => `${v.toFixed(0)}%` },
      ],
    },
  ];
  const slotW = w / panels.length;
  ctx.font = "11px sans-serif";
  ctx.lineWidth = 1;

  panels.forEach((panel, index) => {
    const cx = slotW * index + slotW / 2;
    const cy = h / 2 + 8;
    const outer = Math.max(20, Math.min(slotW / 2 - 42, h / 2 - 28));
    const inner = outer * 0.18;
    const radius = (value: number, max: number) => inner + (value / Math.max(max, 1e-12)) * (outer - inner);
    const point = (angleDeg: number, value: number, max: number) => {
      const theta = (angleDeg * Math.PI) / 180;
      const r = radius(value, max);
      return [cx + r * Math.cos(theta), cy - r * Math.sin(theta)] as const;
    };

    const titleWidth = panel.title.reduce((sum, part) => sum + ctx.measureText(part.text).width, 0);
    let titleX = cx - titleWidth / 2;
    ctx.textAlign = "left";
    for (const part of panel.title) {
      ctx.fillStyle = part.color;
      ctx.fillText(part.text, titleX, 14);
      titleX += ctx.measureText(part.text).width;
    }
    if (panel.kind === "percent" && debrisTotal <= 0) {
      ctx.fillStyle = "#8a8a8a";
      ctx.textAlign = "center";
      ctx.fillText("No debris in this run", cx, cy + 4);
    }

    for (let ring = 0; ring <= 2; ring++) {
      const fraction = ring / 2;
      ctx.strokeStyle = "#242424";
      ctx.beginPath();
      ctx.arc(cx, cy, inner + fraction * (outer - inner), 0, Math.PI * 2);
      ctx.stroke();
      const y = cy - (inner + fraction * (outer - inner)) + 3;
      if (panel.kind === "motion") {
        ctx.textAlign = "right";
        ctx.fillStyle = "#c19bf5";
        ctx.fillText(panel.series[0].tick(panel.series[0].max * fraction), cx - 3, y);
        ctx.textAlign = "left";
        ctx.fillStyle = "#4cd8df";
        ctx.fillText(`${panel.series[1].tick(panel.series[1].max * fraction)} rpm`, cx + 3, y);
      } else {
        ctx.textAlign = "left";
        ctx.fillStyle = "#8a8a8a";
        ctx.fillText(panel.series[0].tick(panel.series[0].max * fraction), cx + 3, y);
      }
    }
    for (let deg = 0; deg < 360; deg += 45) {
      const theta = (deg * Math.PI) / 180;
      ctx.strokeStyle = "#242424";
      ctx.beginPath();
      ctx.moveTo(cx + inner * Math.cos(theta), cy - inner * Math.sin(theta));
      ctx.lineTo(cx + outer * Math.cos(theta), cy - outer * Math.sin(theta));
      ctx.stroke();
      ctx.fillStyle = "#8a8a8a";
      ctx.textAlign = "center";
      ctx.fillText(`${deg}°`, cx + (outer + 14) * Math.cos(theta), cy - (outer + 14) * Math.sin(theta) + 4);
    }

    for (const series of panel.series) {
      if (showThresholds && series.threshold > 0) {
        ctx.save();
        ctx.strokeStyle = series.thresholdColor;
        ctx.lineWidth = 1.25;
        ctx.setLineDash([5, 4]);
        ctx.beginPath();
        ctx.arc(cx, cy, radius(series.threshold, series.max), 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();
      }
    }

    for (const series of panel.series) {
      ctx.strokeStyle = series.color;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      let previousAngle = samples[0].rotorAngleDeg;
      samples.forEach((s, i) => {
        const [x, y] = point(s.rotorAngleDeg, series.value(s), series.max);
        if (i === 0 || Math.abs(s.rotorAngleDeg - previousAngle) > 180) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
        previousAngle = s.rotorAngleDeg;
      });
      ctx.stroke();
    }

    if (panel.kind !== "percent") {
      ctx.save();
      ctx.strokeStyle = "#ff6b6b";
      ctx.lineWidth = 1.5;
      for (const event of latestStallEvents) {
        let nearest = 0;
        for (let i = 1; i < samples.length; i++) {
          if (Math.abs(samples[i].timeS - event.startS) < Math.abs(samples[nearest].timeS - event.startS)) nearest = i;
        }
        const sample = samples[nearest];
        for (const series of panel.series) {
          const [x, y] = point(sample.rotorAngleDeg, series.value(sample), series.max);
          ctx.beginPath();
          ctx.arc(x, y, 4, 0, Math.PI * 2);
          ctx.stroke();
        }
      }
      ctx.restore();
    }
  });
  ctx.textAlign = "left";
}

function cycleClass(classification: string, stalled: boolean) {
  if (stalled) return "result-stall";
  if (classification === "single-pellet reward") return "result-ok";
  if (classification === "missed reward") return "result-miss";
  return "result-multi";
}

function cycleLabel(classification: string, stalled: boolean) {
  const label = classification === "single-pellet reward" ? "single-pellet"
    : classification === "missed reward" ? "missed"
    : classification === "multiple pellets" ? "multiple"
    : classification;
  return stalled ? `${label}, stalled` : label;
}

function placeThresholdLabel(lineY: number, plotTop: number, plotH: number) {
  const above = lineY - 4;
  if (above >= plotTop + 11) return above;
  return Math.min(plotTop + plotH - 3, lineY + 12);
}

function updateMetrics(message: any) {
  const s = message.snapshot;
  const counts = message.outletCounts;
  const metrics = document.getElementById("metrics");
  if (!metrics) return;
  const cycles = message.cycles ?? [];
  const rewards = cycles.filter((c: any) => c.classification === "single-pellet reward").length;
  const peak = Math.max(0, ...latestTorque.map((sample) => Math.abs(sample.contactResistanceTorqueNm ?? 0)), 0);
  const clearance = debrisTotal > 0 ? `${debrisClearancePercent(s.timeS).toFixed(1)}%` : "—";
  const setText = (id: string, value: string) => {
    const el = document.getElementById(id);
    if (el) el.textContent = value;
  };
  setText("metricRewards", cycles.length ? `${rewards} / ${cycles.length}` : "—");
  const obstruction = message.obstruction ?? {};
  setText("metricStalls", simPhase === "loading" || simPhase === "initial" ? "—" : String(message.stalls ?? 0));
  setText("metricStallsLabel", s.heuristicResistance ? "Modeled stalls" : "Motor stalls");
  setText("metricTorqueStall", simPhase === "loading" || simPhase === "initial" ? "—" : obstruction.torqueLimitedStall ? (s.heuristicResistance ? "Yes (modeled stall)" : "Yes") : "No");
  setText("metricObstruction", simPhase === "loading" || simPhase === "initial" ? "—" : obstruction.geometricObstruction ? "Yes" : "No");
  setText("metricUnresolved", simPhase === "loading" || simPhase === "initial" ? "—" : String(obstruction.unresolvedContacts ?? 0));
  setText("metricPeak", latestTorque.length ? `${(peak * 1e6).toFixed(1)} µN·m` : "—");
  setText("metricClearance", clearance);
  document.getElementById("metricRewards")?.parentElement?.classList.toggle("success", rewards > 0 && rewards === cycles.length);
  document.getElementById("metricStalls")?.parentElement?.classList.toggle("danger", (message.stalls ?? 0) > 0);
  document.getElementById("metricTorqueStall")?.parentElement?.classList.toggle("danger", obstruction.torqueLimitedStall === true);
  document.getElementById("metricObstruction")?.parentElement?.classList.toggle("danger", obstruction.geometricObstruction === true);
  document.getElementById("metricUnresolved")?.parentElement?.classList.toggle("danger", (obstruction.unresolvedContacts ?? 0) > 0);

  const speedRpm = (s.angularVelocityRadS * 60) / (2 * Math.PI);
  const drive = Math.abs(s.motorTorqueNm);
  const limit = Math.max(0, params.torqueLimitNm);
  const util = limit > 0 ? drive / limit : 0;
  const motorReadout = document.getElementById("motorReadout");
  if (motorReadout) {
    motorReadout.innerHTML = [
      ["Commanded angle", `${s.commandedAngleDeg.toFixed(1)}°`],
      ["Actual rotor angle", `${s.actualAngleDeg.toFixed(1)}°`],
      ["Angular velocity", `${speedRpm.toFixed(2)} rpm`],
      ["Motor drive torque (unvalidated)", `${(s.motorTorqueNm * 1e6).toFixed(1)} µN·m`],
      ["Contact resistance (unvalidated)", `${(s.contactResistanceTorqueNm * 1e6).toFixed(1)} µN·m`],
      ["Hybrid reaction torque (unvalidated)", `${((s.reactionTorqueNm ?? 0) * 1e6).toFixed(1)} µN·m`],
    ].map(([k, v]) => `<span>${k}</span><span>${v}</span>`).join("");
  }
  const bar = document.getElementById("torqueUtilBar");
  if (bar) bar.style.width = `${Math.min(100, util * 100).toFixed(1)}%`;
  setText("torqueUtilLabel", `Drive torque ${(drive * 1e6).toFixed(1)} µN·m / limit ${(limit * 1e6).toFixed(0)} µN·m (${(util * 100).toFixed(1)}%)`);

  if (simPhase === "loading" || simPhase === "initial") {
    setText("penetrationText", "No penetration sample yet.");
  } else {
    const penetrationUm = message.maxPenetrationMm * 1000;
    setText("penetrationText", `Rapier-reported maximum ${message.maxPenetrationMm.toFixed(4)} mm (${penetrationUm.toFixed(1)} µm).`);
  }

  const rows: [string, string][] = [
    ["Phase", s.phase],
    ["Simulated time", `${s.timeS.toFixed(3)} s`],
    ["Settling time", formatClock(settleClock)],
    ["Dispense time", formatClock(dispenseClock)],
    ["Commanded angle", `${s.commandedAngleDeg.toFixed(1)}°`],
    ["Actual rotor angle", `${s.actualAngleDeg.toFixed(1)}°`],
    ["Angular velocity", `${speedRpm.toFixed(2)} rpm`],
    ["Motor drive torque (unvalidated)", `${(s.motorTorqueNm * 1e6).toFixed(1)} µN·m`],
    ["Contact resistance (unvalidated)", `${(s.contactResistanceTorqueNm * 1e6).toFixed(1)} µN·m`],
    ...(message.hybridEnabled ? [["Hybrid solver", "On"] as [string, string]] : []),
    ["Torque predictions", "Unvalidated"],
    ["Geometric obstruction", obstruction.geometricObstruction ? "Yes" : "No"],
    ["Unresolved contacts", String(obstruction.unresolvedContacts ?? 0)],
    ["Numerical failure", obstruction.numericalFailure ? "Yes" : "No"],
    ["Torque-limited stall (unvalidated)", obstruction.torqueLimitedStall ? (s.heuristicResistance ? "Yes (modeled stall)" : "Yes") : "No"],
    ["Motor lag stall", obstruction.motorLagStall || (message.stalls ?? 0) > 0 ? (s.heuristicResistance ? "Yes (modeled stall)" : "Yes") : "No"],
    ["Hybrid reaction torque", `${((obstruction.reactionTorqueNm ?? s.reactionTorqueNm ?? 0) * 1e6).toFixed(1)} µN·m`],
    ["Peak hybrid reaction torque", `${((obstruction.reactionTorquePeakNm ?? 0) * 1e6).toFixed(1)} µN·m`],
    ["Reward outlet pellets", String(counts.reward_outlet?.pellets ?? 0)],
    ["Debris outlet pellets", String((counts.lower_slot?.pellets ?? 0) + (counts.upper_slot?.pellets ?? 0))],
    ["Debris in reward outlet", String(counts.reward_outlet?.debris ?? 0)],
    ["Debris recovered", String(debrisExits.length)],
    ["Single-pellet rewards", String(rewards)],
    ["Missed rewards", String(cycles.filter((c: any) => c.classification === "missed reward").length)],
    ["Multiple-pellet cycles", String(cycles.filter((c: any) => c.classification === "multiple pellets").length)],
    ["Motor stalls", String(message.stalls)],
    ["Maximum penetration", `${message.maxPenetrationMm.toFixed(4)} mm`],
    ["Physics steps", String(s.stepCount)],
    ...cumulativeResistanceRows(s.resistanceMetrics),
  ];
  metrics.innerHTML = rows.map(([k, v]) => `<span>${k}</span><span>${v}</span>`).join("");
  const cycleBox = document.getElementById("cycles");
  if (cycleBox) {
    cycleBox.innerHTML = cycles.length
      ? `<table><tr><th>Cycle</th><th class="num">Reward</th><th>Result</th><th class="num">Peak resistance (unvalidated)</th></tr>${cycles
          .map((c: any) => `<tr><td>${c.cycle}</td><td class="num">${c.rewardPellets}</td><td class="result ${cycleClass(c.classification, c.stalled)}">${cycleLabel(c.classification, c.stalled)}</td><td class="num">${(c.peakContactResistanceTorqueNm * 1e6).toFixed(1)} µN·m</td></tr>`)
          .join("")}</table>`
      : '<p class="note">Cycle results appear after rotation starts.</p>';
  }
  const singulationBox = document.getElementById("singulation");
  if (singulationBox) {
    const s = message.singulation;
    singulationBox.innerHTML = s && s.attemptedCycles
      ? `<table><tr><th>Cycle</th><th>Outcome</th><th class="num">Pocket occupancy</th><th class="num">Travel</th></tr>${s.cycles
          .map((c: any) => `<tr><td>${c.cycle}</td><td>${c.outcome}</td><td class="num">${c.pocketOccupancy ?? "—"}</td><td class="num">${c.actualTravelDeg.toFixed(1)}°</td></tr>`)
          .join("")}</table>
        <p class="note">Successful dispenses ${s.successfulDispenses}, misses ${s.misses}, double dispenses ${s.doubleDispenses}. Dispensing efficiency ${(100 * s.dispensingEfficiency).toFixed(1)}%. Motor travel ${s.motorTravelDegPerSuccessfulReward === null ? "—" : `${s.motorTravelDegPerSuccessfulReward.toFixed(1)}°`} per successful reward. Pocket occupancy is the number of pellets in the drum pockets before release.</p>`
      : "";
  }
  const heuristicSection = document.getElementById("heuristicResistanceSection");
  const heuristicBox = document.getElementById("heuristicResistance");
  const resistanceApplied = Boolean(s.heuristicResistance);
  const heuristic = s.heuristicResistance ?? s.confinement;
  if (heuristicSection) heuristicSection.hidden = !heuristic;
  if (heuristicBox) {
    heuristicBox.innerHTML = heuristic
      ? `<table>
        ${resistanceApplied ? `<tr><td>Estimated applied resistance</td><td class="num">${(heuristic.appliedResistanceNm * 1e6).toFixed(1)} µN·m</td></tr>
        <tr><td>Resistance budget</td><td class="num">${(heuristic.budgetNm * 1e6).toFixed(1)} µN·m</td></tr>` : ""}
        <tr><td>Eligible confined fragments</td><td class="num">${heuristic.eligibleFragments}</td></tr>
        <tr><td>Invalid/unresolved candidates</td><td class="num">${heuristic.invalidCandidates}</td></tr>
        ${resistanceApplied ? `<tr><td>Rapier residual resistance (inferred, unvalidated)</td><td class="num">${((s.rapierResidualResistanceNm ?? 0) * 1e6).toFixed(1)} µN·m</td></tr>` : ""}
        <tr><td>Total resistance (inferred, unvalidated)</td><td class="num">${(s.contactResistanceTorqueNm * 1e6).toFixed(1)} µN·m</td></tr>
        <tr><td>Peak confined fragments</td><td class="num">${heuristic.peakEligibleFragments}</td></tr>
        <tr><td>Peak invalid/unresolved candidates</td><td class="num">${heuristic.peakInvalidCandidates}</td></tr>
      </table>
      <p class="note">Confinement is measured by default. Confinement threshold ${heuristic.confinementThresholdUm} µm. ${resistanceApplied ? `${heuristic.label}. Effective resisting force ${heuristic.effectiveForceN} N. Invalid or unresolved candidates contribute no estimated resistance; their omitted resistance is unknown. A stall with this estimate enabled is a modeled stall.` : "Experimental debris resistance is off, so confinement applies no additional resistance."}</p>`
      : "";
  }
  const debrisBox = document.getElementById("debrisOutcomes");
  if (debrisBox) {
    const d = message.debrisOutcomes;
    const labels: Record<string, string> = {
      debrisOutlet: "Exited through the bottom of the hopper",
      rewardOutlet: "Exited through the bottom of the hopper at the reward outlet",
      uncertainClearance: "Uncertain clearance: entered solid geometry before reaching an outlet",
      interface: "Remaining near drum–hopper interface",
      hopper: "Retained in hopper",
      invalid: "Numerically invalid (retained after entering solid geometry, or left without crossing the bottom)",
    };
    const cleared = d?.cleared ?? (d ? { count: d.outcomes.debrisOutlet.count + d.outcomes.rewardOutlet.count, massMg: d.outcomes.debrisOutlet.massMg + d.outcomes.rewardOutlet.massMg } : null);
    debrisBox.innerHTML = d
      ? `<table><tr><th>Outcome</th><th class="num">Fragments</th><th class="num">Mass, mg</th></tr>${Object.keys(labels)
          .map((key) => `<tr><td>${labels[key]}</td><td class="num">${d.outcomes[key].count}</td><td class="num">${d.outcomes[key].massMg.toFixed(3)}</td></tr>`)
          .join("")}<tr><td><strong>Debris clearance: exited through the bottom of the hopper</strong></td><td class="num">${cleared.count}</td><td class="num">${cleared.massMg.toFixed(3)}</td></tr><tr><td>Total</td><td class="num">${d.total.count}</td><td class="num">${d.total.massMg.toFixed(3)}</td></tr></table>
        <p class="note">Debris clearance counts fragments that exited through the bottom of the hopper, wherever they crossed that bottom surface, including the reward outlet. Successful rewards count only pellets that left through the reward outlet. Interface retention counts fragments within ${d.interfaceBandMm} mm of both the drum and the hopper where the two surfaces face each other. Numerically invalid fragments are not counted as cleared. Debris that entered solid geometry before reaching an outlet is reported as uncertain clearance and is not counted as cleared. Debris fragments are irregular compounds of four spheres and do not represent angular fragments.</p>`
      : '<p class="note">Debris outcomes appear when a run with debris finishes.</p>';
  }
  latestFrictionHeatmap = message.frictionHeatmap ?? { dispensing: [], stall: [] };
  drawLoads(message.contactLoads ?? []);
}

function renderBatch(runs: any[], ranking: any[]) {
  batchRuns = runs;
  const table = document.getElementById("batchTable");
  if (!table) return;
  table.innerHTML = `<table><tr><th>Rank</th><th>Run</th><th>Single</th><th>Miss</th><th>Double</th><th>Stall</th><th>Wall s</th></tr>${ranking
    .map((r, i) => {
      const run = runs.find((item) => item.name === r.name);
      return `<tr><td>${i + 1}</td><td>${r.name}</td><td>${r.singlePelletRewards}</td><td>${r.missedRewards}</td><td>${r.multiplePelletCycles}</td><td>${r.stalledCycles}</td><td>${run ? run.summary.timing.wallTimeS.toFixed(1) : ""}</td></tr>`;
    })
    .join("")}</table>`;
}

worker.onmessage = (event) => {
  const message = event.data;
  switch (message.type) {
    case "ready":
      setStatus("Loading…");
      void loadPartPairs().then(() => loadSample());
      void loadPelletCad();
      break;
    case "loaded": {
      particles = message.particles;
      displayedParticles = null;
      displayedRotor = null;
      orientDisplayToGravity();
      resetCamera();
      if (hopperMesh) display.remove(hopperMesh);
      if (rotorMesh) display.remove(rotorMesh);
      hopperMesh = meshFrom(message.hopperMesh.vertices, message.hopperMesh.indices, hopperMaterial);
      rotorMesh = meshFrom(message.rotorMesh.vertices, message.rotorMesh.indices, rotorMaterial);
      const pivot = new THREE.Vector3(params.rotorPivotMm[0] / 1000, params.rotorPivotMm[1] / 1000, params.rotorPivotMm[2] / 1000);
      rotorMesh.geometry.translate(-pivot.x, -pivot.y, -pivot.z);
      rotorMesh.position.copy(pivot);
      attachEdges(hopperMesh, hopperEdgeMaterial);
      attachEdges(rotorMesh, rotorEdgeMaterial);
      applyHopperOpacity(hopperOpacity);
      rotorMesh.add(drumHeatGroup);
      display.add(hopperMesh, rotorMesh);
      rotorColliderGroup.clear();
      rotorColliderGroup.position.copy(pivot);
      for (const part of message.collision.partsVertices as number[][]) {
        if (part.length < 9) continue;
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(part), 3));
        const points = new THREE.Points(geometry, new THREE.PointsMaterial({ color: 0x55d6a0, size: 0.00015 }));
        rotorColliderGroup.add(points);
      }
      if (message.collision.mode === "trimesh") {
        const wire = new THREE.Mesh(rotorMesh.geometry, colliderMaterial);
        rotorColliderGroup.add(wire);
      }
      if (pelletCadGeometry?.boundingBox) {
        const size = pelletCadGeometry.boundingBox.getSize(new THREE.Vector3());
        const radial = Math.max(size.x, size.z);
        pelletCadScale = [params.pelletDiameterMm / 1000 / radial, params.pelletHeightMm / 1000 / size.y, params.pelletDiameterMm / 1000 / radial];
      }
      buildParticles();
      drawOutlets();
      placeCollectionSurface(message.hopperMesh.vertices);
      const placementWarnings = document.getElementById("placementWarnings");
      if (placementWarnings) {
        const warnings: string[] = message.warnings ?? [];
        placementWarnings.textContent = warnings.join("\n");
        placementWarnings.hidden = warnings.length === 0;
      }
      setStatus("Ready");
      simPhase = "initial";
      simPaused = true;
      hasSettledState = false;
      modelLoaded = true;
      resetRunTimers();
      updateTransportState();
      break;
    }
    case "snapshot":
      simPhase = message.snapshot.phase;
      simPaused = message.paused;
      if (simPhase === "settled" || simPhase === "rotating" || simPhase === "finished") hasSettledState = true;
      updateRunTimers(message.snapshot, message.paused);
      updateTransportState();
      lastLiveParticles = message.snapshot.particles;
      lastLiveRotor = message.snapshot.rotorRotation;
      if (!inspectingRecordedFrame) applyParticleState(message.snapshot.particles, message.snapshot.rotorRotation);
      latestTorque = message.torque;
      latestStallEvents = message.stallEvents ?? [];
      debrisTotal = message.debrisTotal ?? 0;
      debrisExits = message.debrisExits ?? [];
      updateMetrics(message);
      drawPlot();
      break;
    case "replayData": {
      const frames = message.replay?.frames ?? [];
      recordedFrames = frames.map((frame: any) => ({ timeS: frame.t, rotor: frame.rotor, particles: frame.particles }));
      if (pendingInspectTimeS !== null) {
        if (!seekRecordedFrame(pendingInspectTimeS)) {
          const note = document.getElementById("inspectNote");
          if (note) note.textContent = "No recorded particle poses are available. Enable pose recording in Advanced, then run again.";
        }
        pendingInspectTimeS = null;
      }
      break;
    }
    case "summary": {
      const box = document.getElementById("summary");
      const s = message.summary;
      if (box) box.textContent = JSON.stringify({ results: s.results, outletCounts: s.outletCounts, massBalance: s.massBalance, torque: { peakContactResistanceTorqueNm: s.torque.peakContactResistanceTorqueNm, peakMotorTorqueNm: s.torque.peakMotorTorqueNm, cumulative: s.torque.cumulative }, timing: s.timing }, null, 2);
      setStatus("Finished", "success");
      break;
    }
    case "status":
      if (message.message.startsWith("Pellets settled") || message.message.startsWith("Restored")) setStatus("Settled");
      else if (message.message.startsWith("Settle the pellets")) setStatus("Settle first");
      else setStatus(message.message);
      break;
    case "error":
      setStatus("Error", "danger");
      status.title = message.message;
      batchRunning = false;
      updateAuxiliaryButtons();
      break;
    case "bundle":
      download("fed4-rapier-project.zip", message.bytes, "application/zip");
      break;
    case "bundleImported":
      params = mergeParams(message.params);
      importedResults = message.results;
      renderLeft();
      if (importedResults) document.getElementById("summary")!.textContent = JSON.stringify(importedResults.results ?? importedResults, null, 2);
      setStatus("Imported");
      updateAuxiliaryButtons();
      break;
    case "csv":
      if (pendingExport === "results") download("rapier-results.json", JSON.stringify(message.results, null, 2), "application/json");
      else {
        download("rapier-torque.csv", message.torque, "text/csv");
        download("rapier-outlet-crossings.csv", message.crossings, "text/csv");
      }
      break;
    case "batchProgress":
      const batchStatus = document.getElementById("batchStatus");
      if (batchStatus) batchStatus.textContent = `${message.message} (${message.done}/${message.total})`;
      if (message.runs) renderBatch(message.runs, message.ranking);
      updateAuxiliaryButtons();
      break;
    case "batchDone":
      batchRunning = false;
      renderBatch(message.runs, message.ranking);
      const finishedStatus = document.getElementById("batchStatus");
      if (finishedStatus) finishedStatus.textContent = `Batch finished: ${message.runs.length} runs.`;
      updateAuxiliaryButtons();
      break;
  }
};

function bindShell() {
  const toggleDrawer = (panelId: string, buttonId: string) => {
    const panel = document.getElementById(panelId);
    const button = document.getElementById(buttonId);
    if (!panel || !button) return;
    button.addEventListener("click", () => {
      const open = !panel.classList.contains("open");
      panel.classList.toggle("open", open);
      button.setAttribute("aria-expanded", String(open));
    });
  };
  toggleDrawer("leftPanel", "toggleLeft");
  toggleDrawer("rightPanel", "toggleRight");
  const divider = document.getElementById("splitDivider");
  const workspace = document.getElementById("workspace");
  divider?.addEventListener("pointerdown", (event) => {
    if (timelineExpanded) return;
    event.preventDefault();
    const move = (moveEvent: PointerEvent) => {
      if (!workspace) return;
      const rect = workspace.getBoundingClientRect();
      setTimelineShare((rect.bottom - moveEvent.clientY) / Math.max(1, rect.height));
    };
    const stop = () => {
      window.removeEventListener("pointermove", move);
      window.removeEventListener("pointerup", stop);
      window.removeEventListener("pointercancel", stop);
    };
    window.addEventListener("pointermove", move);
    window.addEventListener("pointerup", stop);
    window.addEventListener("pointercancel", stop);
  });
  divider?.addEventListener("keydown", (event) => {
    if (event.key === "ArrowUp") {
      event.preventDefault();
      setTimelineShare(timelineShare + 0.03);
    } else if (event.key === "ArrowDown") {
      event.preventDefault();
      setTimelineShare(timelineShare - 0.03);
    } else if (event.key === "Home") {
      event.preventDefault();
      setTimelineShare(0.4);
    }
  });
  document.getElementById("timelineAutoFit")?.addEventListener("click", () => {
    drawPlot();
  });
  document.getElementById("timelineExpand")?.addEventListener("click", () => {
    setTimelineExpanded(!timelineExpanded);
  });
  window.addEventListener("keydown", (event) => {
    if (event.key === "Escape" && timelineExpanded) setTimelineExpanded(false);
  });
  setTimelineShare(0.4);
  const plot = document.getElementById("plot") as HTMLCanvasElement | null;
  plot?.addEventListener("mousemove", (event) => {
    if (latestTorque.length < 2) return;
    const rect = plot.getBoundingClientRect();
    const axis = (document.querySelector("input[name=plotAxis]:checked") as HTMLInputElement | null)?.value ?? "time";
    if (axis === "polar") {
      const sample = nearestSample(((event.clientX - rect.left) / rect.width) * (latestTorque[latestTorque.length - 1].timeS), "timeS");
      setCursorSample(sample);
      return;
    }
    const leftPad = 72;
    const rightPad = 70;
    const plotW = Math.max(1, rect.width - leftPad - rightPad);
    const key = axis === "angle" ? "rotorAngleDeg" : "timeS";
    const values = latestTorque.map((sample) => sample[key] as number);
    const minX = Math.min(...values);
    const maxX = Math.max(...values);
    const fraction = Math.min(1, Math.max(0, (event.clientX - rect.left - leftPad) / plotW));
    const value = minX + fraction * (maxX - minX);
    setCursorSample(nearestSample(value, key));
    drawPlot();
  });
  plot?.addEventListener("click", (event) => {
    if (!cursorSample) return;
    inspectSample(cursorSample, event.shiftKey || simPaused);
  });
  plot?.addEventListener("keydown", (event) => {
    if (!latestTorque.length) return;
    const index = Math.max(0, latestTorque.findIndex((sample) => sample === cursorSample));
    if (event.key === "ArrowRight") setCursorSample(latestTorque[Math.min(latestTorque.length - 1, index + 1)]);
    if (event.key === "ArrowLeft") setCursorSample(latestTorque[Math.max(0, index - 1)]);
    if (event.key === "Enter") inspectSample(cursorSample ?? latestTorque[0], true);
    drawPlot();
  });
}

renderLeft();
renderRight();
renderTransport();
bindShell();
updateAuxiliaryButtons();
drawOutlets();
worker.postMessage({ type: "init" });
