import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { defineConfig, type Plugin } from "vite";

const projectRoot = path.dirname(fileURLToPath(import.meta.url));
const partsRoot = path.resolve(projectRoot, "../3d");

const pairSettingKeys = new Set([
  "cadUnits",
  "rotorAxis",
  "rotorPivotMm",
  "gravityDirection",
  "closeAxialEnds",
  "rotorCollider",
  "outlets",
  "placementRegionMm",
  "timestepS",
]);

type PairEntry = {
  id: string;
  name: string;
  description: string;
  drum: string;
  hopper: string;
  rotorColliderFile: string | null;
  settings: Record<string, unknown>;
  files: { url: string; source: string }[];
};

function slug(name: string) {
  return name.toLowerCase().replace(/[^a-z0-9]+/g, "-").replace(/^-|-$/g, "") || "pair";
}

function discoverPairs(): PairEntry[] {
  if (!fs.existsSync(partsRoot)) return [];
  const pairs: PairEntry[] = [];
  const used = new Set<string>();
  for (const entry of fs.readdirSync(partsRoot, { withFileTypes: true })) {
    if (!entry.isDirectory() || entry.name === "collision") continue;
    const folder = path.join(partsRoot, entry.name);
    const configPath = path.join(folder, "pair.json");
    let config: any = {};
    if (fs.existsSync(configPath)) {
      try {
        config = JSON.parse(fs.readFileSync(configPath, "utf8"));
      } catch (error) {
        throw new Error(`Could not read ${configPath}: ${error instanceof Error ? error.message : String(error)}`);
      }
    }
    const drumName = typeof config.drum === "string" ? config.drum : "Drum.stl";
    const hopperName = typeof config.hopper === "string" ? config.hopper : "Hopper.stl";
    const drumPath = path.join(folder, drumName);
    const hopperPath = path.join(folder, hopperName);
    if (!fs.existsSync(drumPath) || !fs.existsSync(hopperPath)) continue;

    let id = slug(entry.name);
    let suffix = 2;
    while (used.has(id)) id = `${slug(entry.name)}-${suffix++}`;
    used.add(id);

    const settings: Record<string, unknown> = {};
    if (config.settings && typeof config.settings === "object") {
      for (const [key, value] of Object.entries(config.settings)) {
        if (pairSettingKeys.has(key)) settings[key] = value;
      }
    }

    const files = [
      { url: `parts/${id}/${path.basename(drumName)}`, source: drumPath },
      { url: `parts/${id}/${path.basename(hopperName)}`, source: hopperPath },
    ];
    let rotorColliderFile: string | null = null;
    if (typeof config.rotorColliderFile === "string") {
      const colliderPath = path.join(folder, config.rotorColliderFile);
      if (fs.existsSync(colliderPath)) {
        rotorColliderFile = `parts/${id}/${path.basename(config.rotorColliderFile)}`;
        files.push({ url: rotorColliderFile, source: colliderPath });
      }
    }

    pairs.push({
      id,
      name: typeof config.name === "string" && config.name.trim() ? config.name : entry.name,
      description: typeof config.description === "string" ? config.description : "",
      drum: files[0].url,
      hopper: files[1].url,
      rotorColliderFile,
      settings,
      files,
    });
  }
  return pairs.sort((a, b) => a.name.localeCompare(b.name));
}

function partPairs(): Plugin {
  return {
    name: "fed4-part-pairs",
    configureServer(server) {
      server.middlewares.use((req, res, next) => {
        const url = decodeURIComponent((req.url ?? "").split("?")[0]).replace(/^\/+/, "");
        if (url === "parts/manifest.json") {
          const pairs = discoverPairs().map(({ files, ...pair }) => pair);
          res.setHeader("Content-Type", "application/json");
          res.setHeader("Cache-Control", "no-store");
          res.end(JSON.stringify(pairs));
          return;
        }
        if (url.startsWith("parts/")) {
          const file = discoverPairs().flatMap((pair) => pair.files).find((item) => item.url === url);
          if (file) {
            res.setHeader("Content-Type", "application/octet-stream");
            res.setHeader("Cache-Control", "no-store");
            res.end(fs.readFileSync(file.source));
            return;
          }
        }
        next();
      });
    },
    generateBundle() {
      const pairs = discoverPairs();
      this.emitFile({
        type: "asset",
        fileName: "parts/manifest.json",
        source: JSON.stringify(pairs.map(({ files, ...pair }) => pair), null, 2),
      });
      for (const pair of pairs) {
        for (const file of pair.files) {
          this.emitFile({ type: "asset", fileName: file.url, source: fs.readFileSync(file.source) });
        }
      }
    },
  };
}

export default defineConfig({
  base: "./",
  plugins: [partPairs()],
  build: {
    target: "es2022",
    outDir: "dist",
  },
  worker: {
    format: "es",
  },
  server: {
    port: 5184,
    strictPort: false,
  },
});
