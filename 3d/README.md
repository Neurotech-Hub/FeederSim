# Hopper and Drum pairs

`Pellet.stl` is shared by every design.

Each Hopper and Drum pair lives in its own folder under `3d/`. Export the matching Hopper and Drum into that folder together, using the file names `Hopper.stl` and `Drum.stl`.

```
3d/
  Pellet.stl
  Crowned - Loose Fit/
    Drum.stl
    Hopper.stl
    pair.json
```

The simulator lists every folder that contains both `Drum.stl` and `Hopper.stl`. Adding a new folder adds that pair to the Hopper and Drum selector.

## Pair-specific settings

If a pair needs settings that differ from the defaults, put them in `pair.json` inside that pair's folder. Settings that are omitted use the simulator defaults.

```json
{
  "name": "Crowned - Loose Fit",
  "drum": "Drum.stl",
  "hopper": "Hopper.stl",
  "settings": {
    "cadUnits": "mm",
    "rotorAxis": [0, 0, 1],
    "rotorPivotMm": [0, 0, 0],
    "gravityDirection": [-1, 0, 0],
    "closeAxialEnds": true,
    "rotorCollider": "trimesh",
    "outlets": [
      { "name": "reward_outlet", "role": "reward", "planeXmm": -10, "yRangeMm": [-4, 4], "zRangeMm": [-4, 4] },
      { "name": "lower_slot", "role": "debris", "planeXmm": -10, "yRangeMm": [-4, 4], "zRangeMm": [-23, -7] },
      { "name": "upper_slot", "role": "debris", "planeXmm": -10, "yRangeMm": [-4, 4], "zRangeMm": [7, 23] }
    ]
  }
}
```

`drum` and `hopper` can name different STL files inside the same folder. To use a separate rotor collision mesh for one pair, add `"rotorColliderFile": "Drum-collider.stl"` and place that file in the pair folder.

The original files `3d/Drum.stl` and `3d/Hopper.stl` remain in place because existing configuration refers to them. They are the same files as the copies in `Crowned - Loose Fit`.

## Failure Mode

`Failure Mode` has one pellet outlet and no debris outlets. Its outlet faces −Y, and its reservoir extends toward +Y. Its `pair.json` sets gravity toward −Y, places the outlet counting plane on the Y axis at −10 mm, limits outlet classification to that pellet opening, and places initial particles in the reservoir above the drum. The rotation pivot is at y = −0.56 mm, matching the center of the drum and the hopper bore. The hopper closes the axial ends, so the added axial closure disks are disabled for this pair. This pair uses a timestep of 0.000125 s. At the default timestep of 0.0005 s, this geometry produced penetration of about 12 mm and did not reproduce the stall seen with the smaller timestep. At 0.000125 s and 0.0000625 s, maximum penetration was about 0.60 mm and the rotor stalled during the first cycle.
