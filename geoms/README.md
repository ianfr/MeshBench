# Sample geometries for MeshBench

A grab bag of watertight, filleted, hollow, organic and deliberately broken
surface meshes. Use them to try the Operations menu without hunting for an
STL first. Everything is binary STL, Z-up, roughly millimetre scale, and
centred near the origin (brackets and plates sit on `z = 0`).

Open one with **File > Open mesh**, or add several with **File > Import
meshes**. Operations append a new pipeline stage and leave the input intact;
select an older stage in the object tree to branch from it. Press
**Ctrl+Space** to search for an operation by name.

| File | Faces | What it is |
| --- | ---: | --- |
| `sphere.stl` | 10,698 | Clean closed sphere, radius 15. |
| `torus.stl` | 12,648 | Closed torus, major radius 12, minor radius 4. |
| `plate_with_holes.stl` | 8,280 | 40 x 24 x 4 plate with seven holes and one counterbore. |
| `filleted_bracket.stl` | 18,462 | L-bracket with filleted outer edges, lightening hole and bolt holes. |
| `spur_gear.stl` | 25,724 | 14-tooth spur gear with hub, bore and five lightening holes. |
| `impeller.stl` | 23,686 | Eight-blade open impeller on a hub with mounting holes. |
| `heat_sink.stl` | 57,266 | Base with nine tall fins and four mounting holes. |
| `hollow_housing.stl` | 29,904 | Closed hollow shell with side/top ports, top boss and corner feet. |
| `nozzle.stl` | 12,256 | De Laval-style nozzle with flange and six flange bolts. |
| `tiny_details_plate.stl` | 36,212 | Plate covered in 24 small bolt cones, four washers and eight tiny holes. |
| `leaky_box.stl` | 1,474 | Closed cube with 10 random triangles removed (open). |
| `open_hemisphere.stl` | 3,384 | Radius-15 hemisphere with one open boundary at the equator (open). |

## Suggested experiments

### `sphere.stl` — the baseline

- **Alpha wrap** with a coarse setting (`alpha_denominator` 40-60) to see the
  wrap shrink to a faceted version, then repeat with a finer setting.
- **Isotropic remesh** at different target edge lengths and compare triangle
  quality in the wireframe.
- **Shrinkwrap** with a high **Even spacing** value to watch vertices spread
  evenly over the sphere.
- **Slice** off the top third, then **Center** the result.
- **Boolean difference** with `torus.stl` to carve a ring-shaped groove around
  the equator.

### `torus.stl` — topology with a hole

- **Alpha wrap** and check whether the centre hole survives.
- **Slice** through the axis; a plane cut should produce two separate rings.
- **Shrinkwrap**, then inspect whether the hole is preserved or bridged.
- **Boolean union/intersection** with `sphere.stl` or `impeller.stl`.
- **Detect leaks** after adding probes: this closed mesh should report sealed.

### `plate_with_holes.stl` — the all-rounder

- **Extract feature edges** at 30 degrees, then **Snap to feature edges** with
  a target edge length around 0.8. The plate stays closed and the hole rims
  remain sharp.
- **Isotropic remesh** at 0.5, 1.0 and 2.0 and compare how well the small
  holes survive.
- **Slice** at `z = 2` to bisect the plate, or at an angle to reveal the
  counterbore.
- **Boolean difference** with `sphere.stl` to put a bowl-shaped pocket in it.
- **Transform** it, import a second copy, and **Combine** them to try arrayed
  parts.
- **Remesh with Gmsh** at 1.0; compare against the CGAL isotropic remesh.

### `filleted_bracket.stl` — sharp edges after smoothing

- **Extract feature edges** at 20-30 degrees. Expect fillet boundaries and the
  lightening-hole rim to show up in amber.
- **Alpha wrap** with a coarse alpha, then **Snap to feature edges** using the
  extracted edge stage. This is the main "restore the CAD edges after
  wrapping" workflow.
- **Slice** vertically through the upright wall to see the L cross-section.
- **Autoclean** on the small bolt holes: start with the defaults, then lower
  `min_small_faces` or raise `detail_size_ratio` if it does nothing.
- **Boolean intersection** with `plate_with_holes.stl` after moving the
  bracket.

### `spur_gear.stl` — repeated features and booleans

- **Alpha wrap** and note how the wrap rounds the tooth roots; then try
  **Snap to feature edges** to bring the tooth corners back.
- **Shrinkwrap** and compare how much of the tooth profile is lost.
- **Isotropic remesh** at 0.5-1.0; this is a good stress test for preserving
  the bore and lightening holes.
- Import a second copy, **Transform** it 30 degrees about Z, and run **Boolean
  intersection** with the original `spur_gear.stl` path. The overlap shows
  the tooth contact pattern.
- **Slice** across the gear at `z = 5` for a ring with six holes.

### `impeller.stl` — thin blades

- **Alpha wrap** at several alpha values. Thin blades are a good way to see
  when the wrap starts bridging the gaps between blades.
- **Shrinkwrap** with `even_spacing` near 1.0 to redistribute vertices along
  the blades.
- **Isotropic remesh** and inspect the blade leading/trailing edges.
- **Slice** at `z = 5` to cut through the blades and hub.
- **Boolean difference** with `hollow_housing.stl` after shifting the
  impeller so a blade cuts through the housing wall, or **Combine** the two
  as an assembly.

### `heat_sink.stl` — many fins, more triangles

- **Slice** with a plane through the fins; the cut produces nine separate fin
  cross-sections.
- **Isotropic remesh** at 0.6-1.2 and compare file size and fin sharpness.
- **Alpha wrap** with a coarse alpha, then a finer one. The narrow gaps between
  fins are a useful limit case.
- **Boolean difference** with `sphere.stl` to carve a curved notch across the
  fins.
- **Remesh with Gmsh** at 1.0 for a second mesher's take on the same shape.

### `hollow_housing.stl` — internal cavity

- **Slice** through the middle (`z = 14` or `z = 12`) to reveal the internal
  cavity and the wall thickness.
- **Alpha wrap** with a coarse alpha and see whether the side ports survive;
  then compare with a finer setting.
- **Detect leaks**: the solid surface is closed, so it should report sealed
  even though there is an air cavity inside.
- **Boolean difference** with `sphere.stl` to open a large curved cut in one
  wall, then re-run **Detect leaks** and **Patch holes**.
- **Transform** and **Combine** with the impeller for an assembly.

### `nozzle.stl` — revolved profile

- **Slice** axially (`z = 10`, normal `[0,0,1]`) to see the converging /
  diverging wall profile and the flange bolt holes.
- **Alpha wrap** at 50-100; check whether the throat stays open.
- **Extract feature edges** at 30 degrees to pick up the flange rim and the
  port rims.
- **Isotropic remesh** and then **Shrinkwrap** for a smooth aerodynamic shell.
- **Boolean difference** with `sphere.stl` to cut a side window into the
  nozzle.

### `tiny_details_plate.stl` — autoclean

- **Autoclean** with `detail_size_ratio = 0.7` (the defaults of 0.35 may not
  find the bolt/washer clusters on this mesh). Compare the before/after stage
  and inspect the filled holes.
- Try a more aggressive ratio (0.8-0.9) and watch it start removing larger
  details; this shows the trade-off in the heuristic.
- **Isotropic remesh** after cleaning to normalise the plate skin.
- **Extract feature edges** to see how many small rims the detail removal
  leaves behind.
- Use this mesh as a performance comparison for **Alpha wrap** and
  **Remesh with Gmsh**.

### `leaky_box.stl` — puncture, detect, patch

- **Set default probes** (or place your own inside/outside pair), then
  **Detect leaks** with `voxels_per_axis = 40`. The 10 missing triangles form
  10 hole loops and at least one leak path.
- Run **Patch holes** with the default path-driven mode; all 10 loops should
  be filled and the mesh becomes closed.
- **Detect leaks** again on the patched stage to confirm it is sealed.
- Re-open the original and run **Introduce random holes** again with a
  different seed, then repeat detection and patching.
- Compare `voxels_per_axis` values of 32, 48 and 64 to see how grid
  resolution changes the reported hole loops and leak paths.
- **Isotropic remesh** the patched result to smooth over the filled holes.

### `open_hemisphere.stl` — boundary edges

- **Extract feature edges** with `include_boundary_edges = true`; the equator
  is a single 72-edge loop.
- **Patch holes** with `patch_all = true` to cap the equator and turn it into a
  closed dome.
- **Alpha wrap** with a coarse alpha; watch the open shell become a closed
  volume.
- **Shrinkwrap** to fit the open surface with a new mesh.
- **Slice** it vertically for a C-shaped cross-section.

## Multi-file workflows

- **Assembly boolean**: import `impeller.stl` and `hollow_housing.stl`,
  transform the impeller into the cavity, then **Combine** with `union` or run
  **Boolean** intersection.
- **Pipe intersection**: import `nozzle.stl` and `torus.stl`; translate the
  torus so it crosses the nozzle wall, then **Boolean intersection** or
  **Boolean difference**.
- **Feature-edge round trip**: open `plate_with_holes.stl`, extract feature
  edges, export them as `.eMesh`, then branch from the source stage, remesh
  it, import the `.eMesh` as an overlay, and use it with **Snap to feature
  edges**.
- **Pipeline branch comparison**: from one source stage, try Alpha wrap,
  Isotropic remesh, and Shrinkwrap in three separate branches. Toggle their
  eye checkboxes to compare, then use **Combine** to merge the winners.

## MCP quick start

If you are driving MeshBench over its local MCP server, the same experiments
are available as tools. For example:

```bash
curl -s -X POST http://127.0.0.1:8765/api/commands/file_open_mesh \
  -H 'Content-Type: application/json' \
  -d '{"path":"geoms/plate_with_holes.stl"}'

curl -s -X POST http://127.0.0.1:8765/api/commands/operations_extract_feature_edges \
  -H 'Content-Type: application/json' \
  -d '{"feature_angle_degrees":30,"include_boundary_edges":true}'
```

See [`../skills/meshbench-mcp/SKILL.md`](../skills/meshbench-mcp/SKILL.md) for
the full tool list. Paths are resolved against the MeshBench process working
directory, so run the GUI from the repository root (or use absolute paths).
