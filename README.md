# Fabricable Discretized Ruled Surfaces

Code of the paper:

> Hassan Baharami, Michal Piovarci, Marco Tarini, Bernd Bickel, Nico Pietroni.
> **Fabricable Discretized Ruled Surfaces.**
> *ACM Transactions on Graphics* 44(3), Article 30, June 2025.
> [DOI 10.1145/3734519](https://doi.org/10.1145/3734519) ·
> [project page](https://eth-cdl.github.io/publications/2025/FDRS)

![teaser](images/teaser.jpg)

Starting from a triangle mesh, the method decomposes the surface into a small
set of patches, each one approximated by a developable ruled surface with long
ruling lines, and produces the flattened pieces ready for fabrication.

> **Note.** This is an improved version of the code used for the paper (ported
> to the current TracingFieldLib, with bug fixes, faster local solves and
> parallel updates, a smoother final ruled surface and a reworked interface).
> The results can therefore differ from the ones shown in the paper.

```bibtex
@article{10.1145/3734519,
  author  = {Baharami, Hassan and Piovarci, Michal and Tarini, Marco and Bickel, Bernd and Pietroni, Nico},
  title   = {Fabricable Discretized Ruled Surfaces},
  journal = {ACM Transactions on Graphics},
  volume  = {44},
  number  = {3},
  articleno = {30},
  numpages = {15},
  year    = {2025},
  doi     = {10.1145/3734519}
}
```

## Repository

| Folder | What it is |
|---|---|
| `developable_decomposer` | **The main application**: decomposition into ruled patches, final ruled surface, flattening and export. |
| `developable_include` | Headers shared by the applications (developability condition, ruling samplers, solver of the ruled surface, remeshing, export). |
| `developable_solver` | Debug tool: computes the ruled surface on a patch layout that is given (e.g. one saved by the decomposer, or a VSA / Voronoi layout). |
| `developable_statistics` | Debug tool: error and distortion statistics of a result. |

Only `developable_decomposer` is needed to reproduce the results; the other two
are kept for debugging and comparisons.

## Build

Dependencies:

- [TracingFieldLib](https://github.com/nicopietroni) (header only), with its
  `external_lib` (Eigen, libigl, Directional);
- [Dear ImGui](https://github.com/ocornut/imgui) sources;
- GLFW and GLEW installed (macOS: `brew install glfw glew`);
- a C++17 compiler and CMake ≥ 3.12.

Expected folder layout (the paths are relative, every CMakeLists finds the
others from here):

```
00_GeoProjects/
├── TracingFieldLib/
│   ├── include/
│   └── external_lib/ (eigen-3.4.0, libigl, Directional)
└── developable_approximation/          <- this repository
    ├── extern/imgui/
    ├── developable_decomposer/  (also external/Clipper, external/triangle)
    ├── developable_include/
    ├── developable_solver/
    └── developable_statistics/
```

ImGui is searched in `developable_approximation/extern/imgui`,
`00_GeoProjects/extern/imgui`, `TracingFieldLib/external_lib/imgui`,
`00_GeoProjects/imgui` and `~/Desktop/imgui`; otherwise pass
`-DIMGUI_DIR=<path>`.

For each application:

```
cd developable_decomposer
mkdir build && cd build
cmake ..
make -j
```

Release with `-O3 -march=native` by default; `BUILD_MODE` and
`ENABLE_SANITIZER` at the top of each CMakeLists switch to Debug and to the
address / undefined behaviour sanitizers.

## developable_decomposer

```
./developable_decomposer mesh.obj [mesh.ffield] [batch] [options]
```

- `mesh.obj`: the input triangle mesh;
- `mesh.ffield`: optional cross field; without it the field is computed from
  the curvature;
- `batch`: runs the whole pipeline, saves all the results and exits; without
  it the interactive interface opens.

### Pipeline

1. cross field from the curvature, smoothed;
2. decomposition: paths traced along the field split the mesh into patches
   until every patch can be approximated by a developable ruled surface within
   the maximum error; then the unnecessary paths are removed and the remaining
   ones relaxed (spread more uniformly);
3. final smoothing of the mesh with the paths as features (reprojected on the
   surface);
4. with symmetry: the two halves are reassembled and the symmetry line is
   removed where the merged patches are still developable;
5. final ruled surface: global solve of all the patches (rulings, border and
   bending smoothness), iterated a few times;
6. remeshing along the rulings, flattening of the patches, export.

### Interface

**Conditions**

- *Sides*: maximum number of sides of a patch.
- *Developability*: *Local* (solve only the changed patches plus *Rings*
  rings of neighbours, faster) or *Global*; *Max Dev Error* (fraction of the
  bounding box diagonal). *Advanced*: ruling density and sampler used during
  the decomposition, smoothing weights of the solve during the decomposition.
- *Gaussian Curvature*: optional, maximum total curvature of a patch
  (degrees); a quick rejection of the patches that cannot be developable.

**Tools**

- *Batch Ruling*: the whole pipeline. *Symmetry* (plane x = 0), *Check Sym
  Line* (remove the symmetry line only where the merged patch is developable).
- *Decomposition*: *Samples* (tracing candidates), *Dyn Smooth Steps*
  (smoothing around each added path), *Relax Paths*, *Split When Remove*,
  *Final Smooth Steps* with *Smooth* and *Reproject*.
- *Final Ruled Surface*: *Optimization Steps* and *Convergence*, *Update
  Ruling* (recomputes only the final surface from the current decomposition,
  it can be run again after changing the parameters), *Line Smoothing*
  (smoothness of the patch borders), *Bend Smoothing* (smoothness of the
  bending across the rulings). *Advanced*: bilaplacian border, adaptive
  bending, anchor, reprojection, final ruling density and sampler.
- *Export*: *Save All Data*, *Save SVG*.

**Render**

- *Initial Mesh*: shading, coloring (by patch, error, ...), field and
  singularities, corners, symmetry plane.
- *Ruled Surface* and *UV Arrangement* (available after the final surface):
  coloring (uniform, by patch, distance to the original mesh) and rulings.

### Command line options

| Option | Meaning |
|---|---|
| `-devel E` | maximum developability error (fraction of the diagonal) |
| `-maxs N` | maximum number of sides of a patch |
| `-lrings N` | local solve with N rings of neighbours (`-1` global) |
| `-gauss DEG` | Gaussian curvature condition with this maximum |
| `-symmetry` / `-symnocheck` | symmetry; symmetry line removed without the developability check |
| `-relax` / `-norelax` | path relaxation |
| `-finalsplit` / `-nofinalsplit` | split the paths in the final removal |
| `-dss N` | dynamic smoothing steps |
| `-smoothfact F` | field smoothness |
| `-smoothnoproj` | final mesh smoothing without reprojection |
| `-ruleopt N` | ruling sampler of the decomposition (0 stochastic, 1 border) |
| `-iters N`, `-iteconv T` | final iterations and convergence threshold |
| `-optbend W`, `-optadapt N`, `-finadapt N` | bending smoothness (decomposition), adaptive bending (0 off, 1 on, 2 inverted) |
| `-adaptpatch` | adaptive bending from the patch average anisotropy |
| `-bordarc`, `-bordmono` | border sampler: arc length parameter, monotone parameter |
| `-threads N` | threads of the condition updates (default: all the cores) |
| `-svg` | also save the SVG in batch |

### Output

In the folder `<mesh>_D<error>_S<smoothness>[_sym][_split]`:

| File | Content |
|---|---|
| `<mesh>_layout.obj`, `.ffield`, `.patch` | mesh, field and patch layout (input of `developable_solver`) |
| `<mesh>_developable.obj` (+ `.mtl`, `_text.bmp`) | final ruled surface remeshed along the rulings, with the flattening as UV |
| `<mesh>_deformed.obj`, `_deformed_ref.obj` | solved surface (on the input mesh and on the refined one) |
| `<mesh>_rem.obj`, `_shell.obj` | remeshed surface, boolean parts |
| `<mesh>_layout.svg` | flattened patches (with `-svg` or *Save SVG*) |
| `<mesh>_setup.txt` | all the parameters of the run |
| `*.png` | screenshots and error map |

## developable_solver (debug)

Computes the ruled surface on a given patch layout, step by step:

```
./developable_solver mesh_layout.obj mesh_layout.ffield mesh_layout.patch
```

From the interface: *Parametrize* → *Prepare Submeshes* → *Refine
Developability* → *Optimize Developability*, or *Batch Process*.

`developable_solver/TestVSVoro` holds the layouts used for the comparisons
with VSA and Voronoi decompositions (`<model>_VSA`, `<model>_Voro`) and the
corresponding results of the decomposer (`<model>_D0.025_S0.00`), on the models
7, 13, 15, 16, shirt, torus and trebol. For example:

```
./developable_solver ../TestVSVoro/16_Voro/16_layout.obj ../TestVSVoro/16_Voro/16_layout.ffield ../TestVSVoro/16_Voro/16_layout.patch
```

## developable_statistics (debug)

Prints the Hausdorff distance, length of the borders, number of patches and
the ARAP / conformal distortion (average and maximum) of a result:

```
./developable_statistics mesh_layout.obj mesh_developable.obj
```

## License

Non-commercial license, see [LICENSE](LICENSE). For commercial licensing
contact Nico Pietroni (nico.pietroni@gmail.com).
