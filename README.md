# Bricklayers

A unified G-code post-processor for experimental interlocking and non-planar FDM printing.

This project is a substantial rewrite of [TengerTechnologies/Bricklayers](https://github.com/TengerTechnologies/Bricklayers), originally developed by Roman Tenger. It consolidates the four upstream scripts into a single Python implementation, incorporates selected improvements proposed by the community, and introduces additional algorithms inspired by related projects.

The main goals are geometric correctness, reliability, computational efficiency and maintainability.

## Features

| Mode | Description |
|---|---|
| `brick` | Staggers adjacent perimeters vertically to create interlocking layers. |
| `interlocking-perimeters` | Applies configurable periodic Z modulation to internal and external perimeters. |
| `interlocking-infill` | Applies configurable periodic Z modulation to infill. |
| `wall-zigzag` | Replaces adjacent internal perimeters with interconnected zigzag paths in the XY plane. |
| `zaa` | Z anti-aliasing: approximates sloped surfaces through variable-height extrusion to reduce stair-stepping. |

Modes can be combined in a single invocation. They share the original geometry, printer state and extrusion model.

## Installation

Requires Python 3.10 or later. ASCII G-code processing uses only the Python standard library.

```bash
git clone https://github.com/StefanoBalocco/Bricklayers.git
cd Bricklayers
chmod +x bricklayers.py
./bricklayers.py --help
```

### Binary G-code

Binary G-code support requires the optional `pybgcode` Python bindings from Prusa's [libbgcode](https://github.com/prusa3d/libbgcode) project. The module is imported only when a binary file is encountered.

Binary files are identified by their `GCDE` signature. Decoding and encoding use the Python bindings directly. The original file is preserved until the entire operation succeeds.

## Usage

### Individual modes

```bash
./bricklayers.py --mode brick model.gcode
./bricklayers.py --mode interlocking-perimeters model.gcode
./bricklayers.py --mode interlocking-infill model.gcode
./bricklayers.py --mode wall-zigzag model.gcode
./bricklayers.py --mode zaa model.gcode
```

### Combining modes

Multiple modes can be specified using a comma-separated list or repeated `--mode` arguments.

```bash
./bricklayers.py --mode brick,zaa model.gcode
./bricklayers.py --mode brick --mode zaa model.gcode
```

The internal processing order is deterministic and independent of the command-line argument order:

1. Wall zigzag reconstruction.
2. Brick layer staggering.
3. Periodic perimeter modulation.
4. Periodic infill modulation.
5. Z anti-aliasing.

The transformations are coordinated within a shared processing pipeline.

When transformations overlap:

- Wall zigzag reconstruction takes precedence on the paired internal perimeters it replaces. Brick staggering and periodic perimeter modulation operate on eligible remaining paths.
- Brick layer offsets and periodic perimeter modulation combine within geometric limits.
- Brick staggering of eligible concentric infill and periodic infill modulation share the same bounded Z correction.
- Z anti-aliasing takes priority over periodic modulation on eligible sections of sloped external perimeters and follows compatible top surfaces. Periodic modulation remains active on eligible non-sloped sections of the same perimeter, with a gradual fade near ZAA regions over a distance based on the nozzle diameter and bead width.

### Choosing a combination

| Modes | Intended effect |
|---|---|
| `brick,zaa` | Staggered internal walls and smoother sloped surfaces. |
| `brick,interlocking-infill,zaa` | Staggered walls, non-planar infill and surface smoothing. |
| `brick,interlocking-infill,zaa,wall-zigzag` | Zigzag connections between eligible internal wall pairs, staggered remaining perimeters, non-planar infill and surface smoothing. |
| `brick,interlocking-perimeters,interlocking-infill,zaa,wall-zigzag` | All five strategies, with geometric limits and local precedence. |

A broad combination for combining wall reinforcement, infill modulation and surface finish is:

```bash
./bricklayers.py --mode brick,interlocking-infill,zaa,wall-zigzag model.gcode
```

`brick` staggers perimeter heights along Z; `wall-zigzag` connects adjacent internal contours in XY, replacing their original paths. Their combination therefore allocates the two techniques to different eligible paths. Selecting `brick,interlocking-infill,zaa` instead prioritizes Z staggering across the internal perimeter stack.

`interlocking-perimeters` adds periodic Z modulation to eligible walls, including external perimeters. It is most relevant when wall modulation itself is the objective; ZAA takes precedence locally on eligible inclined external surfaces, while periodic modulation fades in on adjacent eligible non-sloped sections. Select modes according to the desired geometry and surface finish. Selecting more modes changes the available transformations and their precedence, rather than adding a fixed amount of reinforcement.

### Slicer integration and firmware detection

Add the following command to the slicer's post-processing scripts field, adjusting the path as necessary:

```bash
/usr/bin/python3 /path/to/bricklayers.py --mode brick,zaa;
```

The slicer supplies the input filename automatically.

The parser recognizes layer and feature markers used by PrusaSlicer, SuperSlicer, OrcaSlicer and Bambu Studio.

Modal movement and extrusion semantics are derived from the input G-code. The parser uses firmware metadata in the file to resolve differences between Marlin and Klipper. Files with no such metadata are processed when both interpretations agree on the extrusion mode of every motion containing an E word.

Inspect the exported, post-processed G-code in a toolpath viewer before printing.

### Output handling

By default, the input file is replaced atomically after successful processing. To preserve the original:

```bash
./bricklayers.py --mode brick --output modified.gcode model.gcode
```

To process without saving changes:

```bash
./bricklayers.py --mode brick --dry-run model.gcode
```

The output records nominal layer planes, transformed paths and processing history. Subsequent invocations can apply additional modes to eligible paths while preserving previously transformed geometry. Repeating the same mode on the same recorded layer range preserves the existing result.

```bash
./bricklayers.py --mode brick --output bricked.gcode model.gcode
./bricklayers.py --mode zaa --output finished.gcode bricked.gcode
```

Combining modes in one invocation gives the planner access to the full original geometry and all selected transformations together.

### Selected command-line options

| Option | Description |
|---|---|
| `--mode` | Select one or more processing modes. |
| `--output FILE` | Write the result to a separate file. |
| `--dry-run` | Process without modifying the input. |
| `--debug` | Enable diagnostic logging. |
| `--start-layer N` | First printable layer to process, one-based. |
| `--end-layer N` | Last printable layer to process, inclusive. |
| `--exclude-layers LIST` | Exclude individual layers or ranges, e.g. `3,7-10`. |
| `--layer-height MM` | Assert a regular layer height; actual deposition heights are used internally. |
| `--extra-flow PERCENT` | Reference percentage for automatic brick flow compensation. Default: 5. |
| `--extrusion-multiplier VALUE` | Explicit brick flow multiplier. |
| `--nozzle-diameter MM` | Override the detected nozzle diameter. |
| `--line-width MM` | Override the fallback extrusion width. |
| `--clearance MM` | Additional travel clearance above raised material. Default: 0.05 mm. |
| `--z-feed MM/MIN` | Feed rate for generated Z-only movements. |
| `--curve-tolerance MM` | Maximum continuous-wave interpolation error. Default: 0.005 mm. |
| `--max-segment-length MM` | Maximum adaptive segment length. Default: 2 mm. |
| `--no-merge-collinear` | Disable merging of compatible collinear movements. |
| `--zigzag-length MM` | Zigzag segment length. Default: 0.4 mm. |
| `--max-wall-gap MM` | Maximum separation between adjacent walls. Default: 0.8 mm. |
| `--zaa-min-slope DEG` | Minimum slope for Z anti-aliasing. Default: 1°. |
| `--zaa-max-slope DEG` | Maximum slope for Z anti-aliasing. Default: 45°. |

Waveform parameters:

| Option | Description |
|---|---|
| `--wall-amplitude`, `--wall-frequency`, `--wall-direction` | Perimeter modulation settings. |
| `--infill-amplitude`, `--infill-frequency`, `--infill-direction` | Infill modulation settings. |
| `--perimeter-function`, `--infill-function` | Select sine, triangle, trapezoidal or sawtooth. |
| `--alternate-loops` | Alternate the phase of perimeter modulation. |
| `--max-step-size` | Per-layer modulation taper parameter. |

Run `./bricklayers.py --help` for the complete list of parameters.

## Architecture and rewrite

The original implementations have been consolidated into a single script, with a shared G-code parser, modal state tracker, geometry processing pipeline and output writer.

| Original script | Equivalent mode |
|---|---|
| `bricklayers.py` | `brick` |
| `bricklayersNonPlanarInfill.py` | `brick,interlocking-infill` |
| `NonPlanarInterlockingWalls.py` | `interlocking-perimeters`, `interlocking-infill` |
| `vertical_bricklayers.py` | `wall-zigzag` |

### G-code processing and reliability

- Shared semantic parser for both the lightweight metadata pass and the full event stream, including modal coordinates, feed rates and absolute or relative extrusion.
- Automatic detection of modal extrusion semantics from the input file.
- Independent representation of nominal layer planes and actual three-dimensional deposition coordinates, including variable layer heights and non-planar paths.
- Layer metadata and source path geometry determine each transformation’s applicability.
- Support for linear and supported XY-plane circular movements (`G0`, `G1`, `G2`, `G3`).
- Separate tracking of source and generated printer states, preservation of unrelated commands and restoration of modal state.
- Validation of supported input, atomic file replacement, preservation of permission bits and detection of concurrent input modifications.
- Processing metadata embedded in modified G-code, processing history and preservation of previously transformed paths and diagnostic logging through standard error.

### Performance and memory

The processor performs an initial metadata scan followed by geometry processing through a sliding window of adjacent layers. The active geometry and event buffers are retained in a sliding window.

- Removal of NumPy and other mandatory external dependencies.
- Direct state updates without reparsing generated G-code.
- Copy-on-write state snapshots shared between consecutive events.
- Lightweight metadata scanning reuses state and event objects; full parsing retains copy-on-write snapshots.
- Shared sparse segment index for contour and deposited-bead geometry.
- Cached contour relationships for perimeter numbering and zigzag pairing, with separate acceptance criteria.
- Adaptive curve segmentation based on geometric error, with explicit handling of waveform corners and discontinuities.
- Removal of redundant modal coordinates and merging of compatible collinear generated movements.
- Compensation for accumulated extrusion rounding errors.
- Lazy loading of binary G-code bindings.

### Geometric processing

- Perimeters are classified by their geometric relationship to neighbouring contours.
- Shared three-dimensional motion segments carry original Z and extrusion progress through geometry, travel and wiping.
- Local offset proposals, geometric limits, extrusion metering and motion generation use a common planning pipeline.
- Perimeter reordering is automatic when the geometry and travel/retraction constraints permit it. Travel, retraction, unretraction and wiping are reconstructed when necessary.
- Verified 100% infill is automatically eligible for brick layer staggering when its paths form compatible adjacent, nested closed rings.
- Local coverage maps help determine whether material can be raised without extending beyond the supported geometry of the next layer.
- Extrusion is compensated according to the estimated deposition gap and bead cross-section, replacing the original fixed first-layer and last-layer multipliers.
- Travel planning uses estimated deposition heights to determine clearance. Existing travel movements can carry Z transitions, reducing separate vertical movements.
- Z anti-aliasing estimates surface slopes from neighbouring layer outlines, applying bounded height corrections and extrusion compensation to compatible surface paths.

Geometric checks use conservative approximations of deposited bead geometry and clearance.

## Upstream pull requests

The rewrite incorporates ideas and functionality from several pull requests submitted to the original project. Changes have been adapted or reimplemented within the shared architecture.

| Pull request | Contributor / repository | Incorporated functionality |
|---|---|---|
| [#6](https://github.com/TengerTechnologies/Bricklayers/pull/6) | [ShaneDelmore/Bricklayers](https://github.com/ShaneDelmore/Bricklayers) | Automatic layer-height detection from G-code metadata. |
| [#11](https://github.com/TengerTechnologies/Bricklayers/pull/11) | [drkpxl/Bricklayers](https://github.com/drkpxl/Bricklayers) | Extended slicer compatibility, feature detection and Z restoration. |
| [#12](https://github.com/TengerTechnologies/Bricklayers/pull/12) | [theAntaegonist/Bricklayers](https://github.com/theAntaegonist/Bricklayers) | SuperSlicer internal perimeter detection. |
| [#25](https://github.com/TengerTechnologies/Bricklayers/pull/25) | [rdv0011/Bricklayers](https://github.com/rdv0011/Bricklayers) | Slicer environment metadata and additional feature markers. |
| [#26](https://github.com/TengerTechnologies/Bricklayers/pull/26) | [iitggithub/Bricklayers](https://github.com/iitggithub/Bricklayers) | Binary G-code support, reimplemented using optional Python bindings. |
| [#68](https://github.com/TengerTechnologies/Bricklayers/pull/68) | [L-A-Sutherland/Bricklayers](https://github.com/L-A-Sutherland/Bricklayers) | Island-aware vertical interconnection, adjacent perimeter detection and overhang handling. |
| [#90](https://github.com/TengerTechnologies/Bricklayers/pull/90) | [gingerbreadassassin/Bricklayers](https://github.com/gingerbreadassassin/Bricklayers) | Logging permission issues addressed through stderr-based logging. |
| [#94](https://github.com/TengerTechnologies/Bricklayers/pull/94) | [Mr-Clear/Bricklayers](https://github.com/Mr-Clear/Bricklayers) | Linux-compatible script execution and line endings. |

Other relevant contributions were reviewed: [#10](https://github.com/TengerTechnologies/Bricklayers/pull/10) by [wolfwood](https://github.com/wolfwood/Bricklayers), [#17](https://github.com/TengerTechnologies/Bricklayers/pull/17) by [Alex-C-EE](https://github.com/Alex-C-EE/Bricklayers-Optimized-File), and [#49](https://github.com/TengerTechnologies/Bricklayers/pull/49) by [mubeenkhan94](https://github.com/mubeenkhan94/Bricklayers). Their binary conversion, unified processing, buffering and advanced geometry solutions were considered, but their implementations were superseded by the new architecture.

## Related projects and acknowledgements

### [GeekDetour/BrickLayers](https://github.com/GeekDetour/BrickLayers)

A Python reimplementation with substantial work on practical printing behaviour. Ideas adopted and adapted include geometric perimeter depth classification, perimeter reordering, reconstruction of travel and wiping, selective layer processing and identifiable processing metadata. Its published PrusaSlicer G-code samples have also been used for regression testing.

### [erkexzcx/corbel](https://github.com/erkexzcx/corbel)

A Rust implementation of Bricklayers and Z anti-aliasing with extensive work on deposition geometry, extrusion compensation and collision avoidance.

Ideas adopted and adapted include:

- Carrying Z transitions on existing travel movements.
- Geometric numbering of perimeter stacks.
- Geometry-dependent extrusion and flow compensation.
- Local detection of wall endings and surface coverage.
- Spatial representation of deposited material and obstacle-aware travel clearance.
- Brick layers applied to concentric infill.
- Circular G-code movement support.
- Processing provenance for repeat-safe transformation.
- Z anti-aliasing.

The Python implementation is an independent adaptation of these ideas.

The Z anti-aliasing work also builds on concepts explored by [adob/BambuStudio-ZAA](https://github.com/adob/BambuStudio-ZAA), [Theaninova/GCodeZAA](https://github.com/Theaninova/GCodeZAA) and [Anti-aliasing for fused filament deposition](https://arxiv.org/abs/1609.03032) by Song et al.

### [todstelzer/Bricklayers-Bambulab](https://github.com/todstelzer/Bricklayers-Bambulab)

An upstream fork reviewed for its Bambu-specific feature marker handling. Its marker recognition overlaps with the shared parser.

### [Prusa Research — libbgcode](https://github.com/prusa3d/libbgcode)

Provides the optional Python bindings used for binary G-code decoding and encoding.

## Future works

### Alternating wall-zigzag phase and local extrusion compensation

Alternate the zigzag phase between successive layers of the same perimeter pair so that longitudinal segments occupy the complementary positions of the preceding layer. Anchor the phase to the geometry of the contours, independently of seam placement, and coordinate it with the existing alternation of perimeter pairs.

Use the deposited-material height map to meter extrusion along each segment. The first zigzag layer starts from its actual supporting surface. On subsequent layers, shared segments have a nominal deposition gap of one layer, while complementary segments that were omitted in the preceding layer may have a gap of two layers. For constant layer height and an ideal rectangular bead cross-section, the latter require approximately twice the nominal extrusion per unit length. Calculate the actual extrusion from the local gap and bead geometry, accounting for partial overlap, variable layer height and material deposited by neighbouring paths.

Coordinate phase, local flow, nozzle clearance and volumetric flow limits with transitions into and out of zigzag regions. Close the final phase of each wall region to achieve continuous coverage. Evaluate the resulting coverage, material distribution and mechanical interlocking against the existing zigzag strategy.

## Testing and experimental status

Run the regression suite from the repository root:

```bash
python3 -m unittest discover -s tests -v
```

Development validation includes synthetic G-code regression tests and a [two-layer excerpt](https://github.com/GeekDetour/BrickLayers/blob/59e581e364/sample_gcode/Sample_BrickLayersChallengeSimple_5walls.gcode#L925-L1176) of PrusaSlicer output published by GeekDetour, with reconstructed initial state and configuration metadata. Regression tests cover modal state handling, firmware detection, mode composition, extrusion, arc movements, layer exclusion, geometric transformations, travel clearance and file integrity.

The processing pipeline handles single-tool, layer-by-layer G-code with linear and supported XY-plane circular moves, including existing non-planar paths. Regression tests also cover sequential processing and preservation of previously transformed paths. Collision and nozzle clearance checks use estimated deposition geometry. Binary conversion tests use simulated `pybgcode` bindings.

Testing so far has been software-based. The printing strategies are experimental; inspect the resulting toolpaths before printing.

Special thanks to Roman Tenger, the upstream contributors, GeekDetour, erkexzcx and the wider 3D printing community for their work on experimental extrusion strategies.
