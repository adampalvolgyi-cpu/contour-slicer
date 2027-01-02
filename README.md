# Topological Contour Slicer

**Blender add-on for extracting contour lines from 3D meshes, annotating elevations, and reconstructing terrain.**

Turn a terrain model, a survey mesh, or a photogrammetry surface into editable contour geometry directly in Blender. Work from vertical elevation slices or cross-sections along another world axis, clean the result, add survey-style altitude labels, and export vector or raster drawings for architectural workflows.

**Current public release:** 3.5.2 · **Blender:** 4.2 or newer (declared minimum; verified on Blender 4.3.2) · **License:** MIT

### Project website

[Contour Slicer for Blender – features, installation and documentation](https://adampalvolgyi-cpu.github.io/contour-slicer/)


## Features

| Tool | Purpose |
| --- | --- |
| Contour slicing | Cut a mesh with evenly spaced parallel planes along the world X, Y, or Z axis. |
| Major/minor lines | Separate every Nth contour into a major line object and the remainder into a minor line object. |
| Post-processing | Bridge nearby open endpoints, remove short connected contour paths, and apply Chaikin smoothing. |
| Elevation labels | Add editable text to every contour path, or one label per height along a transect. Configure text size, precision, suffix, orientation, alignment, and datum. |
| CAD-ready label geometry | Convert text to mesh lines, cut approximate gaps beneath labels, or merge label edges into the contour mesh. An optional local single-stroke font may be used. |
| Surface reconstruction | Build a continuous triangulated surface or architectural stepped terrain from contour constraints. Optionally add elevation-based colors or omit top/bottom height faces. |
| Format conversion | Switch between Blender mesh and curve objects; choose Poly, Bézier, or NURBS splines. |
| Export | Export the active mesh or curve as DXF, SVG, vector PDF, or PNG. |

All geometry and files are processed locally; the add-on does not require an API key, account, internet connection, or additional Python package.

## Installation

1. Download `contour_slicer-3.5.2.zip` from the repository's **Releases** section when using a packaged release. Alternatively, download the repository using **Code → Download ZIP**; the root contains a Blender extension manifest.
2. Open Blender 4.2+ and go to **Edit → Preferences → Get Extensions**.
3. Open the menu at the top right and choose **Install from Disk**, then select the downloaded ZIP.
4. Enable **Topological Contour Slicer** under Preferences → Add-ons if it is not already enabled.
5. In the 3D Viewport, press `N` to open the sidebar and select the **Contours** tab.

A single-file legacy installation is also possible: download `__init__.py`, save a local copy with a descriptive filename such as `contour_slicer.py`, use **Install from Disk**, and enable it under Add-ons. Do not enable both installations simultaneously.

Blender's official instructions: [Installing add-ons](https://docs.blender.org/manual/en/4.3/editors/preferences/addons.html).

## Quick start

### 1. Prepare and slice a mesh

Select your terrain mesh in Object Mode. If modifiers or Geometry Nodes change the shape, first make an evaluated mesh copy for slicing. Save a copy of the Blender project before making edits to contour geometry.

In **Contours → Slicing**:

- **Axis:** Z for normal elevation contours; X or Y for transverse/longitudinal cross-sections.
- **Step Size:** spacing between cut planes in Blender units.
- **Offset:** displacement of the first slicing plane relative to the normal interval. For example, a Z step of 0.50 and offset of 0.10 places the first cut 0.60 scene units above the mesh's minimum Z value.
- **Separate Major Lines:** divide every specified interval into one major and one minor contour object.
- Click **Cut Contours**.

The operator creates separate edge-only mesh geometry at the intersections of the source mesh with the slicing planes. The original source mesh remains unchanged.

### 2. Clean the contours

Select one of the resulting contour objects. The post-processing tools operate on the active mesh:

- **Healing Threshold / Heal Open Gaps:** connect nearby unmatched endpoints within the chosen distance. Use a small threshold relative to the contour spacing to avoid unwanted connections.
- **Min Length / Remove Short Contours:** remove connected edge paths whose total length is below the entered value.
- **Smooth Contours:** apply one Chaikin smoothing pass per click; successive clicks increase smoothness and vertex count.

Keep an unmodified backup of important contours. Post-processing modifies the active contour object and can change measured geometry. Use scene units consistently (the `Min Length (m)` label in the interface does not automatically convert units).

### 3. Annotate elevations

Open the collapsible **Contour Labels** panel. Choose **Size**, **Decimals**, and **Unit Suffix** (e.g. `m`, `ft`, or empty). **Scope** selects every curve path, or one label per height with a configurable interval. The **Alignment Line** can follow the automatically estimated peak-to-valley fall line or an explicit X/Y direction. Text can remain horizontal, follow the contour tangent, or align with the transect.

Enable **Custom Elevation Datum** if the model's zero is not its true site elevation. Set **Datum Height** to the known real elevation and **Reference Coord** to its corresponding coordinate along the slicing axis; **Set from 3D Cursor** copies the current cursor coordinate. The displayed value is:

`label elevation = datum height + contour coordinate − reference coordinate`

Click **Generate Labels**. Separate labels are organized beneath an Empty named after the active contour object, which keeps the Outliner organized.

- **Cut Gaps for Numbers:** removes nearby contour segments to make text more legible. This modifies the contour mesh and is approximate; keep a copy before using it.
- **Convert to Mesh Lines:** converts labels to loose strokes or glyph outline edges, without filled faces.
- **Merge Directly into Contours:** places the generated label edge geometry directly into the active mesh, making it easier to export the drawing with the text outlines. Consider using a copy for export so the underlying measured contours remain separate.

**Fonts:** The public package intentionally does not distribute the commercial ISOCP font. The normal label option uses Blender's built-in font. Select an optional locally licensed `.ttf` or `.otf` in **Optional Font** to use a different font, including a compatible single-stroke font if you already have permission to use it. Outline fonts yield glyph outlines, not true centerline strokes.

### 4. Reconstruct the terrain

If major and minor contours were split, join copies of both objects into one mesh before constructing a surface from all intervals. The surface operator takes the active edge mesh; use **Curve <-> Mesh** to convert curves first.

Under **Continuous Surface Generation**:
- Leave **Staircase Mode** disabled for a continuous triangulated surface.
- Enable it to create stepped plateaus and connecting risers between adjacent step levels.
- Enable **Apply Hypsometric Colors** for a material colored by elevation.
- Use **Exclude Top** and **Exclude Bottom** to omit faces at the extreme elevations when appropriate.
- Click **Build Solid Terrain**.

Despite the button's name, this constructs a terrain surface, not a guaranteed closed or watertight volume. Add a base, walls and appropriate mesh checks yourself if your intended output is a printable solid.

Reconstruction projects contours into a 2D coordinate plane, recenters their coordinates for numerical stability, runs constrained Delaunay triangulation with contour edges as constraints, then assigns elevation/depth from the source contour vertices (with nearest-source lookup for newly formed vertices). This is best suited to a height-field surface, not overlapping floors, caves, overhangs, or multiple heights at the same projected location.

### 5. Convert and export

Use **Spline & Format Conversion → Curve <-> Mesh** to switch the selected contour geometry between Blender mesh edges and curve splines. For curves, choose Poly, Bézier or NURBS in **Spline Type**.

Select the single contour object to export, or an export copy containing contour and merged label geometry. Under **Exporter**, choose:

| Format | Output |
| --- | --- |
| DXF | CAD entities in a configurable layer; native Poly, Bézier and NURBS spline serialization for supported curve objects, with evaluated edge output for meshes. |
| SVG | Vector line drawing projected along the current slicing axis, centered on a square canvas. Configurable stroke width. |
| PDF | Vector line drawing on a configurable square page in points. Configurable stroke width. Not a calibrated engineering print scale. |
| PNG | Raster line drawing on a white square image, with configurable resolution and stroke width. |

The exporters work on the **active object**, not automatically every object in the scene. The SVG, PDF and PNG outputs normalize the projected drawing to the canvas. For georeferenced/CAD coordinate work use DXF and check units, the coordinate reference system, and scale in the destination software. Exports do not embed a GIS coordinate reference system.

## Practical limitations

- Fine slicing intervals, very large scan meshes and high raster resolutions increase processing time and memory use. For PNG, start at 1024–2048 pixels instead of the maximum resolution.
- Post-processing, gap cutting, merging and format conversion alter the active mesh/selection. Work on copies of survey-grade data.
- Surface reconstruction can fill across gaps or unsuitable boundaries in sparse contours. Inspect the result closely before relying on it. It is not a certified survey or GIS processing system.
- Separate text and the source mesh are not automatically included when exporting a contour object; merge labels into an export copy when required.
- The extension declares Blender 4.2 as its minimum. Linux Blender 4.3.2 was tested headlessly; Windows, macOS, interactive panel drawing, other versions and large real-world scans have not been independently verified for this public build.

## Development and testing

The current public release is based on version 3.5.1 and does not include older experimental sources or proprietary font data. The `blender_manifest.toml` file provides the installable extension metadata. `__init__.py` contains the add-on registration, operators, and panel.

Run the included headless smoke test from the repository root using Blender:

```sh
blender -b --factory-startup --python-exit-code 1 --python smoke_test.py
```

The test constructs a synthetic slope and exercises axis slicing, major/minor separation, continuous and stepped reconstruction, labels, post-processing, conversion and all four export formats. It does not use or distribute real terrain surveys.

Build an installable release ZIP using Blender's extension tooling:

```sh
blender --command extension build
blender --command extension validate contour_slicer-3.5.2.zip
```

The GitHub repository is the source distribution. This project is not represented as an approved listing on the Blender Extensions Platform.

## Reporting problems

Please include your Blender version, OS, the steps to reproduce, approximate mesh complexity, slicing axis/step, and any relevant Blender console error. Share only synthetic or rights-cleared examples; never include private survey information or third-party assets without permission.

## Author and license

Created by **Ádám Pálvölgyi**. The project was developed with AI assistance, beginning with Gemini prototypes and later refined with OpenAI's Codex. The author's current public version is published here; earlier development experiments are not included.

The add-on source and original project documentation are distributed under the [MIT License](LICENSE), as in the prior distribution. Blender is a separate project. Third-party fonts and user-supplied meshes are not licensed by this repository.
