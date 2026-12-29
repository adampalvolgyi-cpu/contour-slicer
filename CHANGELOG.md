# Changelog

## 3.5.2 — public release

Based on the author's 3.5.1 source.

- Packaged as an installable Blender extension with manifest, MIT license, documentation and reproducible headless smoke test.
- Removed the previous proprietary embedded typeface from the distributable package. Labels default to Blender's built-in font; an optional locally licensed font can be selected.
- Text-to-mesh conversion retains loose strokes and glyph boundary edges while excluding internal face triangulation.
- Fixed projected coordinates for stepped terrain reconstruction on the X and Y slicing axes.
- Improved wording of merged-label status reporting. No service credentials, external data, or model assets are included.

## 3.5.1 — development baseline (source not published separately)

- Contour Labels moved into its own collapsible section.
- Simplified header and left-aligned text.

The 3.5 development series introduced dense contour labeling, mesh-line labels, optional merging and gap clearing; earlier iterations added custom elevation datums, transect alignment, native DXF curve output, and SVG/PDF/PNG exporters. Earlier Gemini experiments are not included in this repository.
