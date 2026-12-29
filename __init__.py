# Description: This Blender addon slices mesh objects into 2D contour lines along the X, Y, or Z axes
# and reconstructs them into continuous 3D solid surfaces using 2D Constrained Delaunay Triangulation (CDT).
# It features automated floating-point precision normalization, edge constraint support, Chaikin smoothing,
# clean parent-grouped FONT curve altitude labeling, gap healing, format conversion, and multi-format exporting.

# Version: 3.5.2 - Public release: removes a proprietary embedded font, supports optional local fonts and built-in text, and keeps only glyph boundary or loose edges when converting text to line meshes, and fixes the projected coordinates of X/Y stepped surfaces.
# Version: 3.5.1 - Separated Contour Labels into its own standalone layout box, removed '(ISOCP)' from title, and left-aligned header text.
# Version: 3.5.0 - Integrated embedded ISOCP 1-line default font (base64 self-contained), added 1-line wireframe mesh conversion, direct contour mesh merging, contour line gap cutting beneath numbers, and collapsible UI panel (collapsed by default).
# Version: 3.4.0 - Added every-curve labeling scope, horizontal text orientation mode, and custom benchmark elevation datum with one-click 3D cursor height anchoring.
# Version: 3.3.0 - Implemented transect-aligned topographical contour labeling with automatic peak-to-valley fall-line projection, cartographic orientation flip correction, customizable typography scale, display intervals, decimals, and clean Empty container grouping.
# Version: 3.2.0 - Added native vector DXF export for Curve objects supporting NURBS, Bézier, and Poly splines, with automatic degree, knot vector, control point weight, and polyline entity output. Updated poll methods across DXF, SVG, PDF, and PNG exporters to support both Mesh and Curve objects.
# Version: 3.1.0 - Refactored altitude label generator to be 100% procedural in Geometry Nodes via Repeat Zone. Exposed rotation, scale, display interval, and decimals directly in the modifier. Simplified panel UI to only contain the 'Generate Labels' button. Renamed conversion button to 'Curve <-> Mesh'.
# Version: 3.0.1 - Fixed staircase mode double-height steps by using round() to prevent floating point floor errors when snap heights are slightly below integer multiples.
# Version: 3.0.0 - All label settings (scale, gap, rotation mode, fixed angle, decimals) moved to Geometry Nodes modifier parameters. Panel reduced to font-path picker + Generate button. Added get_modifier_input helper to preserve user values on re-run. Font path property enables isocp/single-stroke fonts.
# Version: 2.9.1 - Fixed straight line bridging in gapped curves by switching Geometry Nodes deletion to the EDGE domain, and added Horizontal and Fixed Angle label rotation modes.
# Version: 2.9.0 - Implemented procedural contour labeling using Geometry Nodes on the contour object, utilizing a joined labels object for non-destructive, adjustable gap carving and viewport integration.
# Version: 2.8.0 - Removed Geometry Nodes labels approach, replaced with non-destructive FONT curve objects grouped under a clean parent Empty, fixed all visual layout gaps/separators, and optimized layout spacing.
# Version: 2.7.0 - UI cleanup removing margins/separators, reworked altitude labels to run on Geometry Nodes directly on the contour lines object utilizing invisible anchor points, aligned horizontally in top view, and automatically pathing perpendicular to peak/valley slopelines or X-axis on flat grounds.
# Version: 2.6.0 - Fixed PDF locale decimal comma bug, added customizable properties to DXF/SVG/PDF/PNG exporters, stacked exporter buttons vertically, and added a topological short-loop deletion filter.
# Version: 2.5.2 - Fixed NameError traceback on addon load by removing undefined/unused classes from the registration tuple.
# Version: 2.5.1 - Integrated dynamic update callback to spline_type to convert curve formats instantly upon clicking, and added native vector SVG, PDF, and high-resolution raster PNG exporters.
# Version: 2.5.0 - Upgraded Geometry Nodes label generator to expose parameters directly in the Modifier stack, added 3-part spline select buttons, unified top/bottom excludes, replaced heal gaps with an explicit Post-Processing button, and refined the panel aesthetics.
# Version: 2.4.1 - Fixed String-to-Curves vertical alignment 'MIDDLE' enum error and implemented cartographic straight-line parallel height labels.
# Version: 2.4.0 - Cleaned UI checkboxes into direct action buttons, resolved the Chaikin loop cusp/peak smoothing bug, implemented horizontal step flooring for clean staircase profiles, added top/bottom plane exclusions, relocated gap healing, and added Spline Type conversion.
# Version: 2.3.1 - Fixed layout drawing crash caused by invalid 'MOD_GEODATA' icon, restoring the missing surface generation UI.
# Version: 2.3.0 - Removed adaptive bisection, fixed BMesh vertices AttributeError, added post-slice weld/smoothing on active objects, implemented Geometry Nodes procedural height label system, and added format conversion.
# Version: 2.2.1 - Fixed class validation error in Blender 5.0+ by removing 'TITLE' from EXPORT_OT_contours_dxf's bl_options.
# Version: 2.2.0 - Added adaptive slicing, Chaikin-smoothing, hypsometric coloring, CAD DXF exporter, major/minor categorization, altitude labels, gap healing, and volumetric staircase mode.
# Version: 2.1.0 - Added contour slicing offset, removed section numbering from UI, updated author to Ádám Pálvölgyi.
# Version: 2.0.3 - Fixed scaling issue by copying the original contour object's world matrix to the generated solid surface.
# Version: 2.0.2 - Fixed large coordinate float precision errors, added constrained edge support, optimized height mapping, and streamlined registration.
# Version: 2.0.1 - Fixed output_type argument in delaunay_2d_cdt from list to integer.
# Version: 2.0.0 - Original release of Topological Contour Slicer.

bl_info = {
    "name": "Topological Contour Slicer",
    "author": "Ádám Pálvölgyi",
    "version": (3, 5, 2),
    "blender": (4, 2, 0),
    "location": "View3D > N Panel > Contours",
    "description": "Slices contours and generates continuous or stepped surfaces using advanced topological operations.",
    "category": "Object",
}

import bpy
import bmesh
import mathutils
import bpy_extras
import math
import os
from mathutils.kdtree import KDTree
from mathutils import Vector, Quaternion, Matrix


# Optional fonts are loaded from the user's local installation.
# No third-party font files are bundled or downloaded.
def get_label_font(font_path):
    if font_path:
        try:
            path = bpy.path.abspath(font_path)
            if os.path.isfile(path):
                return bpy.data.fonts.load(path, check_existing=True)
        except (RuntimeError, ValueError, OSError):
            pass
    return None  # New font curves use Blender's built-in font.


def update_spline_type(self, context):
    obj = context.active_object
    if obj and obj.type == 'CURVE':
        if obj.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
        bpy.ops.object.mode_set(mode='EDIT')
        bpy.ops.curve.select_all(action='SELECT')
        bpy.ops.curve.spline_type_set(type=self.spline_type)
        bpy.ops.object.mode_set(mode='OBJECT')

def f_str(val):
    # Enforces standard dot decimal separator regardless of host OS language locale
    return f"{val:.4f}".replace(',', '.')

class ContourSlicerProperties(bpy.types.PropertyGroup):
    step_size: bpy.props.FloatProperty(
        name="Step Size",
        description="Distance between each contour line",
        default=1.0,
        min=0.001,
        step=1
    )
    offset: bpy.props.FloatProperty(
        name="Offset",
        description="Shift the slicing start height",
        default=0.0,
        step=1
    )
    axis: bpy.props.EnumProperty(
        name="Axis",
        description="Axis to slice along",
        items=[
            ('X', "X Axis", "Slice along the X axis"),
            ('Y', "Y Axis", "Slice along the Y axis"),
            ('Z', "Z Axis", "Slice along the Z axis")
        ],
        default='Z'
    )
    # Major/Minor
    use_major_minor: bpy.props.BoolProperty(
        name="Separate Major Lines",
        description="Separate contours into major and minor objects",
        default=False
    )
    major_interval: bpy.props.IntProperty(
        name="Major Interval",
        description="Every Nth line is categorized as a Major contour line",
        default=5,
        min=2
    )
    # Gap Healing
    healing_threshold: bpy.props.FloatProperty(
        name="Healing Distance",
        description="Maximum distance allowed to bridge open vertices",
        default=1.0,
        min=0.001
    )
    # Small Loop Purging
    min_line_length: bpy.props.FloatProperty(
        name="Min Length (m)",
        description="Remove contour lines shorter than this length",
        default=1.0,
        min=0.0
    )
    # Staircase Mode
    staircase_mode: bpy.props.BoolProperty(
        name="Staircase Mode",
        description="Extrude contours into separate architectural landscape steps",
        default=False
    )
    # Exclusions
    exclude_top_faces: bpy.props.BoolProperty(
        name="Exclude Top",
        description="Do not generate horizontal faces at the absolute maximum elevation",
        default=False
    )
    exclude_bottom_faces: bpy.props.BoolProperty(
        name="Exclude Bottom",
        description="Do not generate horizontal faces at the absolute minimum elevation",
        default=False
    )
    # Colors
    use_hypsometric: bpy.props.BoolProperty(
        name="Apply Hypsometric Colors",
        description="Apply mountain-style elevation coloring to the generated terrain",
        default=False
    )
    # Altitude Labels
    label_scale: bpy.props.FloatProperty(
        name="Label Size",
        description="Font size of the generated altitude labels",
        default=0.5,
        min=0.01,
        step=0.1
    )
    label_interval: bpy.props.IntProperty(
        name="Label Interval",
        description="Every Nth contour line receives an altitude label (in One per Height scope)",
        default=1,
        min=1
    )
    label_decimals: bpy.props.IntProperty(
        name="Decimals",
        description="Number of decimal digits for elevation text",
        default=0,
        min=0,
        max=4
    )
    label_target_mode: bpy.props.EnumProperty(
        name="Scope",
        description="Target curves to receive altitude numbers",
        items=[
            ('ALL_CURVES', "Every Curve", "Place an altitude label on every curve loop in the object"),
            ('ONE_PER_HEIGHT', "One per Height", "Place a label once per elevation level along the alignment line"),
        ],
        default='ALL_CURVES'
    )
    label_align_mode: bpy.props.EnumProperty(
        name="Alignment Line",
        description="Method to align label positions across contour lines",
        items=[
            ('AUTO', "Steepest Slope", "Align along steepest slope line from peak to valley"),
            ('X', "X Axis", "Align along a straight line in the X direction"),
            ('Y', "Y Axis", "Align along a straight line in the Y direction"),
        ],
        default='AUTO'
    )
    label_rotation_mode: bpy.props.EnumProperty(
        name="Text Orientation",
        description="Orientation of the text labels",
        items=[
            ('HORIZONTAL', "Horizontal", "Keep text flat and horizontal"),
            ('ALIGNED', "Follow Line", "Rotate text along the contour line (upright)"),
            ('TRANSECT', "Along Fall-Line", "Rotate text along the alignment slope line"),
        ],
        default='HORIZONTAL'
    )
    label_unit: bpy.props.StringProperty(
        name="Unit Suffix",
        description="Unit suffix added after elevation numbers (e.g. m, ft, or leave empty)",
        default="m"
    )
    label_font_path: bpy.props.StringProperty(
        name="Optional Label Font",
        description="Use a locally licensed font file (.ttf or .otf); leave empty for Blender's built-in font",
        subtype='FILE_PATH',
        default=""
    )
    # Custom Elevation Datum
    use_custom_datum: bpy.props.BoolProperty(
        name="Custom Datum",
        description="Calculate elevations relative to a custom benchmark datum height",
        default=False
    )
    datum_elevation: bpy.props.FloatProperty(
        name="Datum Height",
        description="Target real-world elevation assigned at the reference coordinate (e.g. 85.0m)",
        default=85.0
    )
    datum_coord: bpy.props.FloatProperty(
        name="Reference Coord",
        description="Physical coordinate height in Blender matching the datum height",
        default=0.0
    )
    # UI Collapsible Toggle
    show_labels_panel: bpy.props.BoolProperty(
        name="Show Contour Labels",
        description="Toggle collapsible contour labels section in the UI",
        default=False
    )
    # Mesh Line Conversion & Direct Merging
    convert_to_mesh_lines: bpy.props.BoolProperty(
        name="Convert to Mesh Lines",
        description="Convert labels to loose strokes or glyph outlines, without filled faces",
        default=False
    )
    merge_with_contours: bpy.props.BoolProperty(
        name="Merge with Contours",
        description="Merge label lines directly into the contour lines mesh object",
        default=False
    )
    # Gap Cutting
    carve_gaps: bpy.props.BoolProperty(
        name="Cut Gaps for Numbers",
        description="Cut out gaps in the contour lines where numbers are placed so lines do not cross numbers",
        default=True
    )
    gap_size: bpy.props.FloatProperty(
        name="Gap Padding",
        description="Padding radius around each number to cut from contour lines",
        default=0.6,
        min=0.05
    )

    # Curve Options
    spline_type: bpy.props.EnumProperty(
        name="Spline Type",
        description="Type of splines for the curve",
        items=[
            ('POLY', "Poly", "Linear segments (Poly)"),
            ('BEZIER', "Bézier", "Smooth curved segments (Bézier)"),
            ('NURBS', "NURBS", "NURBS splines (NURBS)")
        ],
        default='BEZIER',
        update=update_spline_type
    )

def apply_chaikin_smoothing(bm, iterations):
    adj = {}
    for e in bm.edges:
        adj.setdefault(e.verts[0], []).append(e)
        adj.setdefault(e.verts[1], []).append(e)
    
    visited_edges = set()
    paths = []
    
    for v_start in list(adj.keys()):
        for edge in adj[v_start]:
            if edge in visited_edges:
                continue
            path = [v_start]
            curr_edge = edge
            curr_v = v_start
            
            while curr_edge and curr_edge not in visited_edges:
                visited_edges.add(curr_edge)
                next_v = curr_edge.other_vert(curr_v)
                path.append(next_v)
                curr_v = next_v
                next_edges = [e for e in adj.get(curr_v, []) if e not in visited_edges]
                if next_edges:
                    curr_edge = next_edges[0]
                else:
                    curr_edge = None
            
            if len(path) > 1:
                co_path = [v.co.copy() for v in path]
                is_closed = (co_path[0] - co_path[-1]).length < 0.001
                paths.append((co_path, is_closed))
    
    for _ in range(iterations):
        new_paths = []
        for co_list, is_closed in paths:
            if len(co_list) < 2:
                new_paths.append((co_list, is_closed))
                continue
            new_co = []
            n = len(co_list)
            
            if is_closed and n > 2:
                loop_co = co_list[:-1]
                num_verts = len(loop_co)
                for i in range(num_verts):
                    p0 = loop_co[i]
                    p1 = loop_co[(i + 1) % num_verts]
                    new_co.append(0.75 * p0 + 0.25 * p1)
                    new_co.append(0.25 * p0 + 0.75 * p1)
                new_co.append(new_co[0].copy())
            else:
                new_co.append(co_list[0].copy())
                for i in range(n - 1):
                    p0 = co_list[i]
                    p1 = co_list[i+1]
                    new_co.append(0.75 * p0 + 0.25 * p1)
                    new_co.append(0.25 * p0 + 0.75 * p1)
                new_co.append(co_list[-1].copy())
            new_paths.append((new_co, is_closed))
        paths = new_paths
        
    smoothed_bm = bmesh.new()
    for co_list, is_closed in paths:
        b_verts = [smoothed_bm.verts.new(co) for co in co_list]
        for i in range(len(b_verts) - 1):
            if b_verts[i] != b_verts[i+1]:
                smoothed_bm.edges.new((b_verts[i], b_verts[i+1]))
    return smoothed_bm

def get_hypsometric_color(h):
    colors = [
        (0.0, (0.1, 0.5, 0.1, 1.0)),      # Valley Green
        (0.25, (0.4, 0.6, 0.15, 1.0)),    # Light Green
        (0.5, (0.85, 0.75, 0.25, 1.0)),   # Yellow
        (0.75, (0.55, 0.35, 0.15, 1.0)),  # Mountain Brown
        (1.0, (0.9, 0.9, 0.9, 1.0))       # Peak Snow
    ]
    for i in range(len(colors) - 1):
        h0, c0 = colors[i]
        h1, c1 = colors[i+1]
        if h0 <= h <= h1:
            factor = (h - h0) / (h1 - h0)
            return [c0[j] + factor * (c1[j] - c0[j]) for j in range(4)]
    return (0.9, 0.9, 0.9, 1.0)

def create_hypsometric_material(obj):
    mat = bpy.data.materials.new(name="Hypsometric_Terrain")
    mat.use_nodes = True
    nodes = mat.node_tree.nodes
    links = mat.node_tree.links
    nodes.clear()
    
    node_attr = nodes.new(type='ShaderNodeAttribute')
    node_attr.attribute_name = "Hypsometric"
    node_bsdf = nodes.new(type='ShaderNodeBsdfPrincipled')
    node_output = nodes.new(type='ShaderNodeOutputMaterial')
    
    links.new(node_attr.outputs['Color'], node_bsdf.inputs['Base Color'])
    links.new(node_bsdf.outputs['BSDF'], node_output.inputs['Surface'])
    obj.data.materials.append(mat)

class OBJECT_OT_slice_contours(bpy.types.Operator):
    bl_idname = "object.slice_contours"
    bl_label = "Slice Contours"
    bl_description = "Generates purely topological contour lines from the active mesh"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type == 'MESH'

    def execute(self, context):
        obj = context.active_object
        props = context.scene.contour_slicer_props
        
        if context.active_object.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bm.transform(obj.matrix_world)

        if not bm.verts:
            self.report({'WARNING'}, "Mesh has no vertices.")
            bm.free()
            return {'CANCELLED'}

        axis = props.axis
        axis_idx = 0 if axis == 'X' else (1 if axis == 'Y' else 2)
        if axis == 'X':
            min_val = min([v.co.x for v in bm.verts])
            max_val = max([v.co.x for v in bm.verts])
            plane_no = (1.0, 0.0, 0.0)
        elif axis == 'Y':
            min_val = min([v.co.y for v in bm.verts])
            max_val = max([v.co.y for v in bm.verts])
            plane_no = (0.0, 1.0, 0.0)
        else: # Z
            min_val = min([v.co.z for v in bm.verts])
            max_val = max([v.co.z for v in bm.verts])
            plane_no = (0.0, 0.0, 1.0)

        step = props.step_size
        offset = props.offset
        if step <= 0.0:
            self.report({'ERROR'}, "Step size must be greater than 0.")
            bm.free()
            return {'CANCELLED'}

        major_edges = []
        major_verts = []
        minor_edges = []
        minor_verts = []
        
        context.window_manager.progress_begin(0, 100)
        
        try:
            current_val = min_val + step + offset
            total_steps = max(1, int((max_val - min_val) / step))
            step_count = 0
            
            while current_val < max_val:
                plane_co = [0.0, 0.0, 0.0]
                plane_co[axis_idx] = current_val

                geom = bm.verts[:] + bm.edges[:] + bm.faces[:]
                res = bmesh.ops.bisect_plane(
                    bm, 
                    geom=geom, 
                    plane_co=plane_co, 
                    plane_no=plane_no
                )

                is_major = (step_count % props.major_interval == 0) if props.use_major_minor else True
                
                for e in res['geom_cut']:
                    if isinstance(e, bmesh.types.BMEdge):
                        if is_major:
                            major_edges.append(e)
                        else:
                            minor_edges.append(e)
                    elif isinstance(e, bmesh.types.BMVert):
                        if is_major:
                            major_verts.append(e)
                        else:
                            minor_verts.append(e)

                current_val += step
                step_count += 1
                context.window_manager.progress_update(int((step_count / total_steps) * 100))

            def build_out_object(name_suffix, cut_v, cut_e, display_color):
                out_bm = bmesh.new()
                v_map = {}
                for v in cut_v:
                    if v not in v_map:
                        v_map[v] = out_bm.verts.new(v.co)
                out_bm.verts.ensure_lookup_table()
                out_bm.edges.ensure_lookup_table()
                for e in cut_e:
                    v1 = v_map.get(e.verts[0])
                    v2 = v_map.get(e.verts[1])
                    if v1 and v2 and v1 != v2:
                        if not out_bm.edges.get((v1, v2)):
                            out_bm.edges.new((v1, v2))

                out_mesh = bpy.data.meshes.new(name=obj.name + name_suffix)
                out_bm.to_mesh(out_mesh)
                out_bm.free()
                
                out_obj = bpy.data.objects.new(out_mesh.name, out_mesh)
                context.collection.objects.link(out_obj)
                out_obj.color = display_color
                return out_obj

            bpy.ops.object.select_all(action='DESELECT')
            
            if props.use_major_minor:
                minor_obj = build_out_object("_Minor_Contours", minor_verts, minor_edges, (0.5, 0.5, 0.5, 0.5))
                major_obj = build_out_object("_Major_Contours", major_verts, major_edges, (0.1, 0.1, 0.1, 1.0))
                minor_obj.select_set(True)
                major_obj.select_set(True)
                context.view_layer.objects.active = major_obj
            else:
                major_obj = build_out_object("_Contours", major_verts, major_edges, (0.1, 0.1, 0.1, 1.0))
                major_obj.select_set(True)
                context.view_layer.objects.active = major_obj

            self.report({'INFO'}, f"Successfully sliced {step_count} contours.")

        except Exception as e:
            self.report({'ERROR'}, f"Slicing failed: {str(e)}")

        finally:
            context.window_manager.progress_end()
            bm.free()

        return {'FINISHED'}

class OBJECT_OT_skin_contours_delaunay(bpy.types.Operator):
    bl_idname = "object.skin_contours"
    bl_label = "Generate Continuous Surface"
    bl_description = "Creates a solid, hole-free blanket over the contours using Delaunay Triangulation"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type == 'MESH'

    def execute(self, context):
        obj = context.active_object
        props = context.scene.contour_slicer_props
        
        if obj.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        bm_heal = bmesh.new()
        bm_heal.from_mesh(obj.data)
        bm_heal.transform(obj.matrix_world)

        verts = bm_heal.verts
        edges = bm_heal.edges
        if len(verts) < 3:
            self.report({'ERROR'}, "Not enough points to generate a surface.")
            bm_heal.free()
            return {'CANCELLED'}

        if props.axis == 'Z':
            def to_2d(v): return Vector((v.co.x, v.co.y))
            def to_3d(v2d, depth): return Vector((v2d[0], v2d[1], depth))
            def get_depth(v): return v.co.z
        elif props.axis == 'Y':
            def to_2d(v): return Vector((v.co.x, v.co.z))
            def to_3d(v2d, depth): return Vector((v2d[0], depth, v2d[1]))
            def get_depth(v): return v.co.y
        else: # 'X'
            def to_2d(v): return Vector((v.co.y, v.co.z))
            def to_3d(v2d, depth): return Vector((depth, v2d[0], v2d[1]))
            def get_depth(v): return v.co.x

        context.window_manager.progress_begin(0, 100)

        kd = KDTree(len(verts))
        for i, v in enumerate(verts):
            pt2d = to_2d(v)
            kd.insert(Vector((pt2d.x, pt2d.y, 0.0)), i)
        kd.balance()
        context.window_manager.progress_update(25)

        coords_2d = [to_2d(v) for v in verts]
        min_x = min(co.x for co in coords_2d)
        max_x = max(co.x for co in coords_2d)
        min_y = min(co.y for co in coords_2d)
        max_y = max(co.y for co in coords_2d)
        center_2d = Vector(((min_x + max_x) / 2.0, (min_y + max_y) / 2.0))

        bm_heal.verts.ensure_lookup_table()
        bm_heal.edges.ensure_lookup_table()

        verts_2d = [co - center_2d for co in coords_2d]
        edges_indices = [[v.index for v in e.verts] for e in bm_heal.edges]
        context.window_manager.progress_update(50)

        try:
            cdt_res = mathutils.geometry.delaunay_2d_cdt(verts_2d, edges_indices, [], 0, 0.0001)
        except Exception as e:
            self.report({'ERROR'}, f"Triangulation failed: {str(e)}")
            context.window_manager.progress_end()
            bm_heal.free()
            return {'CANCELLED'}
            
        out_verts_2d = cdt_res[0]
        out_faces = cdt_res[2]
        orig_verts = cdt_res[3]
        context.window_manager.progress_update(75)

        all_depths = [get_depth(v) for v in verts]
        min_depth = min(all_depths)
        max_depth = max(all_depths)

        new_verts_3d = []
        for i, v2d in enumerate(out_verts_2d):
            v2d_orig = v2d + center_2d
            if orig_verts[i]:
                orig_idx = orig_verts[i][0]
                orig_depth = get_depth(verts[orig_idx])
            else:
                co, index, dist = kd.find(Vector((v2d_orig[0], v2d_orig[1], 0.0)))
                orig_depth = get_depth(verts[index])
            new_verts_3d.append(to_3d(v2d_orig, orig_depth))

        if props.staircase_mode:
            staircase_verts = []
            staircase_faces = []
            step_size = props.step_size

            face_snapped_heights = []
            valid_face_indices = []
            for f_idx, face in enumerate(out_faces):
                heights = []
                for v_idx in face:
                    v2d_orig = out_verts_2d[v_idx] + center_2d
                    co, index, dist = kd.find(Vector((v2d_orig[0], v2d_orig[1], 0.0)))
                    heights.append(get_depth(verts[index]))
                
                min_h = min(heights)
                snapped_h = round((min_h - min_depth) / step_size) * step_size + min_depth
                
                if props.exclude_top_faces and abs(snapped_h - max_depth) < 0.001:
                    continue
                if props.exclude_bottom_faces and abs(snapped_h - min_depth) < 0.001:
                    continue

                face_snapped_heights.append(snapped_h)
                valid_face_indices.append(f_idx)

            vert_offset = 0
            for i, f_idx in enumerate(valid_face_indices):
                face = out_faces[f_idx]
                snapped_h = face_snapped_heights[i]
                for v_idx in face:
                    pt_2d = out_verts_2d[v_idx] + center_2d
                    staircase_verts.append(to_3d(pt_2d, snapped_h))
                staircase_faces.append((vert_offset, vert_offset + 1, vert_offset + 2))
                vert_offset += 3

            edge_map = {}
            for i, f_idx in enumerate(valid_face_indices):
                face = out_faces[f_idx]
                for j in range(3):
                    e_v1 = face[j]
                    e_v2 = face[(j + 1) % 3]
                    key = (min(e_v1, e_v2), max(e_v1, e_v2))
                    edge_map.setdefault(key, []).append(i)

            for key, mapped_indices in edge_map.items():
                if len(mapped_indices) == 2:
                    idx1, idx2 = mapped_indices[0], mapped_indices[1]
                    h1 = face_snapped_heights[idx1]
                    h2 = face_snapped_heights[idx2]
                    if abs(h1 - h2) > 0.0001:
                        pt1 = out_verts_2d[key[0]] + center_2d
                        pt2 = out_verts_2d[key[1]] + center_2d
                        
                        pt1_low = to_3d(pt1, min(h1, h2))
                        pt1_high = to_3d(pt1, max(h1, h2))
                        pt2_low = to_3d(pt2, min(h1, h2))
                        pt2_high = to_3d(pt2, max(h1, h2))
                        
                        staircase_verts.extend([pt1_low, pt1_high, pt2_high, pt2_low])
                        staircase_faces.append((vert_offset, vert_offset + 1, vert_offset + 2))
                        staircase_faces.append((vert_offset, vert_offset + 2, vert_offset + 3))
                        vert_offset += 4

            new_mesh = bpy.data.meshes.new(name=obj.name + "_SolidStaircase")
            new_mesh.from_pydata(staircase_verts, [], staircase_faces)
        else:
            final_faces = []
            for face in out_faces:
                face_heights = []
                for v_idx in face:
                    v2d_orig = out_verts_2d[v_idx] + center_2d
                    co, index, dist = kd.find(Vector((v2d_orig[0], v2d_orig[1], 0.0)))
                    face_heights.append(get_depth(verts[index]))
                
                if props.exclude_top_faces and all(abs(h - max_depth) < 0.001 for h in face_heights):
                    continue
                if props.exclude_bottom_faces and all(abs(h - min_depth) < 0.001 for h in face_heights):
                    continue
                final_faces.append(face)

            new_mesh = bpy.data.meshes.new(name=obj.name + "_SolidSurface")
            new_mesh.from_pydata(new_verts_3d, [], final_faces)
            
        new_mesh.update()

        bm = bmesh.new()
        bm.from_mesh(new_mesh)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        bm.to_mesh(new_mesh)
        bm.free()

        new_obj = bpy.data.objects.new(new_mesh.name, new_mesh)
        context.collection.objects.link(new_obj)

        if props.use_hypsometric:
            color_layer = new_mesh.color_attributes.new(name="Hypsometric", type='FLOAT_COLOR', domain='POINT')
            min_depth = min(get_depth(v) for v in new_mesh.vertices)
            max_depth = max(get_depth(v) for v in new_mesh.vertices)
            depth_range = max_depth - min_depth
            for i, v in enumerate(new_mesh.vertices):
                h = (get_depth(v) - min_depth) / depth_range if depth_range != 0.0 else 0.0
                color_layer.data[i].color = get_hypsometric_color(h)
            create_hypsometric_material(new_obj)

        bpy.ops.object.select_all(action='DESELECT')
        new_obj.select_set(True)
        context.view_layer.objects.active = new_obj

        space = context.space_data
        if space and space.type == 'VIEW_3D' and space.local_view:
            new_obj.local_view_set(space, True)

        context.window_manager.progress_end()
        bm_heal.free()
        self.report({'INFO'}, "Successfully generated the continuous triangulated surface.")
        return {'FINISHED'}

class OBJECT_OT_smooth_contours_action(bpy.types.Operator):
    bl_idname = "object.smooth_contours_action"
    bl_label = "Smooth Selected Contours"
    bl_description = "Smooth jagged lines on the selected contours mesh (runs 1 pass per click)"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type == 'MESH'

    def execute(self, context):
        obj = context.active_object
        props = context.scene.contour_slicer_props
        
        if obj.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
            
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=props.healing_threshold)
        
        smoothed_bm = apply_chaikin_smoothing(bm, 1)
        bm.free()
        
        smoothed_bm.to_mesh(obj.data)
        smoothed_bm.free()
        obj.data.update()
        
        self.report({'INFO'}, f"Applied 1 pass of Chaikin smoothing to {obj.name}")
        return {'FINISHED'}

class OBJECT_OT_heal_gaps_action(bpy.types.Operator):
    bl_idname = "object.heal_gaps_action"
    bl_label = "Heal Open Gaps"
    bl_description = "Identify open boundary endpoints and automatically bridge small gaps on the selected mesh"
    bl_options = {'REGISTER', 'UNDO'}
    
    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type == 'MESH'
        
    def execute(self, context):
        obj = context.active_object
        props = context.scene.contour_slicer_props
        
        if obj.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
            
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        endpoints = [v for v in bm.verts if len(v.link_edges) == 1]
        bridged = 0
        visited = set()
        for v1 in endpoints:
            if v1 in visited:
                continue
            closest_v = None
            min_dist = props.healing_threshold
            for v2 in endpoints:
                if v1 == v2 or v2 in visited:
                    continue
                dist = (v1.co - v2.co).length
                if dist < min_dist:
                    min_dist = dist
                    closest_v = v2
            if closest_v:
                bm.edges.new((v1, closest_v))
                visited.add(v1)
                visited.add(closest_v)
                bridged += 1
                
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        
        bm.to_mesh(obj.data)
        bm.free()
        obj.data.update()
        
        self.report({'INFO'}, f"Bridged {bridged} open gaps.")
        return {'FINISHED'}

class OBJECT_OT_remove_short_lines(bpy.types.Operator):
    bl_idname = "object.remove_short_lines"
    bl_label = "Remove Short Contours"
    bl_description = "Identify and remove contour paths shorter than the minimum specified length"
    bl_options = {'REGISTER', 'UNDO'}
    
    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type == 'MESH'
        
    def execute(self, context):
        obj = context.active_object
        props = context.scene.contour_slicer_props
        
        if obj.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')
            
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        
        adj = {}
        for e in bm.edges:
            adj.setdefault(e.verts[0], []).append(e)
            adj.setdefault(e.verts[1], []).append(e)
            
        visited_edges = set()
        components = []
        
        for e_start in bm.edges:
            if e_start in visited_edges:
                continue
            comp_edges = []
            queue = [e_start]
            visited_edges.add(e_start)
            
            while queue:
                curr_e = queue.pop(0)
                comp_edges.append(curr_e)
                for v in curr_e.verts:
                    for linked_e in adj.get(v, []):
                        if linked_e not in visited_edges:
                            visited_edges.add(linked_e)
                            queue.append(linked_e)
            components.append(comp_edges)
            
        edges_to_delete = []
        removed_count = 0
        
        for comp in components:
            total_len = sum(e.calc_length() for e in comp)
            if total_len < props.min_line_length:
                edges_to_delete.extend(comp)
                removed_count += 1
                
        bmesh.ops.delete(bm, geom=edges_to_delete, context='EDGES')
        
        isolated_verts = [v for v in bm.verts if len(v.link_edges) == 0]
        bmesh.ops.delete(bm, geom=isolated_verts, context='VERTS')
        
        bm.to_mesh(obj.data)
        bm.free()
        obj.data.update()
        
        self.report({'INFO'}, f"Successfully removed {removed_count} short contour lines.")
        return {'FINISHED'}

def get_socket(node, socket_name, is_input=True):
    sockets = node.inputs if is_input else node.outputs
    if isinstance(socket_name, int):
        return sockets[socket_name]
    if socket_name in sockets:
        return sockets[socket_name]
    for s in sockets:
        if s.name.lower() == socket_name.lower():
            return s
    return sockets[0]

def link_sockets(links, from_node, from_name, to_node, to_name):
    from_socket = get_socket(from_node, from_name, is_input=False)
    to_socket = get_socket(to_node, to_name, is_input=True)
    return links.new(from_socket, to_socket)

def set_modifier_input(modifier, name, value):
    node_group = modifier.node_group
    if not node_group:
        return
    if hasattr(node_group, "interface"):
        items = getattr(node_group.interface, "items_tree", None)
        if items is None:
            items = getattr(node_group.interface, "items", None)
        if items is not None:
            if name in items:
                item = items[name]
                if hasattr(item, "identifier"):
                    modifier[item.identifier] = value
                    return
            for item in items:
                if hasattr(item, "in_out") and item.in_out != 'INPUT':
                    continue
                if item.name == name:
                    modifier[item.identifier] = value
                    return
    if hasattr(node_group, "inputs"):
        for input in node_group.inputs:
            if input.name == name:
                modifier[input.identifier] = value
                return

def get_modifier_input(modifier, name, default):
    node_group = modifier.node_group if modifier else None
    if not node_group:
        return default
    if hasattr(node_group, "interface"):
        items = getattr(node_group.interface, "items_tree", None) or getattr(node_group.interface, "items", None)
        if items is not None:
            for item in items:
                if getattr(item, "in_out", None) == 'INPUT' and item.name == name:
                    try:
                        return modifier[item.identifier]
                    except (KeyError, TypeError):
                        return default
    if hasattr(node_group, "inputs"):
        for inp in node_group.inputs:
            if inp.name == name:
                try:
                    return modifier[inp.identifier]
                except (KeyError, TypeError):
                    return default
    return default

def create_labels_geometry_node_group(node_group, is_curve, axis_default=2):
    node_group.nodes.clear()
    
    # 1. Setup Interface sockets (Blender 4.0+ style interface API)
    if hasattr(node_group, "interface"):
        node_group.interface.clear()
        node_group.interface.new_socket(name="Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
        node_group.interface.new_socket(name="Geometry", in_out='INPUT',  socket_type='NodeSocketGeometry')
        
        def _sock(nm, stype, default=None, mn=None, mx=None):
            s = node_group.interface.new_socket(name=nm, in_out='INPUT', socket_type=stype)
            if default is not None and hasattr(s, "default_value"):
                s.default_value = default
            if mn is not None and hasattr(s, "min_value"):
                s.min_value = mn
            if mx is not None and hasattr(s, "max_value"):
                s.max_value = mx
            return s
            
        _sock("Label Size",       'NodeSocketFloat',  default=0.2, mn=0.01)
        _sock("Label Rotation",   'NodeSocketVector', default=(0.0, 0.0, 0.0))
        _sock("Display Interval", 'NodeSocketInt',    default=1,   mn=1)
        _sock("Slicing Axis",     'NodeSocketInt',    default=axis_default, mn=0, mx=2)
        _sock("Decimals",         'NodeSocketInt',    default=1,   mn=0, mx=6)
        _sock("Gap Size",         'NodeSocketFloat',  default=0.5, mn=0.0)
    else:
        node_group.inputs.clear()
        node_group.outputs.clear()
        node_group.outputs.new(type='NodeSocketGeometry', name="Geometry")
        node_group.inputs.new(type='NodeSocketGeometry',  name="Geometry")
        
        def _inp(t, nm, dv=None, mn=None):
            s = node_group.inputs.new(type=t, name=nm)
            if dv is not None: s.default_value = dv
            if mn is not None: s.min_value = mn
            return s
            
        _inp('NodeSocketFloat',  "Label Size",       0.2, mn=0.01)
        _inp('NodeSocketVector', "Label Rotation",   (0.0, 0.0, 0.0))
        _inp('NodeSocketInt',    "Display Interval", 1)
        _inp('NodeSocketInt',    "Slicing Axis",     axis_default)
        _inp('NodeSocketInt',    "Decimals",         1)
        _inp('NodeSocketFloat',  "Gap Size",         0.5)

    nodes = node_group.nodes
    links = node_group.links

    # Input / Output nodes
    node_input  = nodes.new(type='NodeGroupInput')
    node_input.location  = (-600, 0)
    node_output = nodes.new(type='NodeGroupOutput')
    node_output.location = (1200, 0)

    # Convert mesh → curve if input is a Mesh object
    if not is_curve:
        node_m2c = nodes.new(type='GeometryNodeMeshToCurve')
        node_m2c.location = (-400, 200)
        link_sockets(links, node_input, "Geometry", node_m2c, "Mesh")
        curve_geo_source = node_m2c
        curve_geo_socket = "Curve"
    else:
        curve_geo_source = node_input
        curve_geo_socket = "Geometry"

    # Get Spline Count to iterate over
    node_size = nodes.new(type='GeometryNodeAttributeDomainSize')
    node_size.location = (-200, 300)
    node_size.component = 'CURVE'
    links.new(curve_geo_source.outputs[curve_geo_socket], node_size.inputs["Geometry"])

    # Create Repeat Zone boundary nodes
    repeat_input = nodes.new(type='GeometryNodeRepeatInput')
    repeat_output = nodes.new(type='GeometryNodeRepeatOutput')
    repeat_input.pair_with_output(repeat_output)
    
    repeat_input.location = (-200, 0)
    repeat_output.location = (750, 0)
    
    # Iterate N times where N is the Spline Count
    links.new(node_size.outputs["Spline Count"], repeat_input.inputs["Iterations"])

    # Create variables for loop propagation: Geometry (Labels geometry) and Index (Spline Index)
    repeat_output.repeat_items.clear()
    repeat_output.repeat_items.new('GEOMETRY', "Labels Geometry")
    repeat_output.repeat_items.new('INT', "Index")

    # Initial values: Index = 0
    repeat_input.inputs["Index"].default_value = 0

    # Inside the loop:
    # 1. Increment loop index
    node_add = nodes.new(type='ShaderNodeMath')
    node_add.operation = 'ADD'
    node_add.location = (0, -200)
    node_add.inputs[1].default_value = 1.0
    link_sockets(links, repeat_input, "Index", node_add, 0)
    link_sockets(links, node_add, "Value", repeat_output, "Index")

    # 2. Modulo check: Index % Display Interval == 0
    node_mod = nodes.new(type='ShaderNodeMath')
    node_mod.operation = 'MODULO'
    node_mod.location = (0, -50)
    link_sockets(links, repeat_input, "Index", node_mod, 0)
    link_sockets(links, node_input, "Display Interval", node_mod, 1)

    node_cmp_mod = nodes.new(type='FunctionNodeCompare')
    node_cmp_mod.data_type = 'INT'
    node_cmp_mod.operation = 'EQUAL'
    node_cmp_mod.location = (150, -50)
    link_sockets(links, node_mod, "Value", node_cmp_mod, "A")
    node_cmp_mod.inputs["B"].default_value = 0

    # 3. Sample Curve at factor 0.5 of spline 'Index'
    node_sample = nodes.new(type='GeometryNodeSampleCurve')
    node_sample.location = (0, 200)
    link_sockets(links, curve_geo_source, curve_geo_socket, node_sample, "Curves")
    link_sockets(links, repeat_input, "Index", node_sample, "Curve Index")
    node_sample.inputs["Factor"].default_value = 0.5

    # 4. Extract altitude based on Slicing Axis
    node_sep = nodes.new(type='ShaderNodeSeparateXYZ')
    node_sep.location = (200, 200)
    link_sockets(links, node_sample, "Position", node_sep, "Vector")

    # Switched height lookup for X (Axis=0), Y (Axis=1), or Z (Axis=2)
    node_cmp_ax0 = nodes.new(type='FunctionNodeCompare')
    node_cmp_ax0.data_type = 'INT'
    node_cmp_ax0.operation = 'EQUAL'
    node_cmp_ax0.location = (0, 450)
    link_sockets(links, node_input, "Slicing Axis", node_cmp_ax0, "A")
    node_cmp_ax0.inputs["B"].default_value = 0

    node_cmp_ax1 = nodes.new(type='FunctionNodeCompare')
    node_cmp_ax1.data_type = 'INT'
    node_cmp_ax1.operation = 'EQUAL'
    node_cmp_ax1.location = (0, 350)
    link_sockets(links, node_input, "Slicing Axis", node_cmp_ax1, "A")
    node_cmp_ax1.inputs["B"].default_value = 1

    node_sw2 = nodes.new(type='GeometryNodeSwitch')
    node_sw2.input_type = 'FLOAT'
    node_sw2.location = (200, 350)
    link_sockets(links, node_cmp_ax1, "Result", node_sw2, "Switch")
    link_sockets(links, node_sep, "Y", node_sw2, "True")
    link_sockets(links, node_sep, "Z", node_sw2, "False")

    node_sw1 = nodes.new(type='GeometryNodeSwitch')
    node_sw1.input_type = 'FLOAT'
    node_sw1.location = (350, 450)
    link_sockets(links, node_cmp_ax0, "Result", node_sw1, "Switch")
    link_sockets(links, node_sep, "X", node_sw1, "True")
    link_sockets(links, node_sw2, "Output", node_sw1, "False")

    # 5. Convert altitude value to string
    node_v2s = nodes.new(type='FunctionNodeValueToString')
    node_v2s.location = (500, 450)
    link_sockets(links, node_sw1, "Output", node_v2s, "Value")
    link_sockets(links, node_input, "Decimals", node_v2s, "Decimals")

    # 6. Generate curve geometry from text
    node_s2c = nodes.new(type='GeometryNodeStringToCurves')
    node_s2c.location = (150, -250)
    node_s2c.align_x = 'CENTER'
    node_s2c.align_y = 'MIDDLE'
    link_sockets(links, node_v2s, "String", node_s2c, "String")
    link_sockets(links, node_input, "Label Size", node_s2c, "Size")

    # 7. Rotation calculations using Align Rotation to Vector (Blender 4.2+ standard)
    node_align = nodes.new(type='FunctionNodeAlignRotationToVector')
    node_align.axis = 'X'
    node_align.location = (250, 0)
    link_sockets(links, node_sample, "Tangent", node_align, "Vector")

    node_e2r = nodes.new(type='FunctionNodeEulerToRotation')
    node_e2r.location = (250, -100)
    link_sockets(links, node_input, "Label Rotation", node_e2r, "Euler")

    node_rot_rot = nodes.new(type='FunctionNodeRotateRotation')
    node_rot_rot.location = (400, 0)
    link_sockets(links, node_align, "Rotation", node_rot_rot, "Rotation")
    link_sockets(links, node_e2r, "Rotation", node_rot_rot, "Rotate By")

    # 8. Transform generated curves
    node_xform = nodes.new(type='GeometryNodeTransform')
    node_xform.location = (400, -200)
    link_sockets(links, node_s2c, "Curve Instances", node_xform, "Geometry")
    link_sockets(links, node_sample, "Position", node_xform, "Translation")
    link_sockets(links, node_rot_rot, "Rotation", node_xform, "Rotation")

    # 9. Accumulate label geometry
    node_join_labels = nodes.new(type='GeometryNodeJoinGeometry')
    node_join_labels.location = (550, -100)
    link_sockets(links, repeat_input, "Labels Geometry", node_join_labels, "Geometry")
    link_sockets(links, node_xform, "Geometry", node_join_labels, "Geometry")

    node_sw_geo = nodes.new(type='GeometryNodeSwitch')
    node_sw_geo.input_type = 'GEOMETRY'
    node_sw_geo.location = (550, 100)
    link_sockets(links, node_cmp_mod, "Result", node_sw_geo, "Switch")
    link_sockets(links, node_join_labels, "Geometry", node_sw_geo, "True")
    link_sockets(links, repeat_input, "Labels Geometry", node_sw_geo, "False")

    link_sockets(links, node_sw_geo, "Output", repeat_output, "Labels Geometry")

    # Outside the loop:
    # 10. Proximity of contour curves to final accumulated labels
    node_prox = nodes.new(type='GeometryNodeProximity')
    node_prox.location = (850, 200)
    node_prox.target_element = 'POINTS'
    link_sockets(links, repeat_output, "Labels Geometry", node_prox, "Target")

    node_cmp_gap = nodes.new(type='FunctionNodeCompare')
    node_cmp_gap.data_type = 'FLOAT'
    node_cmp_gap.operation = 'LESS_THAN'
    node_cmp_gap.location = (850, 100)
    link_sockets(links, node_prox, "Distance", node_cmp_gap, "A")
    link_sockets(links, node_input, "Gap Size", node_cmp_gap, "B")

    # 11. Delete contour segments too close to labels (leaving clean gaps)
    node_del = nodes.new(type='GeometryNodeDeleteGeometry')
    node_del.domain = 'EDGE'
    node_del.location = (1000, 200)
    links.new(curve_geo_source.outputs[curve_geo_socket], node_del.inputs["Geometry"])
    link_sockets(links, node_cmp_gap, "Result", node_del, "Selection")

    # 12. Join contour lines with labels to build final output
    node_join_final = nodes.new(type='GeometryNodeJoinGeometry')
    node_join_final.location = (1150, 100)
    link_sockets(links, node_del, "Geometry", node_join_final, "Geometry")
    link_sockets(links, repeat_output, "Labels Geometry", node_join_final, "Geometry")

    link_sockets(links, node_join_final, "Geometry", node_output, "Geometry")

class OBJECT_OT_set_datum_from_cursor(bpy.types.Operator):
    bl_idname = "object.set_datum_from_cursor"
    bl_label = "Set from 3D Cursor"
    bl_description = "Set the datum reference coordinate to the current 3D cursor position along the slicing axis"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        props = context.scene.contour_slicer_props
        cursor_loc = context.scene.cursor.location
        axis_idx = 0 if props.axis == 'X' else (1 if props.axis == 'Y' else 2)
        props.datum_coord = cursor_loc[axis_idx]
        props.use_custom_datum = True
        axis_name = props.axis
        self.report({'INFO'}, f"Elevation datum set: 3D Cursor {axis_name}={props.datum_coord:.3f} matches {props.datum_elevation:.1f}{props.label_unit}")
        return {'FINISHED'}


class OBJECT_OT_add_altitude_labels(bpy.types.Operator):
    bl_idname = "object.add_altitude_labels"
    bl_label = "Generate Labels"
    bl_description = "Generate altitude labels aligned neatly along a transect fall-line across contour lines"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type in ('MESH', 'CURVE')

    def execute(self, context):
        obj = context.active_object
        props = context.scene.contour_slicer_props

        # Ensure object is in OBJECT mode
        if obj.mode != 'OBJECT':
            bpy.ops.object.mode_set(mode='OBJECT')

        # Use temporary evaluated mesh to sample edges for both MESH and CURVE objects
        mesh_data = obj.to_mesh() if obj.type != 'MESH' else obj.data
        world_mat = obj.matrix_world.copy()

        if props.axis == 'Z':
            def to_2d(v): return Vector((v.x, v.y))
            def to_3d(v2d, depth): return Vector((v2d.x, v2d.y, depth))
            def get_depth(v): return v.z
        elif props.axis == 'Y':
            def to_2d(v): return Vector((v.x, v.z))
            def to_3d(v2d, depth): return Vector((v2d.x, depth, v2d.y))
            def get_depth(v): return v.y
        else: # 'X'
            def to_2d(v): return Vector((v.y, v.z))
            def to_3d(v2d, depth): return Vector((depth, v2d.x, v2d.y))
            def get_depth(v): return v.x

        world_verts = [world_mat @ v.co for v in mesh_data.vertices]
        if not world_verts:
            if obj.type != 'MESH':
                obj.to_mesh_clear()
            self.report({'WARNING'}, "No vertices found to establish contour elevations.")
            return {'CANCELLED'}

        max_vert = max(world_verts, key=get_depth)
        min_vert = min(world_verts, key=get_depth)
        p_peak = to_2d(max_vert)
        p_valley = to_2d(min_vert)
        center_2d = sum((to_2d(v) for v in world_verts), Vector((0.0, 0.0))) / len(world_verts)

        # Determine alignment direction and origin
        if props.label_align_mode == 'AUTO':
            vec = p_valley - p_peak
            if vec.length > 0.01:
                dir_2d = vec.normalized()
                p_start = p_peak
            else:
                dir_2d = Vector((1.0, 0.0))
                p_start = center_2d
        elif props.label_align_mode == 'X':
            dir_2d = Vector((1.0, 0.0))
            p_start = center_2d
        elif props.label_align_mode == 'Y':
            dir_2d = Vector((0.0, 1.0))
            p_start = center_2d
        else:
            dir_2d = Vector((1.0, 0.0))
            p_start = center_2d

        # Build BMesh to decompose geometry into individual curve loops/islands
        bm = bmesh.new()
        bm.from_mesh(mesh_data)

        visited_verts = set()
        islands = []

        for v in bm.verts:
            if v in visited_verts:
                continue
            island_verts = []
            island_edges = []
            q = [v]
            visited_verts.add(v)
            while q:
                curr = q.pop()
                island_verts.append(curr)
                for e in curr.link_edges:
                    if e not in island_edges:
                        island_edges.append(e)
                    other = e.other_vert(curr)
                    if other not in visited_verts:
                        visited_verts.add(other)
                        q.append(other)
            if island_edges:
                islands.append((island_verts, island_edges))

        labels_to_create = []

        if props.label_target_mode == 'ALL_CURVES':
            for island_verts, island_edges in islands:
                depth_vals = [get_depth(world_mat @ v.co) for v in island_verts]
                h = sum(depth_vals) / len(depth_vals)

                intersections = []
                for e in island_edges:
                    co1 = world_mat @ e.verts[0].co
                    co2 = world_mat @ e.verts[1].co
                    a = to_2d(co1)
                    b = to_2d(co2)
                    v = b - a
                    d = dir_2d
                    denom = d.x * v.y - d.y * v.x
                    if abs(denom) < 1e-6:
                        continue

                    t = ((a.x - p_start.x) * v.y - (a.y - p_start.y) * v.x) / denom
                    u = ((a.x - p_start.x) * d.y - (a.y - p_start.y) * d.x) / denom

                    if 0.0 <= u <= 1.0:
                        inter_2d = a + u * v
                        dep = get_depth(co1) + u * (get_depth(co2) - get_depth(co1))

                        tan_2d = v.normalized()
                        angle_tan = math.atan2(tan_2d.y, tan_2d.x)
                        if angle_tan > math.pi / 2: angle_tan -= math.pi
                        elif angle_tan < -math.pi / 2: angle_tan += math.pi

                        angle_transect = math.atan2(dir_2d.y, dir_2d.x)
                        if angle_transect > math.pi / 2: angle_transect -= math.pi
                        elif angle_transect < -math.pi / 2: angle_transect += math.pi

                        inter_3d = to_3d(inter_2d, dep)
                        intersections.append((inter_3d, t, angle_tan, angle_transect))

                if intersections:
                    pos = [it for it in intersections if it[1] >= -1e-4]
                    if pos:
                        pos.sort(key=lambda x: x[1])
                        best_pt, best_t, best_tan, best_trans = pos[0]
                    else:
                        intersections.sort(key=lambda x: abs(x[1]))
                        best_pt, best_t, best_tan, best_trans = intersections[0]
                else:
                    min_dist_sq = float('inf')
                    best_pt = to_3d(to_2d(world_mat @ island_verts[0].co), get_depth(world_mat @ island_verts[0].co))
                    best_tan = 0.0
                    best_trans = 0.0
                    for e in island_edges:
                        co1 = world_mat @ e.verts[0].co
                        co2 = world_mat @ e.verts[1].co
                        a = to_2d(co1)
                        b = to_2d(co2)
                        mid_2d = (a + b) * 0.5
                        dep = (get_depth(co1) + get_depth(co2)) * 0.5

                        diff = mid_2d - p_start
                        cross_dist = abs(diff.x * dir_2d.y - diff.y * dir_2d.x)
                        if cross_dist < min_dist_sq:
                            min_dist_sq = cross_dist
                            best_pt = to_3d(mid_2d, dep)
                            v = (b - a).normalized()
                            ang = math.atan2(v.y, v.x)
                            if ang > math.pi / 2: ang -= math.pi
                            elif ang < -math.pi / 2: ang += math.pi
                            best_tan = ang
                            best_trans = math.atan2(dir_2d.y, dir_2d.x)

                labels_to_create.append({
                    'pt': best_pt,
                    'h': h,
                    'tan_angle': best_tan,
                    'transect_angle': best_trans
                })
        else:
            intersections_by_h = {}
            for e in mesh_data.edges:
                co1 = world_mat @ mesh_data.vertices[e.vertices[0]].co
                co2 = world_mat @ mesh_data.vertices[e.vertices[1]].co
                a = to_2d(co1)
                b = to_2d(co2)
                v = b - a
                d = dir_2d
                denom = d.x * v.y - d.y * v.x
                if abs(denom) < 1e-6:
                    continue

                t = ((a.x - p_start.x) * v.y - (a.y - p_start.y) * v.x) / denom
                u = ((a.x - p_start.x) * d.y - (a.y - p_start.y) * d.x) / denom

                if 0.0 <= u <= 1.0:
                    inter_2d = a + u * v
                    depth_val = get_depth(co1) + u * (get_depth(co2) - get_depth(co1))
                    h = round(depth_val, 3)

                    tan_2d = v.normalized()
                    angle_tan = math.atan2(tan_2d.y, tan_2d.x)
                    if angle_tan > math.pi / 2: angle_tan -= math.pi
                    elif angle_tan < -math.pi / 2: angle_tan += math.pi

                    angle_transect = math.atan2(dir_2d.y, dir_2d.x)
                    if angle_transect > math.pi / 2: angle_transect -= math.pi
                    elif angle_transect < -math.pi / 2: angle_transect += math.pi

                    inter_3d = to_3d(inter_2d, depth_val)

                    if h not in intersections_by_h:
                        intersections_by_h[h] = {'pt': inter_3d, 't': t, 'tan_angle': angle_tan, 'transect_angle': angle_transect}
                    else:
                        existing_t = intersections_by_h[h]['t']
                        if existing_t < 0 and t >= 0:
                            intersections_by_h[h] = {'pt': inter_3d, 't': t, 'tan_angle': angle_tan, 'transect_angle': angle_transect}
                        elif (existing_t >= 0 and t >= 0 and t < existing_t) or (existing_t < 0 and t < 0 and t > existing_t):
                            intersections_by_h[h] = {'pt': inter_3d, 't': t, 'tan_angle': angle_tan, 'transect_angle': angle_transect}

            sorted_h = sorted(intersections_by_h.keys())
            for idx, h in enumerate(sorted_h):
                if idx % props.label_interval == 0:
                    data = intersections_by_h[h]
                    labels_to_create.append({
                        'pt': data['pt'],
                        'h': h,
                        'tan_angle': data['tan_angle'],
                        'transect_angle': data['transect_angle']
                    })

        bm.free()
        if obj.type != 'MESH':
            obj.to_mesh_clear()

        if not labels_to_create:
            self.report({'WARNING'}, "No contour paths found to label.")
            return {'CANCELLED'}

        # Ensure active contour object is MESH if carving gaps or merging
        if (props.carve_gaps or props.merge_with_contours) and obj.type != 'MESH':
            context.view_layer.objects.active = obj
            obj.select_set(True)
            bpy.ops.object.convert(target='MESH')

        # Carve gaps in contour lines beneath numbers if requested
        if props.carve_gaps and obj.type == 'MESH':
            bm_contour = bmesh.new()
            bm_contour.from_mesh(obj.data)
            inv_world = obj.matrix_world.inverted()

            for item in labels_to_create:
                center_loc = inv_world @ item['pt']
                # Determine gap radius based on font scale and text length
                if props.use_custom_datum:
                    val = props.datum_elevation + (item['h'] - props.datum_coord)
                else:
                    val = item['h']
                body_len = len(f"{val:.0f}{props.label_unit}")
                # Radius covers text width with margin
                r = props.label_scale * max(0.8, body_len * 0.42) * props.gap_size
                
                # Delete contour edges crossing through the label center
                edges_in_gap = [e for e in bm_contour.edges if ((e.verts[0].co + e.verts[1].co) * 0.5 - center_loc).length < r]
                if edges_in_gap:
                    bmesh.ops.delete(bm_contour, geom=edges_in_gap, context='EDGES')

            bm_contour.to_mesh(obj.data)
            bm_contour.free()
            obj.data.update()

        # Default text remains Blender's built-in font when no valid file is selected.
        label_font = get_label_font(props.label_font_path)
        if props.label_font_path and label_font is None:
            self.report({'WARNING'}, "Optional font could not be loaded; using Blender's built-in font.")

        # Clean existing parent container
        parent_name = f"{obj.name}_Labels"
        old_parent = bpy.data.objects.get(parent_name)
        if old_parent:
            children = [c for c in bpy.data.objects if c.parent == old_parent]
            for child in children:
                data = child.data
                bpy.data.objects.remove(child, do_unlink=True)
                if data:
                    if isinstance(data, bpy.types.Curve):
                        bpy.data.curves.remove(data)
                    elif isinstance(data, bpy.types.Mesh):
                        bpy.data.meshes.remove(data)
            bpy.data.objects.remove(old_parent, do_unlink=True)

        if not props.merge_with_contours:
            parent_obj = bpy.data.objects.new(parent_name, None)
            parent_obj.empty_display_type = 'PLAIN_AXES'
            context.collection.objects.link(parent_obj)
        else:
            parent_obj = None

        # Prepare BMesh for direct merging if requested
        if props.merge_with_contours and obj.type == 'MESH':
            bm_target = bmesh.new()
            bm_target.from_mesh(obj.data)
            target_inv_world = obj.matrix_world.inverted()
        else:
            bm_target = None
            target_inv_world = None

        created_count = 0

        for item in labels_to_create:
            h = item['h']
            pt = item['pt']

            # Rotation calculation
            if props.label_rotation_mode == 'ALIGNED':
                rot_angle = item['tan_angle']
            elif props.label_rotation_mode == 'TRANSECT':
                rot_angle = item['transect_angle']
            else: # HORIZONTAL
                rot_angle = 0.0

            if props.axis == 'Z':
                euler_rot = mathutils.Euler((0.0, 0.0, rot_angle), 'XYZ')
            elif props.axis == 'Y':
                mat_base = mathutils.Matrix.Rotation(math.radians(90), 4, 'X')
                mat_rot = mathutils.Matrix.Rotation(-rot_angle, 4, 'Y')
                euler_rot = (mat_rot @ mat_base).to_euler()
            else: # 'X'
                mat_base = mathutils.Matrix.Rotation(math.radians(90), 4, 'Y')
                mat_rot = mathutils.Matrix.Rotation(rot_angle, 4, 'X')
                euler_rot = (mat_rot @ mat_base).to_euler()

            # Benchmark elevation datum offset calculation
            if props.use_custom_datum:
                disp_val = props.datum_elevation + (h - props.datum_coord)
            else:
                disp_val = h

            if props.label_decimals == 0:
                val_str = f"{round(disp_val):.0f}"
            else:
                val_str = f"{disp_val:.{props.label_decimals}f}"
            body_text = f"{val_str}{props.label_unit}"

            font_curve = bpy.data.curves.new(type="FONT", name=f"Label_Data_{h:.1f}")
            font_curve.body = body_text
            font_curve.align_x = 'CENTER'
            font_curve.align_y = 'CENTER'
            font_curve.size = props.label_scale
            if label_font:
                font_curve.font = label_font

            font_obj = bpy.data.objects.new(name=f"Label_{disp_val:.0f}", object_data=font_curve)
            context.collection.objects.link(font_obj)
            font_obj.location = pt
            font_obj.rotation_euler = euler_rot

            # Update depsgraph to calculate text geometry
            context.view_layer.update()

            if props.convert_to_mesh_lines or props.merge_with_contours:
                # Convert evaluated font to mesh strokes or outlines
                eval_lbl = font_obj.to_mesh()
                bm_lbl = bmesh.new()
                bm_lbl.from_mesh(eval_lbl)
                # Preserve boundary and loose edges; discard internal glyph triangulation.
                internal_edges = [edge for edge in bm_lbl.edges if len(edge.link_faces) > 1]
                bmesh.ops.delete(bm_lbl, geom=bm_lbl.faces[:], context='FACES_ONLY')
                for edge in internal_edges:
                    if edge.is_valid:
                        bm_lbl.edges.remove(edge)
                for vertex in bm_lbl.verts[:]:
                    if not vertex.link_edges:
                        bm_lbl.verts.remove(vertex)

                if props.merge_with_contours and bm_target is not None:
                    # Append vertices and edges directly into active contour mesh
                    xform_mat = target_inv_world @ font_obj.matrix_world
                    v_map = {}
                    for lv in bm_lbl.verts:
                        v_map[lv] = bm_target.verts.new(xform_mat @ lv.co)
                    for le in bm_lbl.edges:
                        bm_target.edges.new((v_map[le.verts[0]], v_map[le.verts[1]]))

                    bm_lbl.free()
                    font_obj.to_mesh_clear()
                    bpy.data.objects.remove(font_obj, do_unlink=True)
                    bpy.data.curves.remove(font_curve)
                else:
                    # Create new mesh object with converted wireframe mesh lines
                    lbl_mesh_data = bpy.data.meshes.new(f"Label_Mesh_{disp_val:.0f}")
                    bm_lbl.to_mesh(lbl_mesh_data)
                    bm_lbl.free()
                    font_obj.to_mesh_clear()
                    
                    lbl_mesh_obj = bpy.data.objects.new(name=f"Label_{disp_val:.0f}", object_data=lbl_mesh_data)
                    context.collection.objects.link(lbl_mesh_obj)
                    lbl_mesh_obj.location = pt
                    lbl_mesh_obj.rotation_euler = euler_rot
                    if parent_obj:
                        lbl_mesh_obj.parent = parent_obj

                    bpy.data.objects.remove(font_obj, do_unlink=True)
                    bpy.data.curves.remove(font_curve)
            else:
                if parent_obj:
                    font_obj.parent = parent_obj

            created_count += 1

        if props.merge_with_contours and bm_target is not None:
            bm_target.to_mesh(obj.data)
            bm_target.free()
            obj.data.update()
            self.report({'INFO'}, f"Merged {created_count} labels directly into '{obj.name}'.")
        else:
            self.report({'INFO'}, f"Generated {created_count} labels under '{parent_obj.name}'.")

        return {'FINISHED'}

class OBJECT_OT_convert_contours(bpy.types.Operator):
    bl_idname = "object.convert_contours"
    bl_label = "Curve <-> Mesh"
    bl_description = "Convert the selected contours object between mesh and curve formats"
    bl_options = {'REGISTER', 'UNDO'}

    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type in ('MESH', 'CURVE')

    def execute(self, context):
        obj = context.active_object
        if obj.type == 'MESH':
            bpy.ops.object.convert(target='CURVE')
            self.report({'INFO'}, f"Successfully converted {obj.name} to Curve.")
        elif obj.type == 'CURVE':
            bpy.ops.object.convert(target='MESH')
            self.report({'INFO'}, f"Successfully converted {obj.name} to Mesh.")
        return {'FINISHED'}

def write_dxf_bezier_spline(f, layer_name, spline, matrix_world):
    pts = spline.bezier_points
    n = len(pts)
    if n < 2:
        return
    is_closed = spline.use_cyclic_u
    k_segments = n if is_closed else n - 1
    
    ctrl_pts = [matrix_world @ pts[0].co]
    for i in range(k_segments):
        curr_p = pts[i]
        next_p = pts[(i + 1) % n]
        ctrl_pts.append(matrix_world @ curr_p.handle_right)
        ctrl_pts.append(matrix_world @ next_p.handle_left)
        ctrl_pts.append(matrix_world @ next_p.co)
        
    num_ctrl = len(ctrl_pts)
    degree = 3
    
    knots = [0.0, 0.0, 0.0, 0.0]
    for seg in range(1, k_segments):
        val = float(seg)
        knots.extend([val, val, val])
    val_end = float(k_segments)
    knots.extend([val_end, val_end, val_end, val_end])
    
    flags = 8
    if is_closed:
        flags |= 1
        
    f.write("0\nSPLINE\n")
    f.write(f"8\n{layer_name}\n")
    f.write("210\n0.0\n220\n0.0\n230\n1.0\n")
    f.write(f"70\n{flags}\n")
    f.write(f"71\n{degree}\n")
    f.write(f"72\n{len(knots)}\n")
    f.write(f"73\n{num_ctrl}\n")
    f.write("74\n0\n")
    
    for kv in knots:
        f.write(f"40\n{f_str(kv)}\n")
        
    for cp in ctrl_pts:
        f.write(f"10\n{f_str(cp.x)}\n20\n{f_str(cp.y)}\n30\n{f_str(cp.z)}\n")

def write_dxf_nurbs_spline(f, layer_name, spline, matrix_world):
    pts = spline.points
    n = len(pts)
    if n < 2:
        return
        
    order_u = spline.order_u
    degree = max(1, min(order_u - 1, n - 1))
    is_closed = spline.use_cyclic_u
    use_endpoint = spline.use_endpoint_u
    
    weights = [p.co.w for p in pts]
    is_rational = any(abs(w - 1.0) > 1e-4 for w in weights)
    
    flags = 8
    if is_closed:
        flags |= 1
    if is_rational:
        flags |= 4
        
    if is_closed:
        ctrl_pts = [matrix_world @ p.co.xyz for p in pts]
        ctrl_weights = list(weights)
        for i in range(degree):
            ctrl_pts.append(matrix_world @ pts[i].co.xyz)
            ctrl_weights.append(weights[i])
        num_ctrl = len(ctrl_pts)
        num_knots = num_ctrl + degree + 1
        knots = [float(i) for i in range(num_knots)]
    else:
        ctrl_pts = [matrix_world @ p.co.xyz for p in pts]
        ctrl_weights = list(weights)
        num_ctrl = len(ctrl_pts)
        num_knots = num_ctrl + degree + 1
        
        if use_endpoint and n > degree:
            knots = [0.0] * (degree + 1)
            for i in range(1, n - degree):
                knots.append(float(i))
            knots.extend([float(n - degree)] * (degree + 1))
        else:
            knots = [float(i) for i in range(num_knots)]
            
    f.write("0\nSPLINE\n")
    f.write(f"8\n{layer_name}\n")
    f.write("210\n0.0\n220\n0.0\n230\n1.0\n")
    f.write(f"70\n{flags}\n")
    f.write(f"71\n{degree}\n")
    f.write(f"72\n{len(knots)}\n")
    f.write(f"73\n{num_ctrl}\n")
    f.write("74\n0\n")
    
    for kv in knots:
        f.write(f"40\n{f_str(kv)}\n")
        
    for i in range(num_ctrl):
        cp = ctrl_pts[i]
        f.write(f"10\n{f_str(cp.x)}\n20\n{f_str(cp.y)}\n30\n{f_str(cp.z)}\n")
        if is_rational:
            f.write(f"41\n{f_str(ctrl_weights[i])}\n")

def write_dxf_poly_spline(f, layer_name, spline, matrix_world):
    pts = spline.points
    n = len(pts)
    if n < 2:
        return
    is_closed = spline.use_cyclic_u
    world_pts = [matrix_world @ p.co.xyz for p in pts]
    
    f.write("0\nPOLYLINE\n")
    f.write(f"8\n{layer_name}\n")
    f.write("66\n1\n")
    flags = 9 if is_closed else 8
    f.write(f"70\n{flags}\n")
    
    for pt in world_pts:
        f.write("0\nVERTEX\n")
        f.write(f"8\n{layer_name}\n")
        f.write(f"10\n{f_str(pt.x)}\n20\n{f_str(pt.y)}\n30\n{f_str(pt.z)}\n")
        f.write("70\n32\n")
        
    f.write("0\nSEQEND\n")
    f.write(f"8\n{layer_name}\n")

def write_dxf_evaluated_edges(f, layer_name, obj, depsgraph):
    eval_obj = obj.evaluated_get(depsgraph)
    try:
        eval_mesh = eval_obj.to_mesh()
    except Exception:
        eval_mesh = None
        
    mesh_data = eval_mesh if eval_mesh else getattr(obj, "data", None)
    if mesh_data and hasattr(mesh_data, "edges"):
        for e in mesh_data.edges:
            v1 = mesh_data.vertices[e.vertices[0]]
            v2 = mesh_data.vertices[e.vertices[1]]
            co1 = obj.matrix_world @ v1.co
            co2 = obj.matrix_world @ v2.co
            
            f.write(f"0\nLINE\n8\n{layer_name}\n")
            f.write(f"10\n{f_str(co1.x)}\n20\n{f_str(co1.y)}\n30\n{f_str(co1.z)}\n")
            f.write(f"11\n{f_str(co2.x)}\n21\n{f_str(co2.y)}\n31\n{f_str(co2.z)}\n")
            
    if eval_mesh:
        try:
            eval_obj.to_mesh_clear()
        except AttributeError:
            pass
        try:
            bpy.data.meshes.remove(eval_mesh)
        except Exception:
            pass

class EXPORT_OT_contours_dxf(bpy.types.Operator, bpy_extras.io_utils.ExportHelper):
    bl_idname = "export.contours_dxf"
    bl_label = "Export Contours to DXF"
    bl_description = "Export active contour lines (Mesh or Curve) as CAD/GIS DXF vector entities"
    bl_options = {'PRESET'}
    
    filename_ext = ".dxf"
    
    filter_glob: bpy.props.StringProperty(
        default="*.dxf",
        options={'HIDDEN'}
    )
    
    layer_name: bpy.props.StringProperty(
        name="Layer Name",
        description="Name of the CAD layer",
        default="Contours"
    )
    
    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type in ('MESH', 'CURVE')
        
    def execute(self, context):
        obj = context.active_object
        depsgraph = context.evaluated_depsgraph_get()
        
        with open(self.filepath, 'w', encoding='utf-8') as f:
            f.write("0\nSECTION\n2\nHEADER\n0\nENDSEC\n")
            f.write("0\nSECTION\n2\nENTITIES\n")
            
            if obj.type == 'CURVE' and hasattr(obj.data, "splines") and len(obj.data.splines) > 0:
                for spline in obj.data.splines:
                    if spline.type == 'BEZIER' and len(spline.bezier_points) >= 2:
                        write_dxf_bezier_spline(f, self.layer_name, spline, obj.matrix_world)
                    elif spline.type == 'NURBS' and len(spline.points) >= 2:
                        write_dxf_nurbs_spline(f, self.layer_name, spline, obj.matrix_world)
                    elif spline.type == 'POLY' and len(spline.points) >= 2:
                        write_dxf_poly_spline(f, self.layer_name, spline, obj.matrix_world)
                    else:
                        write_dxf_evaluated_edges(f, self.layer_name, obj, depsgraph)
            else:
                write_dxf_evaluated_edges(f, self.layer_name, obj, depsgraph)
                
            f.write("0\nENDSEC\n0\nEOF\n")
            
        self.report({'INFO'}, f"Successfully exported CAD vector contours to {self.filepath}")
        return {'FINISHED'}

class EXPORT_OT_contours_svg(bpy.types.Operator, bpy_extras.io_utils.ExportHelper):
    bl_idname = "export.contours_svg"
    bl_label = "Export Contours to SVG"
    bl_description = "Export the active contour lines as a vector SVG file"
    bl_options = {'PRESET'}
    
    filename_ext = ".svg"
    filter_glob: bpy.props.StringProperty(default="*.svg", options={'HIDDEN'})
    
    line_thickness: bpy.props.FloatProperty(
        name="Line Thickness",
        description="Stroke width of the contour lines",
        default=1.5,
        min=0.1,
        max=20.0
    )
    
    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type in ('MESH', 'CURVE')
        
    def execute(self, context):
        obj = context.active_object
        props = context.scene.contour_slicer_props
        
        if props.axis == 'Z':
            def to_2d_co(v): return Vector((v.x, v.y))
        elif props.axis == 'Y':
            def to_2d_co(v): return Vector((v.x, v.z))
        else: # 'X'
            def to_2d_co(v): return Vector((v.y, v.z))

        depsgraph = context.evaluated_depsgraph_get()
        eval_obj = obj.evaluated_get(depsgraph)
        try:
            eval_mesh = eval_obj.to_mesh()
        except Exception:
            eval_mesh = None
            
        mesh_data = eval_mesh if eval_mesh else obj.data

        world_verts = [obj.matrix_world @ v.co for v in mesh_data.vertices]
        if not world_verts:
            self.report({'WARNING'}, "No coordinates found to export.")
            if eval_mesh:
                try:
                    eval_obj.to_mesh_clear()
                except AttributeError:
                    pass
                try:
                    bpy.data.meshes.remove(eval_mesh)
                except Exception:
                    pass
            return {'CANCELLED'}

        coords_2d = [to_2d_co(v) for v in world_verts]
        min_x = min(co.x for co in coords_2d)
        max_x = max(co.x for co in coords_2d)
        min_y = min(co.y for co in coords_2d)
        max_y = max(co.y for co in coords_2d)
        
        range_x = max_x - min_x
        range_y = max_y - min_y
        max_range = max(range_x, range_y) if max(range_x, range_y) != 0.0 else 1.0
        
        target_size = 1000
        margin = 50
        scale = (target_size - 2 * margin) / max_range
        
        def norm(co):
            nx = margin + (co.x - min_x) * scale + ((target_size - 2 * margin) - range_x * scale) / 2.0
            ny = target_size - (margin + (co.y - min_y) * scale + ((target_size - 2 * margin) - range_y * scale) / 2.0)
            return nx, ny

        with open(self.filepath, 'w', encoding='utf-8') as f:
            f.write(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {target_size} {target_size}" width="{target_size}" height="{target_size}">\n')
            f.write(f'  <rect width="{target_size}" height="{target_size}" fill="white"/>\n')
            
            for e in mesh_data.edges:
                v1 = mesh_data.vertices[e.vertices[0]]
                v2 = mesh_data.vertices[e.vertices[1]]
                co1 = norm(to_2d_co(obj.matrix_world @ v1.co))
                co2 = norm(to_2d_co(obj.matrix_world @ v2.co))
                f.write(f'  <line x1="{f_str(co1[0])}" y1="{f_str(co1[1])}" x2="{f_str(co2[0])}" y2="{f_str(co2[1])}" stroke="black" stroke-width="{f_str(self.line_thickness)}" stroke-linecap="round"/>\n')
                
            f.write('</svg>\n')
            
        if eval_mesh:
            try:
                eval_obj.to_mesh_clear()
            except AttributeError:
                pass
            try:
                bpy.data.meshes.remove(eval_mesh)
            except Exception:
                pass
                
        self.report({'INFO'}, f"Successfully exported SVG contours to {self.filepath}")
        return {'FINISHED'}

class EXPORT_OT_contours_pdf(bpy.types.Operator, bpy_extras.io_utils.ExportHelper):
    bl_idname = "export.contours_pdf"
    bl_label = "Export Contours to PDF"
    bl_description = "Export the active contour lines as a vector PDF document"
    bl_options = {'PRESET'}
    
    filename_ext = ".pdf"
    filter_glob: bpy.props.StringProperty(default="*.pdf", options={'HIDDEN'})
    
    line_thickness: bpy.props.FloatProperty(
        name="Line Thickness",
        description="Stroke width of the contour lines",
        default=1.5,
        min=0.1,
        max=20.0
    )
    page_size: bpy.props.IntProperty(
        name="Page Size (Points)",
        description="Width and height of the square PDF canvas (A4 is ~595 pts)",
        default=595,
        min=100,
        max=10000
    )
    
    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type in ('MESH', 'CURVE')
        
    def execute(self, context):
        obj = context.active_object
        props = context.scene.contour_slicer_props
        
        if props.axis == 'Z':
            def to_2d_co(v): return Vector((v.x, v.y))
        elif props.axis == 'Y':
            def to_2d_co(v): return Vector((v.x, v.z))
        else: # 'X'
            def to_2d_co(v): return Vector((v.y, v.z))

        depsgraph = context.evaluated_depsgraph_get()
        eval_obj = obj.evaluated_get(depsgraph)
        try:
            eval_mesh = eval_obj.to_mesh()
        except Exception:
            eval_mesh = None
            
        mesh_data = eval_mesh if eval_mesh else obj.data

        world_verts = [obj.matrix_world @ v.co for v in mesh_data.vertices]
        if not world_verts:
            self.report({'WARNING'}, "No coordinates found to export.")
            if eval_mesh:
                try:
                    eval_obj.to_mesh_clear()
                except AttributeError:
                    pass
                try:
                    bpy.data.meshes.remove(eval_mesh)
                except Exception:
                    pass
            return {'CANCELLED'}

        coords_2d = [to_2d_co(v) for v in world_verts]
        min_x = min(co.x for co in coords_2d)
        max_x = max(co.x for co in coords_2d)
        min_y = min(co.y for co in coords_2d)
        max_y = max(co.y for co in coords_2d)
        
        range_x = max_x - min_x
        range_y = max_y - min_y
        max_range = max(range_x, range_y) if max(range_x, range_y) != 0.0 else 1.0
        
        target_size = self.page_size
        margin = int(target_size * 0.05)
        scale = (target_size - 2 * margin) / max_range
        
        def norm(co):
            nx = margin + (co.x - min_x) * scale + ((target_size - 2 * margin) - range_x * scale) / 2.0
            ny = margin + (co.y - min_y) * scale + ((target_size - 2 * margin) - range_y * scale) / 2.0
            return nx, ny

        content_lines = []
        content_lines.append(f"{f_str(self.line_thickness)} w")
        content_lines.append("0 0 0 RG")
        content_lines.append("1 J")
        content_lines.append("1 j")
        
        for e in mesh_data.edges:
            v1 = mesh_data.vertices[e.vertices[0]]
            v2 = mesh_data.vertices[e.vertices[1]]
            co1 = norm(to_2d_co(obj.matrix_world @ v1.co))
            co2 = norm(to_2d_co(obj.matrix_world @ v2.co))
            content_lines.append(f"{f_str(co1[0])} {f_str(co1[1])} m {f_str(co2[0])} {f_str(co2[1])} l")
            
        content_lines.append("S")
        content_stream = "\n".join(content_lines)
        
        obj1 = "1 0 obj\n<< /Type /Catalog /Pages 2 0 R >>\nendobj"
        obj2 = f"2 0 obj\n<< /Type /Pages /Kids [ 3 0 R ] /Count 1 >>\nendobj"
        obj3 = f"3 0 obj\n<< /Type /Page /Parent 2 0 R /MediaBox [ 0 0 {target_size} {target_size} ] /Contents 4 0 R >>\nendobj"
        
        content_bytes = content_stream.encode('ascii')
        obj4 = f"4 0 obj\n<< /Length {len(content_bytes)} >>\nstream\n{content_stream}\nendstream\nendobj"
        
        header = "%PDF-1.4\n"
        offsets = []
        
        current_offset = len(header.encode('ascii'))
        offsets.append(current_offset)  # Obj 1
        current_offset += len((obj1 + "\n").encode('ascii'))
        offsets.append(current_offset)  # Obj 2
        current_offset += len((obj2 + "\n").encode('ascii'))
        offsets.append(current_offset)  # Obj 3
        current_offset += len((obj3 + "\n").encode('ascii'))
        offsets.append(current_offset)  # Obj 4
        
        with open(self.filepath, 'wb') as f:
            f.write(header.encode('ascii'))
            f.write((obj1 + "\n").encode('ascii'))
            f.write((obj2 + "\n").encode('ascii'))
            f.write((obj3 + "\n").encode('ascii'))
            f.write((obj4 + "\n").encode('ascii'))
            
            xref_pos = f.tell()
            f.write("xref\n0 5\n".encode('ascii'))
            f.write("0000000000 65535 f \n".encode('ascii'))
            for offset in offsets:
                f.write(f"{offset:010d} 00000 n \n".encode('ascii'))
                
            f.write("trailer\n<< /Size 5 /Root 1 0 R >>\n".encode('ascii'))
            f.write("startxref\n".encode('ascii'))
            f.write(f"{xref_pos}\n%%EOF\n".encode('ascii'))
            
        if eval_mesh:
            try:
                eval_obj.to_mesh_clear()
            except AttributeError:
                pass
            try:
                bpy.data.meshes.remove(eval_mesh)
            except Exception:
                pass
                
        self.report({'INFO'}, f"Successfully exported PDF contours to {self.filepath}")
        return {'FINISHED'}

class EXPORT_OT_contours_png(bpy.types.Operator, bpy_extras.io_utils.ExportHelper):
    bl_idname = "export.contours_png"
    bl_label = "Export Contours to PNG"
    bl_description = "Export the active contour lines as a high-resolution PNG image"
    bl_options = {'PRESET'}
    
    filename_ext = ".png"
    filter_glob: bpy.props.StringProperty(default="*.png", options={'HIDDEN'})
    
    resolution: bpy.props.IntProperty(
        name="Resolution",
        description="Width and height of the output square PNG",
        default=2048,
        min=256,
        max=16384
    )
    line_thickness: bpy.props.IntProperty(
        name="Line Thickness",
        description="Line stroke thickness in pixels",
        default=3,
        min=1,
        max=50
    )
    
    @classmethod
    def poll(cls, context):
        return context.active_object is not None and context.active_object.type in ('MESH', 'CURVE')
        
    def execute(self, context):
        obj = context.active_object
        props = context.scene.contour_slicer_props
        
        if props.axis == 'Z':
            def to_2d_co(v): return Vector((v.x, v.y))
        elif props.axis == 'Y':
            def to_2d_co(v): return Vector((v.x, v.z))
        else: # 'X'
            def to_2d_co(v): return Vector((v.y, v.z))

        depsgraph = context.evaluated_depsgraph_get()
        eval_obj = obj.evaluated_get(depsgraph)
        try:
            eval_mesh = eval_obj.to_mesh()
        except Exception:
            eval_mesh = None
            
        mesh_data = eval_mesh if eval_mesh else obj.data

        world_verts = [obj.matrix_world @ v.co for v in mesh_data.vertices]
        if not world_verts:
            self.report({'WARNING'}, "No coordinates found to export.")
            if eval_mesh:
                try:
                    eval_obj.to_mesh_clear()
                except AttributeError:
                    pass
                try:
                    bpy.data.meshes.remove(eval_mesh)
                except Exception:
                    pass
            return {'CANCELLED'}

        coords_2d = [to_2d_co(v) for v in world_verts]
        min_x = min(co.x for co in coords_2d)
        max_x = max(co.x for co in coords_2d)
        min_y = min(co.y for co in coords_2d)
        max_y = max(co.y for co in coords_2d)
        
        range_x = max_x - min_x
        range_y = max_y - min_y
        max_range = max(range_x, range_y) if max(range_x, range_y) != 0.0 else 1.0
        
        w = self.resolution
        h = self.resolution
        margin = int(self.resolution * 0.05)
        scale = (w - 2 * margin) / max_range
        
        def norm(co):
            nx = int(margin + (co.x - min_x) * scale + ((w - 2 * margin) - range_x * scale) / 2.0)
            ny = int(margin + (co.y - min_y) * scale + ((h - 2 * margin) - range_y * scale) / 2.0)
            return nx, ny

        pixels = [1.0] * (w * h * 4)
        thickness = self.line_thickness
        half_thick = thickness // 2
        
        def draw_line(x0, y0, x1, y1):
            dx = abs(x1 - x0)
            dy = abs(y1 - y0)
            sx = 1 if x0 < x1 else -1
            sy = 1 if y0 < y1 else -1
            err = dx - dy
            
            while True:
                for ox in range(-half_thick, half_thick + 1):
                    for oy in range(-half_thick, half_thick + 1):
                        px = x0 + ox
                        py = y0 + oy
                        if 0 <= px < w and 0 <= py < h:
                            idx = (py * w + px) * 4
                            pixels[idx] = 0.0
                            pixels[idx+1] = 0.0
                            pixels[idx+2] = 0.0
                            pixels[idx+3] = 1.0
                            
                if x0 == x1 and y0 == y1:
                    break
                e2 = 2 * err
                if e2 > -dy:
                    err -= dy
                    x0 += sx
                if e2 < dx:
                    err += dx
                    y0 += sy

        for e in mesh_data.edges:
            v1 = mesh_data.vertices[e.vertices[0]]
            v2 = mesh_data.vertices[e.vertices[1]]
            co1 = norm(to_2d_co(obj.matrix_world @ v1.co))
            co2 = norm(to_2d_co(obj.matrix_world @ v2.co))
            draw_line(co1[0], co1[1], co2[0], co2[1])

        image_name = "Contour_PNG_Export_Temp"
        img = bpy.data.images.new(name=image_name, width=w, height=h, alpha=False)
        img.pixels = pixels
        
        img.filepath_raw = self.filepath
        img.file_format = 'PNG'
        img.save()
        
        bpy.data.images.remove(img)
        
        if eval_mesh:
            try:
                eval_obj.to_mesh_clear()
            except AttributeError:
                pass
            try:
                bpy.data.meshes.remove(eval_mesh)
            except Exception:
                pass
                
        self.report({'INFO'}, f"Successfully exported PNG image to {self.filepath}")
        return {'FINISHED'}

class VIEW3D_PT_contour_slicer(bpy.types.Panel):
    bl_label = "Contour Slicer & Surface Builder"
    bl_idname = "VIEW3D_PT_contour_slicer"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = 'Contours'

    def draw(self, context):
        layout = self.layout
        props = context.scene.contour_slicer_props
        obj = context.active_object

        # --- Slicing Section ---
        box_slice = layout.box()
        box_slice.label(text="Slicing", icon='MOD_BOOLEAN')
        
        col = box_slice.column(align=True)
        col.prop(props, "axis")
        col.prop(props, "step_size")
        col.prop(props, "offset")
        
        col.prop(props, "use_major_minor")
        if props.use_major_minor:
            col.prop(props, "major_interval")
        
        row1 = box_slice.row()
        row1.scale_y = 1.5
        row1.operator("object.slice_contours", text="Cut Contours", icon='MOD_BOOLEAN')

        # --- Post-Processing Section ---
        box_post = layout.box()
        box_post.label(text="Post-Processing", icon='MODIFIER')
        
        col_heal = box_post.column(align=True)
        col_heal.prop(props, "healing_threshold", text="Healing Threshold")
        col_heal.operator("object.heal_gaps_action", text="Heal Open Gaps", icon='MESH_DATA')
        
        col_len = box_post.column(align=True)
        col_len.prop(props, "min_line_length")
        col_len.operator("object.remove_short_lines", text="Remove Short Contours", icon='X')
        
        col_smooth = box_post.column(align=True)
        col_smooth.operator("object.smooth_contours_action", text="Smooth Contours", icon='MOD_SMOOTH')
        
        # --- Contour Labels Section ---
        box_lbl = layout.box()
        row_header = box_lbl.row(align=True)
        row_header.alignment = 'LEFT'
        icon_lbl = 'TRIA_DOWN' if props.show_labels_panel else 'TRIA_RIGHT'
        row_header.prop(
            props,
            "show_labels_panel",
            icon=icon_lbl,
            text="Contour Labels",
            emboss=False
        )

        if props.show_labels_panel:
            col_lbl = box_lbl.column(align=True)
            row_scale = col_lbl.row(align=True)
            row_scale.prop(props, "label_scale", text="Size")
            row_scale.prop(props, "label_decimals", text="Decimals")
            col_lbl.prop(props, "label_unit", text="Unit Suffix")
            col_lbl.prop(props, "label_font_path", text="Optional Font")
            
            col_lbl.separator()
            col_lbl.label(text="Orientation & Scope:")
            row_rot = col_lbl.row(align=True)
            row_rot.prop(props, "label_rotation_mode", expand=True)
            col_lbl.prop(props, "label_target_mode", text="Scope")
            if props.label_target_mode == 'ONE_PER_HEIGHT':
                col_lbl.prop(props, "label_interval", text="Interval")
            col_lbl.prop(props, "label_align_mode", text="Alignment Line")

            col_lbl.separator()
            col_lbl.label(text="Line Cutting & Mesh Options:")
            col_lbl.prop(props, "carve_gaps", text="Cut Gaps for Numbers")
            if props.carve_gaps:
                col_lbl.prop(props, "gap_size", text="Gap Padding")
            col_lbl.prop(props, "convert_to_mesh_lines", text="Convert to Mesh Lines")
            col_lbl.prop(props, "merge_with_contours", text="Merge Directly into Contours")

            col_lbl.separator()
            col_lbl.label(text="Elevation Datum:")
            box_datum = col_lbl.box()
            box_datum.prop(props, "use_custom_datum", text="Custom Elevation Datum")
            if props.use_custom_datum:
                col_d = box_datum.column(align=True)
                col_d.prop(props, "datum_elevation", text="Datum Height")
                col_d.prop(props, "datum_coord", text="Reference Coord")
                col_d.operator("object.set_datum_from_cursor", text="Set from 3D Cursor", icon='PIVOT_CURSOR')

            row_lbl = col_lbl.row()
            row_lbl.scale_y = 1.4
            row_lbl.operator("object.add_altitude_labels", text="Generate Labels", icon='FONT_DATA')
        
        # --- Curve Conversion & Splines ---
        box_conv = layout.box()
        box_conv.label(text="Spline & Format Conversion", icon='FILE_REFRESH')
        
        col_conv = box_conv.column(align=True)
        col_conv.operator("object.convert_contours", text="Curve <-> Mesh", icon='FILE_REFRESH')
        
        if obj and obj.type == 'CURVE':
            col_conv.separator()
            row_spline = col_conv.row(align=True)
            row_spline.prop(props, "spline_type", expand=True)

        # --- Surface Generation Section ---
        box_surf = layout.box()
        box_surf.label(text="Continuous Surface Generation", icon='MOD_REMESH')
        
        col2 = box_surf.column(align=True)
        col2.prop(props, "staircase_mode")
        col2.prop(props, "use_hypsometric")
        
        row_excl = col2.row(align=True)
        row_excl.prop(props, "exclude_top_faces")
        row_excl.prop(props, "exclude_bottom_faces")
        
        row2 = box_surf.row()
        row2.scale_y = 1.5
        row2.operator("object.skin_contours", text="Build Solid Terrain", icon='MOD_REMESH')

        # --- Export Section ---
        box_exp = layout.box()
        box_exp.label(text="Exporter", icon='EXPORT')
        
        col_exp = box_exp.column(align=True)
        col_exp.operator("export.contours_dxf", text="Export to DXF (CAD)", icon='EXPORT')
        col_exp.operator("export.contours_svg", text="Export to SVG (Vector)", icon='EXPORT')
        col_exp.operator("export.contours_pdf", text="Export to PDF (Document)", icon='EXPORT')
        col_exp.operator("export.contours_png", text="Export to PNG (Image)", icon='EXPORT')

classes = (
    ContourSlicerProperties,
    OBJECT_OT_slice_contours,
    OBJECT_OT_skin_contours_delaunay,
    OBJECT_OT_smooth_contours_action,
    OBJECT_OT_heal_gaps_action,
    OBJECT_OT_remove_short_lines,
    OBJECT_OT_set_datum_from_cursor,
    OBJECT_OT_add_altitude_labels,
    OBJECT_OT_convert_contours,
    EXPORT_OT_contours_dxf,
    EXPORT_OT_contours_svg,
    EXPORT_OT_contours_pdf,
    EXPORT_OT_contours_png,
    VIEW3D_PT_contour_slicer
)

def register():
    for cls in classes:
        bpy.utils.register_class(cls)
    bpy.types.Scene.contour_slicer_props = bpy.props.PointerProperty(type=ContourSlicerProperties)

def unregister():
    for cls in reversed(classes):
        try:
            bpy.utils.unregister_class(cls)
        except Exception:
            pass
    if hasattr(bpy.types.Scene, 'contour_slicer_props'):
        try:
            del bpy.types.Scene.contour_slicer_props
        except Exception:
            pass

if __name__ == "__main__":
    register()
