"""Run: blender -b --factory-startup --python-exit-code 1 --python smoke_test.py"""
from pathlib import Path
import tempfile
import importlib.util
import sys
import bpy

ROOT = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("contour_slicer_smoke", ROOT / "__init__.py")
addon = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = addon
spec.loader.exec_module(addon)
addon.register()
props = bpy.context.scene.contour_slicer_props

def make_terrain():
    # A synthetic slope; no third-party survey data.
    mesh = bpy.data.meshes.new("SmokeTerrain")
    verts = [(x, y, 0.4*x + 0.2*y) for y in range(7) for x in range(9)]
    faces = [(y*9+x,y*9+x+1,(y+1)*9+x+1,(y+1)*9+x) for y in range(6) for x in range(8)]
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    obj = bpy.data.objects.new("SmokeTerrain", mesh)
    bpy.context.collection.objects.link(obj)
    return obj

def set_active(obj):
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj

def clone(obj):
    new = obj.copy()
    new.data = obj.data.copy()
    bpy.context.collection.objects.link(new)
    return new

terrain = make_terrain()
for axis in ("X", "Y", "Z"):
    set_active(terrain)
    props.axis = axis
    props.step_size=0.5
    props.offset=0.05
    props.use_major_minor=False
    assert bpy.ops.object.slice_contours() == {"FINISHED"}
    c=bpy.context.active_object
    assert c != terrain and len(c.data.edges)>0 and len(c.data.polygons)==0
    print("Sliced",axis,len(c.data.vertices),len(c.data.edges))
    if axis=="Z": contours=c
    else:
        props.staircase_mode=True
        props.use_hypsometric=False
        assert bpy.ops.object.skin_contours()=={"FINISHED"}
        stepped=bpy.context.active_object
        plane_indices=(1,2) if axis=="X" else (0,2)
        for i in plane_indices:
            ranges = [v.co[i] for v in c.data.vertices]
            out_coords = [v.co[i] for v in stepped.data.vertices]
            assert min(out_coords) >= min(ranges) - 0.0001
            assert max(out_coords) <= max(ranges) + 0.0001
        assert len(stepped.data.polygons)>0
        print("Stepped surface",axis,len(stepped.data.polygons))
assert len(terrain.data.polygons)==48, "Source should be preserved"

props.axis="Z"
set_active(terrain)
props.use_major_minor=True
props.major_interval=2
assert bpy.ops.object.slice_contours()=={"FINISHED"}
assert len(bpy.context.selected_objects)==2
assert all(len(o.data.edges)>0 for o in bpy.context.selected_objects)
print("Major/minor separation verified")

for staircase in (False,True):
    set_active(contours)
    props.staircase_mode=staircase
    props.use_hypsometric=True
    assert bpy.ops.object.skin_contours()=={"FINISHED"}
    out=bpy.context.active_object
    assert out!=contours and len(out.data.polygons)>0
    assert "Hypsometric" in out.data.color_attributes
    print("Surface", "stepped" if staircase else "continuous",len(out.data.polygons))

label_obj=clone(contours)
set_active(label_obj)
props.label_font_path=""
props.carve_gaps=False
props.label_scale=0.1
props.label_unit="m"
props.label_decimals=1
props.use_custom_datum=True
props.datum_elevation=85.0
props.datum_coord=0.0
props.convert_to_mesh_lines=False
props.merge_with_contours=False
assert bpy.ops.object.add_altitude_labels()=={"FINISHED"}
parent=bpy.data.objects.get(f"{label_obj.name}_Labels")
assert parent is not None
assert len(parent.children)>0 and all(c.type=="FONT" for c in parent.children)
assert all(c.data.body.endswith("m") for c in parent.children)
print("Font labels",len(parent.children))

props.convert_to_mesh_lines=True
assert bpy.ops.object.add_altitude_labels()=={"FINISHED"}
parent=bpy.data.objects.get(f"{label_obj.name}_Labels")
assert parent is not None and len(parent.children)>0
assert all(c.type=="MESH" and len(c.data.edges)>0 and len(c.data.polygons)==0 for c in parent.children)
print("Outline-only mesh labels",len(parent.children))

props.merge_with_contours=True
before=len(label_obj.data.edges)
assert bpy.ops.object.add_altitude_labels()=={"FINISHED"}
assert len(label_obj.data.edges)>before
print("Merged labels",len(label_obj.data.edges)-before,"new edges")

work = clone(contours)
set_active(work)
props.healing_threshold=.00001
props.min_line_length=.00001
assert bpy.ops.object.heal_gaps_action()=={"FINISHED"}
assert bpy.ops.object.remove_short_lines()=={"FINISHED"}
assert bpy.ops.object.smooth_contours_action()=={"FINISHED"}
assert len(work.data.edges)>0
print("Post-processing verified")

# Export the active mesh and a converted curve.
with tempfile.TemporaryDirectory(prefix="contour-smoke-") as directory:
    p=Path(directory)
    for name in ("mesh","curve"):
        if name=="mesh":
            set_active(contours)
        else:
            c=clone(contours)
            set_active(c)
            assert bpy.ops.object.convert_contours()=={"FINISHED"}
            assert bpy.context.active_object.type=="CURVE"
        for ext,op,args in (
            ("dxf",bpy.ops.export.contours_dxf,{}),
            ("svg",bpy.ops.export.contours_svg,{}),
            ("pdf",bpy.ops.export.contours_pdf,{}),
            ("png",bpy.ops.export.contours_png,{"resolution":256}),
        ):
            path=p/f"{name}.{ext}"
            assert op(filepath=str(path),**args)=={"FINISHED"}, (name,ext)
            assert path.stat().st_size>100, (name,ext,path.stat().st_size)
            content=path.read_bytes()
            if ext=="dxf": assert content.endswith(b"EOF\n") and b"ENTITIES" in content
            if ext=="svg": assert b"<svg" in content and b"<line " in content
            if ext=="pdf": assert content.startswith(b"%PDF-1.4") and b"%%EOF" in content
            if ext=="png": assert content.startswith(b"\x89PNG\r\n\x1a\n")
            print("Export",name,ext,path.stat().st_size)
addon.unregister()
assert not hasattr(bpy.types.Scene,"contour_slicer_props")
print("SMOKE TEST PASSED")
