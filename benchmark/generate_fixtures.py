from __future__ import annotations

from pathlib import Path

from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
from OCP.BRep import BRep_Builder
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeSphere, BRepPrimAPI_MakeTorus
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.IFSelect import IFSelect_RetDone
from OCP.TopoDS import TopoDS_Compound
from OCP.gp import gp_Ax2, gp_Ax3, gp_Dir, gp_Pnt, gp_Sphere


ROOT = Path(__file__).resolve().parent
FIXTURES = ROOT / "fixtures"


def main() -> None:
    FIXTURES.mkdir(parents=True, exist_ok=True)
    write_shape(BRepPrimAPI_MakeBox(20, 15, 10).Shape(), FIXTURES / "negative_box_only.step")
    write_shape(BRepPrimAPI_MakeCylinder(8, 30).Shape(), FIXTURES / "negative_cylinder_only.step")
    write_shape(BRepPrimAPI_MakeTorus(10, 2).Shape(), FIXTURES / "negative_r_angle_torus.step")
    write_shape(make_mechanical_interference_part(), FIXTURES / "negative_mechanical_combo.step")
    write_shape(BRepPrimAPI_MakeSphere(12).Shape(), FIXTURES / "positive_full_sphere.step")
    write_shape(make_hemisphere_compound(), FIXTURES / "positive_hemisphere.step")
    write_shape(make_partial_sphere_compound(), FIXTURES / "positive_partial_sphere.step")
    write_shape(make_multi_sphere_compound(), FIXTURES / "positive_multi_sphere.step")
    write_shape(make_tiny_patch_compound(), FIXTURES / "negative_tiny_spherical_patch.step")
    write_shape(make_disjoint_patch_compound(), FIXTURES / "negative_two_disjoint_patches_same_sphere.step")
    write_shape(make_non_smooth_patch_cluster(), FIXTURES / "negative_non_smooth_patch_cluster.step")


def write_shape(shape, path: Path) -> None:
    writer = STEPControl_Writer()
    writer.Transfer(shape, STEPControl_AsIs)
    status = writer.Write(str(path))
    if status != IFSelect_RetDone:
        raise RuntimeError(f"Failed to write STEP fixture: {path}")


def make_tiny_patch_compound():
    sphere = gp_Sphere(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 10)
    face = BRepBuilderAPI_MakeFace(sphere, 0.0, 0.7, -0.18, 0.18).Face()
    return make_compound([face])


def make_hemisphere_compound():
    sphere = gp_Sphere(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 10)
    face = BRepBuilderAPI_MakeFace(sphere, 0.0, 6.283185307179586, -1.5707963267948966, 0.0).Face()
    return make_compound([face])


def make_partial_sphere_compound():
    sphere = gp_Sphere(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 10)
    face = BRepBuilderAPI_MakeFace(sphere, 0.3, 4.6, -1.0, 0.35).Face()
    return make_compound([face])


def make_disjoint_patch_compound():
    sphere = gp_Sphere(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 10)
    face_a = BRepBuilderAPI_MakeFace(sphere, 0.0, 0.8, -0.2, 0.2).Face()
    face_b = BRepBuilderAPI_MakeFace(sphere, 3.2, 4.0, -0.2, 0.2).Face()
    return make_compound([face_a, face_b])


def make_multi_sphere_compound():
    sphere_a = BRepPrimAPI_MakeSphere(gp_Pnt(-30, 0, 0), 8).Shape()
    sphere_b = BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), 10).Shape()
    sphere_c = BRepPrimAPI_MakeSphere(gp_Pnt(28, 0, 0), 6).Shape()
    return make_compound([sphere_a, sphere_b, sphere_c])


def make_non_smooth_patch_cluster():
    sphere_a = gp_Sphere(gp_Ax3(gp_Pnt(-2, 0, 0), gp_Dir(0, 0, 1)), 10)
    sphere_b = gp_Sphere(gp_Ax3(gp_Pnt(2, 0, 0), gp_Dir(0, 0, 1)), 10)
    face_a = BRepBuilderAPI_MakeFace(sphere_a, 0.0, 0.75, -0.22, 0.22).Face()
    face_b = BRepBuilderAPI_MakeFace(sphere_b, 2.8, 3.55, -0.22, 0.22).Face()
    return make_compound([face_a, face_b])


def make_mechanical_interference_part():
    base = BRepPrimAPI_MakeBox(24, 18, 8).Shape()
    cylinder = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(24, 9, 4), gp_Dir(1, 0, 0)), 4, 16).Shape()
    torus = BRepPrimAPI_MakeTorus(gp_Ax2(gp_Pnt(8, 9, 8), gp_Dir(0, 0, 1)), 5, 1.2).Shape()
    fused = BRepAlgoAPI_Fuse(base, cylinder).Shape()
    fused = BRepAlgoAPI_Fuse(fused, torus).Shape()
    return fused


def make_compound(faces: list):
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    for face in faces:
        builder.Add(compound, face)
    return compound


if __name__ == "__main__":
    main()
