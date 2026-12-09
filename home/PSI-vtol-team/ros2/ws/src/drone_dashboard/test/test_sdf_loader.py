from pathlib import Path

from drone_dashboard.models import load_sdf_scene


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_default_sdf_contains_renderable_3d_geometry():
    scene = load_sdf_scene(PACKAGE_ROOT / "models" / "default_quad" / "model.sdf")

    assert scene["name"] == "psi_default_quad"
    assert len(scene["visuals"]) >= 11
    assert {item["geometry"]["type"] for item in scene["visuals"]} >= {"box", "cylinder"}
    assert any(item["name"] == "realsense_d465_housing" for item in scene["visuals"])


def test_mesh_uses_collision_box_fallback(tmp_path):
    mesh_dir = tmp_path / "meshes"
    mesh_dir.mkdir()
    (mesh_dir / "mesh.dae").write_text("<COLLADA/>", encoding="utf-8")
    sdf = tmp_path / "mesh.sdf"
    sdf.write_text(
        """<?xml version='1.0'?>
<sdf version='1.10'><model name='mesh_model'><link name='base'>
  <collision name='body'><geometry><box><size>1 2 0.2</size></box></geometry></collision>
  <visual name='body_mesh'><geometry><mesh><uri>model://body/meshes/mesh.dae</uri></mesh></geometry></visual>
</link></model></sdf>""",
        encoding="utf-8",
    )

    geometry = load_sdf_scene(sdf)["visuals"][0]["geometry"]
    assert geometry["type"] == "mesh_fallback"
    assert geometry["size"] == [1.0, 2.0, 0.2]
    assert geometry["resolvedUri"].endswith("/meshes/mesh.dae")
