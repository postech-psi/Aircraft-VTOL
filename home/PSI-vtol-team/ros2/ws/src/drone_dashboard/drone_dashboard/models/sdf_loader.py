from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any


class SdfModelError(RuntimeError):
    pass


def _numbers(text: str | None, count: int, default: list[float]) -> list[float]:
    if not text:
        return list(default)
    try:
        values = [float(value) for value in text.split()]
    except ValueError:
        return list(default)
    if len(values) < count:
        values.extend(default[len(values) : count])
    return values[:count]


def _pose(element: ET.Element | None) -> dict[str, list[float]]:
    values = _numbers(element.findtext("pose") if element is not None else None, 6, [0.0] * 6)
    return {"position": values[:3], "rotation": values[3:]}


def _material(visual: ET.Element) -> dict[str, Any]:
    diffuse = _numbers(visual.findtext("material/diffuse"), 4, [0.18, 0.35, 0.58, 1.0])
    return {
        "color": [max(0.0, min(1.0, value)) for value in diffuse[:3]],
        "opacity": max(0.05, min(1.0, diffuse[3])),
    }


def _resolve_mesh_uri(uri: str, model_path: Path | None) -> str:
    if not uri or model_path is None:
        return ""
    candidates: list[Path] = []
    if uri.startswith("model://"):
        model_relative = Path(uri[len("model://") :])
        parts = model_relative.parts
        if len(parts) > 1:
            candidates.append(model_path.parent / Path(*parts[1:]))
        candidates.append(model_path.parent.parent / model_relative)
        for search_root in os.environ.get("GZ_SIM_RESOURCE_PATH", "").split(os.pathsep):
            if search_root:
                candidates.append(Path(search_root) / model_relative)
    elif uri.startswith("file://"):
        candidates.append(Path(uri[len("file://") :]))
    else:
        candidates.append(model_path.parent / uri)
    for candidate in candidates:
        resolved = candidate.expanduser().resolve()
        if resolved.exists():
            return resolved.as_uri()
    return ""


def _geometry(
    element: ET.Element,
    fallback_size: list[float] | None = None,
    model_path: Path | None = None,
) -> dict[str, Any] | None:
    geometry = element.find("geometry")
    if geometry is None:
        return None

    box = geometry.find("box")
    if box is not None:
        return {"type": "box", "size": _numbers(box.findtext("size"), 3, [0.2, 0.2, 0.1])}

    cylinder = geometry.find("cylinder")
    if cylinder is not None:
        return {
            "type": "cylinder",
            "radius": float(cylinder.findtext("radius", "0.1")),
            "length": float(cylinder.findtext("length", "0.05")),
        }

    sphere = geometry.find("sphere")
    if sphere is not None:
        return {"type": "sphere", "radius": float(sphere.findtext("radius", "0.1"))}

    plane = geometry.find("plane")
    if plane is not None:
        size = _numbers(plane.findtext("size"), 2, [1.0, 1.0])
        return {"type": "box", "size": [size[0], size[1], 0.01]}

    mesh = geometry.find("mesh")
    if mesh is not None:
        uri = mesh.findtext("uri", "")
        return {
            "type": "mesh_fallback",
            "uri": uri,
            "resolvedUri": _resolve_mesh_uri(uri, model_path),
            "scale": _numbers(mesh.findtext("scale"), 3, [1.0, 1.0, 1.0]),
            "size": fallback_size or [0.6, 0.35, 0.08],
        }
    return None


def _collision_fallback(link: ET.Element, model_path: Path) -> list[float] | None:
    for collision in link.findall("collision"):
        geometry = _geometry(collision, model_path=model_path)
        if geometry and geometry.get("type") == "box":
            return geometry["size"]
    return None


def load_sdf_scene(path: str | Path) -> dict[str, Any]:
    """Parse the SDF subset used by the dashboard's Three.js renderer.

    Primitive visuals are rendered exactly. Mesh URIs are represented by the
    link collision box until a format-specific mesh loader is added.
    """

    model_path = Path(path).expanduser().resolve()
    if not model_path.exists():
        raise SdfModelError(f"SDF file does not exist: {model_path}")
    try:
        root = ET.parse(model_path).getroot()
    except ET.ParseError as exc:
        raise SdfModelError(f"Invalid SDF XML: {exc}") from exc

    model = root if root.tag == "model" else root.find("model")
    if model is None:
        model = root.find(".//model")
    if model is None:
        raise SdfModelError("No <model> element was found in the SDF file.")

    visuals: list[dict[str, Any]] = []
    for link in model.findall("link"):
        link_pose = _pose(link)
        fallback_size = _collision_fallback(link, model_path)
        for visual in link.findall("visual"):
            geometry = _geometry(visual, fallback_size=fallback_size, model_path=model_path)
            if geometry is None:
                continue
            visual_pose = _pose(visual)
            visuals.append(
                {
                    "name": visual.get("name", "visual"),
                    "link": link.get("name", "link"),
                    "linkPose": link_pose,
                    "pose": visual_pose,
                    "geometry": geometry,
                    "material": _material(visual),
                }
            )

    if not visuals:
        raise SdfModelError("The SDF model has no supported visual geometry.")

    return {
        "name": model.get("name", model_path.stem),
        "path": str(model_path),
        "modelPose": _pose(model),
        "visuals": visuals,
        "coordinateConvention": "PX4 NED input, dashboard XYZ uses Z up",
        "angleUnit": "rad",
        "pi": math.pi,
    }
