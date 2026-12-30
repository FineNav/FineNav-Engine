#  Copyright (c) 2026.
#  IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
#  All rights reserved.

import math
import os
import xml.etree.ElementTree as ET

import xacro

from thirdparty.sdformat_tools.sdf_util import parse_model_uri


def _identity_pose():
    return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def _parse_pose(pose_elem):
    if pose_elem is None or pose_elem.text is None:
        return _identity_pose(), None

    values = [float(value) for value in pose_elem.text.split()]
    if len(values) != 6:
        raise ValueError(
            f"Expected 6 pose values, got {len(values)} from '{pose_elem.text}'"
        )
    return tuple(values), pose_elem.get("relative_to")


def _parse_vector3(text, default):
    if text is None:
        return default
    values = [float(value) for value in text.split()]
    if len(values) != 3:
        raise ValueError(f"Expected 3 vector values, got '{text}'")
    return tuple(values)


def _rpy_to_matrix(roll, pitch, yaw):
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)

    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _matrix_multiply(a, b):
    return [
        [
            a[row][0] * b[0][col]
            + a[row][1] * b[1][col]
            + a[row][2] * b[2][col]
            for col in range(3)
        ]
        for row in range(3)
    ]


def _matrix_vector_multiply(matrix, vector):
    return [
        matrix[0][0] * vector[0]
        + matrix[0][1] * vector[1]
        + matrix[0][2] * vector[2],
        matrix[1][0] * vector[0]
        + matrix[1][1] * vector[1]
        + matrix[1][2] * vector[2],
        matrix[2][0] * vector[0]
        + matrix[2][1] * vector[1]
        + matrix[2][2] * vector[2],
    ]


def _matrix_transpose(matrix):
    return [[matrix[col][row] for col in range(3)] for row in range(3)]


def _matrix_to_rpy(matrix):
    if abs(matrix[2][0]) < 1.0 - 1e-12:
        pitch = math.asin(-matrix[2][0])
        roll = math.atan2(matrix[2][1], matrix[2][2])
        yaw = math.atan2(matrix[1][0], matrix[0][0])
        return roll, pitch, yaw

    pitch = math.pi / 2.0 if matrix[2][0] <= -1.0 else -math.pi / 2.0
    roll = math.atan2(-matrix[0][1], matrix[1][1])
    return roll, pitch, 0.0


def _compose_pose(parent_pose, child_pose):
    parent_rotation = _rpy_to_matrix(*parent_pose[3:])
    child_rotation = _rpy_to_matrix(*child_pose[3:])
    child_translation = list(child_pose[:3])

    rotated_child = _matrix_vector_multiply(parent_rotation, child_translation)
    translation = tuple(parent_pose[i] + rotated_child[i] for i in range(3))
    rotation = _matrix_to_rpy(_matrix_multiply(parent_rotation, child_rotation))
    return (*translation, *rotation)


def _invert_pose(pose):
    rotation = _rpy_to_matrix(*pose[3:])
    rotation_inv = _matrix_transpose(rotation)
    translation = [-pose[0], -pose[1], -pose[2]]
    translated = _matrix_vector_multiply(rotation_inv, translation)
    rotation_rpy = _matrix_to_rpy(rotation_inv)
    return (*translated, *rotation_rpy)


def _relative_pose(parent_pose, child_pose):
    return _compose_pose(_invert_pose(parent_pose), child_pose)


def _poses_close(a, b, tolerance=1e-6):
    if any(abs(a[index] - b[index]) > tolerance for index in range(3)):
        return False
    rotation_a = _rpy_to_matrix(*a[3:])
    rotation_b = _rpy_to_matrix(*b[3:])
    return all(
        abs(rotation_a[row][col] - rotation_b[row][col]) <= tolerance
        for row in range(3)
        for col in range(3)
    )


def _clean_float(value):
    return 0.0 if abs(value) < 1e-12 else value


def _format_values(values):
    return " ".join(f"{_clean_float(float(value)):.12g}" for value in values)


def _add_origin(parent, pose):
    return ET.SubElement(
        parent,
        "origin",
        {
            "xyz": _format_values(pose[:3]),
            "rpy": _format_values(pose[3:]),
        },
    )


class _SdfPoseGraph:
    def __init__(self, model):
        self.model = model
        self.model_name = model.get("name", "")
        self.specs = {}
        self.cache = {"__model__": _identity_pose()}
        self.resolving = set()
        self._collect_frames()

    def _add_frame(self, name, parent, pose):
        if not name:
            raise ValueError("Encountered an SDF entity without a name")
        if name in self.specs or name == "__model__":
            raise ValueError(f"Duplicate SDF frame name '{name}'")
        self.specs[name] = (parent or "__model__", pose)

    def _collect_frames(self):
        for link in self.model.findall("link"):
            pose, relative_to = _parse_pose(link.find("pose"))
            self._add_frame(link.get("name"), relative_to, pose)

        for frame in self.model.findall("frame"):
            pose, relative_to = _parse_pose(frame.find("pose"))
            parent = relative_to or frame.get("attached_to")
            self._add_frame(frame.get("name"), parent, pose)

        for link in self.model.findall("link"):
            link_name = link.get("name")
            for sensor in link.findall("sensor"):
                pose, relative_to = _parse_pose(sensor.find("pose"))
                self._add_frame(
                    sensor.get("name"),
                    relative_to or link_name,
                    pose,
                )

        for joint in self.model.findall("joint"):
            pose, relative_to = _parse_pose(joint.find("pose"))
            child = joint.findtext("child")
            if not child:
                raise ValueError(f"SDF joint '{joint.get('name')}' has no child link")
            self._add_frame(
                joint.get("name"),
                relative_to or child,
                pose,
            )

    def resolve(self, frame_name):
        if frame_name in (None, "", "__model__", self.model_name):
            return _identity_pose()
        if frame_name in self.cache:
            return self.cache[frame_name]
        if frame_name not in self.specs:
            raise ValueError(f"Unknown SDF frame '{frame_name}'")
        if frame_name in self.resolving:
            raise ValueError(f"Cycle detected while resolving SDF frame '{frame_name}'")

        self.resolving.add(frame_name)
        parent_name, local_pose = self.specs[frame_name]
        resolved = _compose_pose(self.resolve(parent_name), local_pose)
        self.resolving.remove(frame_name)
        self.cache[frame_name] = resolved
        return resolved


def _element_pose_in_link(graph, link_name, element):
    pose, relative_to = _parse_pose(element.find("pose"))
    if relative_to in (None, "", link_name):
        return pose

    pose_in_model = _compose_pose(graph.resolve(relative_to), pose)
    return _relative_pose(graph.resolve(link_name), pose_in_model)


def _resolve_mesh_uri(uri):
    uri = uri.strip()
    if uri.startswith("model://"):
        path = parse_model_uri(uri)
        if not path:
            raise ValueError(f"Could not resolve mesh URI '{uri}'")
        return "file://" + os.path.normpath(path)
    if uri.startswith("file://"):
        return uri
    if os.path.isabs(uri):
        return "file://" + os.path.normpath(uri)
    raise ValueError(f"Unsupported mesh URI '{uri}'")


def _convert_geometry(sdf_element, urdf_parent):
    sdf_geometry = sdf_element.find("geometry")
    if sdf_geometry is None:
        raise ValueError("SDF visual/collision is missing <geometry>")

    for geometry in sdf_geometry:
        if geometry.tag == "mesh":
            uri = geometry.findtext("uri")
            if not uri:
                raise ValueError("SDF mesh geometry is missing <uri>")
            attributes = {"filename": _resolve_mesh_uri(uri)}
            scale = geometry.findtext("scale")
            if scale:
                attributes["scale"] = _format_values(_parse_vector3(scale, (1, 1, 1)))
            ET.SubElement(
                ET.SubElement(urdf_parent, "geometry"),
                "mesh",
                attributes,
            )
            return
        if geometry.tag == "box":
            size = geometry.findtext("size")
            if not size:
                raise ValueError("SDF box geometry is missing <size>")
            ET.SubElement(
                ET.SubElement(urdf_parent, "geometry"),
                "box",
                {"size": _format_values(_parse_vector3(size, (0, 0, 0)))},
            )
            return
        if geometry.tag == "cylinder":
            radius = geometry.findtext("radius")
            length = geometry.findtext("length")
            if radius is None or length is None:
                raise ValueError("SDF cylinder geometry is missing radius/length")
            ET.SubElement(
                ET.SubElement(urdf_parent, "geometry"),
                "cylinder",
                {
                    "radius": _format_values([float(radius)]),
                    "length": _format_values([float(length)]),
                },
            )
            return
        if geometry.tag == "sphere":
            radius = geometry.findtext("radius")
            if radius is None:
                raise ValueError("SDF sphere geometry is missing <radius>")
            ET.SubElement(
                ET.SubElement(urdf_parent, "geometry"),
                "sphere",
                {"radius": _format_values([float(radius)])},
            )
            return

    raise ValueError("No supported geometry found in SDF visual/collision")


def _convert_material(sdf_visual, urdf_visual, fallback_name):
    sdf_material = sdf_visual.find("material")
    if sdf_material is None:
        return

    diffuse = sdf_material.findtext("diffuse")
    if diffuse is None:
        return

    components = [float(value) for value in diffuse.split()]
    if len(components) == 3:
        components.append(1.0)
    if len(components) != 4:
        raise ValueError(f"Expected RGB or RGBA diffuse color, got '{diffuse}'")

    material = ET.SubElement(
        urdf_visual,
        "material",
        {"name": sdf_material.get("name") or fallback_name},
    )
    ET.SubElement(material, "color", {"rgba": _format_values(components)})


def _convert_inertial(sdf_link, urdf_link, link_name, graph):
    sdf_inertial = sdf_link.find("inertial")
    if sdf_inertial is None:
        return

    urdf_inertial = ET.SubElement(urdf_link, "inertial")
    _add_origin(
        urdf_inertial,
        _element_pose_in_link(graph, link_name, sdf_inertial),
    )

    mass = sdf_inertial.findtext("mass")
    if mass is None:
        raise ValueError(f"SDF link '{link_name}' inertial is missing <mass>")
    ET.SubElement(urdf_inertial, "mass", {"value": mass.strip()})

    sdf_inertia = sdf_inertial.find("inertia")
    if sdf_inertia is None:
        raise ValueError(f"SDF link '{link_name}' inertial is missing <inertia>")

    attributes = {}
    for name in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
        value = sdf_inertia.findtext(name)
        if value is None:
            raise ValueError(f"SDF link '{link_name}' inertia is missing <{name}>")
        attributes[name] = value.strip()
    ET.SubElement(urdf_inertial, "inertia", attributes)


def _convert_visual(sdf_link, urdf_link, link_name, graph):
    for sdf_visual in sdf_link.findall("visual"):
        attributes = {}
        if sdf_visual.get("name"):
            attributes["name"] = sdf_visual.get("name")
        urdf_visual = ET.SubElement(urdf_link, "visual", attributes)
        _add_origin(
            urdf_visual,
            _element_pose_in_link(graph, link_name, sdf_visual),
        )
        _convert_geometry(sdf_visual, urdf_visual)
        fallback_name = f"{link_name}_{sdf_visual.get('name', 'visual')}_material"
        _convert_material(sdf_visual, urdf_visual, fallback_name)


def _convert_collision(sdf_link, urdf_link, link_name, graph):
    for sdf_collision in sdf_link.findall("collision"):
        attributes = {}
        if sdf_collision.get("name"):
            attributes["name"] = sdf_collision.get("name")
        urdf_collision = ET.SubElement(urdf_link, "collision", attributes)
        _add_origin(
            urdf_collision,
            _element_pose_in_link(graph, link_name, sdf_collision),
        )
        _convert_geometry(sdf_collision, urdf_collision)


def _root_link_pose(graph, link_name):
    root_pose = graph.resolve(link_name)
    if not _poses_close(root_pose, _identity_pose()):
        raise ValueError(
            f"URDF cannot represent non-zero pose on root link '{link_name}': "
            f"{_format_values(root_pose)}"
        )


def _axis_in_joint_frame(graph, joint, joint_pose):
    axis = joint.find("axis")
    xyz_element = axis.find("xyz") if axis is not None else None
    raw_axis = _parse_vector3(
        xyz_element.text if xyz_element is not None else None,
        (0.0, 0.0, 1.0),
    )

    expressed_in = xyz_element.get("expressed_in") if xyz_element is not None else None
    if expressed_in:
        source_rotation = _rpy_to_matrix(*graph.resolve(expressed_in)[3:])
        axis_in_model = _matrix_vector_multiply(source_rotation, raw_axis)
        joint_rotation = _rpy_to_matrix(*joint_pose[3:])
        axis_in_joint = _matrix_vector_multiply(
            _matrix_transpose(joint_rotation),
            axis_in_model,
        )
    else:
        axis_in_joint = list(raw_axis)

    norm = math.sqrt(sum(component * component for component in axis_in_joint))
    if norm < 1e-12:
        raise ValueError(f"SDF joint '{joint.get('name')}' has a zero-length axis")
    return tuple(component / norm for component in axis_in_joint)


def _convert_joint(joint, urdf_root, graph, link_names):
    joint_name = joint.get("name")
    joint_type = joint.get("type")
    if joint_type not in {"fixed", "revolute", "continuous", "prismatic"}:
        raise ValueError(
            f"SDF joint '{joint_name}' has unsupported type '{joint_type}'"
        )

    parent = joint.findtext("parent")
    child = joint.findtext("child")
    if not parent or not child:
        raise ValueError(f"SDF joint '{joint_name}' is missing parent/child")
    if parent not in link_names or child not in link_names:
        raise ValueError(
            f"SDF joint '{joint_name}' references unknown link "
            f"parent='{parent}', child='{child}'"
        )

    joint_pose = graph.resolve(joint_name)
    child_pose = graph.resolve(child)
    if not _poses_close(joint_pose, child_pose):
        raise ValueError(
            f"SDF joint '{joint_name}' frame does not coincide with child link "
            f"'{child}'; URDF cannot represent a separate joint-to-child rest pose"
        )

    parent_pose = graph.resolve(parent)
    urdf_joint = ET.SubElement(
        urdf_root,
        "joint",
        {"name": joint_name, "type": joint_type},
    )
    _add_origin(urdf_joint, _relative_pose(parent_pose, joint_pose))
    ET.SubElement(urdf_joint, "parent", {"link": parent})
    ET.SubElement(urdf_joint, "child", {"link": child})

    if joint_type == "fixed":
        return

    ET.SubElement(
        urdf_joint,
        "axis",
        {"xyz": _format_values(_axis_in_joint_frame(graph, joint, joint_pose))},
    )

    sdf_axis = joint.find("axis")
    sdf_limit = sdf_axis.find("limit") if sdf_axis is not None else None
    if sdf_limit is not None:
        limit_attributes = {}
        for name in ("lower", "upper", "effort", "velocity"):
            value = sdf_limit.findtext(name)
            if value is not None:
                limit_attributes[name] = value.strip()
        if limit_attributes:
            ET.SubElement(urdf_joint, "limit", limit_attributes)
    elif joint_type in {"revolute", "prismatic"}:
        raise ValueError(f"SDF joint '{joint_name}' is missing <limit>")

    sdf_dynamics = sdf_axis.find("dynamics") if sdf_axis is not None else None
    if sdf_dynamics is not None:
        dynamics_attributes = {}
        for name in ("damping", "friction"):
            value = sdf_dynamics.findtext(name)
            if value is not None:
                dynamics_attributes[name] = value.strip()
        if dynamics_attributes:
            ET.SubElement(urdf_joint, "dynamics", dynamics_attributes)


def _validate_urdf_tree(urdf_root, graph):
    links = urdf_root.findall("link")
    joints = urdf_root.findall("joint")
    link_names = [link.get("name") for link in links]
    if len(link_names) != len(set(link_names)):
        raise ValueError("Generated URDF contains duplicate link names")

    for link in links:
        if link.find("origin") is not None:
            raise ValueError(
                f"Generated URDF link '{link.get('name')}' contains an invalid origin"
            )

    link_name_set = set(link_names)
    child_links = set()
    adjacency = {name: [] for name in link_names}
    for joint in joints:
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            raise ValueError(f"Generated joint '{joint.get('name')}' is incomplete")
        parent_name = parent.get("link")
        child_name = child.get("link")
        if parent_name not in link_name_set or child_name not in link_name_set:
            raise ValueError(
                f"Generated joint '{joint.get('name')}' references an unknown link"
            )
        if child_name in child_links:
            raise ValueError(
                f"Generated URDF link '{child_name}' has more than one parent joint"
            )
        child_links.add(child_name)
        adjacency[parent_name].append(child_name)

        axis = joint.find("axis")
        if axis is not None:
            axis_values = _parse_vector3(axis.get("xyz"), (0.0, 0.0, 0.0))
            if abs(math.sqrt(sum(value * value for value in axis_values)) - 1.0) > 1e-6:
                raise ValueError(
                    f"Generated joint '{joint.get('name')}' has a non-unit axis"
                )

    roots = [name for name in link_names if name not in child_links]
    if len(roots) != 1:
        raise ValueError(
            f"Generated URDF must have exactly one root link, found {roots}"
        )
    _root_link_pose(graph, roots[0])

    visited = set()

    def visit(link_name):
        if link_name in visited:
            raise ValueError(f"Cycle detected in generated URDF at '{link_name}'")
        visited.add(link_name)
        for child_name in adjacency[link_name]:
            visit(child_name)

    visit(roots[0])
    if visited != link_name_set:
        missing = sorted(link_name_set - visited)
        raise ValueError(f"Generated URDF contains disconnected links: {missing}")


def generate_robot_sdf(xacro_path, mappings=None):
    """Expand a ``.sdf.xacro`` template into plain SDF XML."""
    mappings = mappings or {}
    return xacro.process_file(xacro_path, mappings=mappings).toxml()


def generate_robot_urdf_from_sdf(sdf_xml):
    sdf_root = ET.fromstring(sdf_xml)
    model = sdf_root.find("model")
    if model is None:
        raise ValueError("Could not find <model> in generated SDF XML")

    graph = _SdfPoseGraph(model)
    urdf_root = ET.Element(
        "robot",
        {"name": model.get("name", "robot")},
    )

    sdf_links = model.findall("link")
    link_names = {link.get("name") for link in sdf_links}
    for sdf_link in sdf_links:
        link_name = sdf_link.get("name")
        if not link_name:
            raise ValueError("Encountered an SDF link without a name")
        urdf_link = ET.SubElement(urdf_root, "link", {"name": link_name})
        _convert_inertial(sdf_link, urdf_link, link_name, graph)
        _convert_visual(sdf_link, urdf_link, link_name, graph)
        _convert_collision(sdf_link, urdf_link, link_name, graph)

    for joint in model.findall("joint"):
        _convert_joint(joint, urdf_root, graph, link_names)

    _validate_urdf_tree(urdf_root, graph)
    ET.indent(urdf_root, space="  ")
    return '<?xml version="1.0"?>\n' + ET.tostring(urdf_root, encoding="unicode")
