#!/usr/bin/env python3
# Copyright 2026 ETRI (Electronics and Telecommunications Research Institute)
#
# Licensed under the BSD-3-Clause license
#
# Written by SHO.LEE on 2026-08-06: 신규 파일 — RViz 시각화용 MJCF → URDF 변환 스크립트

"""
Convert MuJoCo MJCF model to URDF for visualization purposes.
This script extracts body/joint structure and mesh information from MJCF
and generates a URDF suitable for RViz visualization.
"""

import os
import sys
import xml.etree.ElementTree as ET
from typing import Dict, List, Tuple, Optional
import numpy as np


def parse_mjcf_mesh_dir(root: ET.Element, mjcf_dir: str) -> str:
    """Return the base directory MJCF mesh file= paths are relative to.

    MuJoCo resolves <mesh file="..."> against <compiler meshdir="..."> (or
    assetdir), itself relative to the model directory. Ignoring it makes every
    mesh path wrong for models that use meshdir (e.g. alice5.xml).
    """
    compiler = root.find('compiler')
    if compiler is None:
        return mjcf_dir
    mesh_dir = compiler.get('meshdir') or compiler.get('assetdir')
    if not mesh_dir:
        return mjcf_dir
    return os.path.normpath(os.path.join(mjcf_dir, mesh_dir))


def parse_mjcf_meshes(root: ET.Element, mjcf_dir: str) -> Dict[str, str]:
    """Parse mesh definitions from MJCF and return name->path mapping."""
    meshes = {}
    mesh_dir = parse_mjcf_mesh_dir(root, mjcf_dir)
    for asset in root.findall('.//asset'):
        for mesh in asset.findall('mesh'):
            name = mesh.get('name')
            file_path = mesh.get('file')
            if file_path:
                # If no name specified, extract from filename
                if not name:
                    # Get filename without extension as mesh name
                    name = os.path.splitext(os.path.basename(file_path))[0]
                # Convert relative path to absolute
                abs_path = os.path.normpath(os.path.join(mesh_dir, file_path))
                meshes[name] = abs_path
    return meshes


def is_visual_geom(geom: ET.Element) -> bool:
    """Decide whether a MJCF geom carries the visual (not collision) mesh.

    Two conventions are in use in this repo:
      * husky_piper.xml: a `*visual*` default class (class="husky/visual")
      * alice5.xml: no class, visual geoms are marked collision-free with
        contype="0" conaffinity="0" (usually group="1" density="0")
    """
    if 'visual' in (geom.get('class') or ''):
        return True
    if geom.get('mesh') is None:
        return False
    return geom.get('contype') == '0' and geom.get('conaffinity') == '0'


def parse_mjcf_materials(root: ET.Element) -> Dict[str, Tuple[float, float, float, float]]:
    """Parse material definitions from MJCF."""
    materials = {}
    for asset in root.findall('.//asset'):
        for material in asset.findall('material'):
            name = material.get('name')
            rgba_str = material.get('rgba')
            if name and rgba_str:
                rgba = [float(x) for x in rgba_str.split()]
                if len(rgba) == 3:
                    rgba.append(1.0)
                materials[name] = tuple(rgba)
    return materials


def quat_to_rpy(quat: List[float]) -> Tuple[float, float, float]:
    """Convert quaternion [w, x, y, z] to roll-pitch-yaw.
    
    Normalizes the quaternion before conversion.
    """
    w, x, y, z = quat
    
    # Normalize quaternion
    norm = np.sqrt(w*w + x*x + y*y + z*z)
    if norm > 0:
        w, x, y, z = w/norm, x/norm, y/norm, z/norm
    
    # Roll (x-axis rotation)
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = np.arctan2(sinr_cosp, cosr_cosp)
    
    # Pitch (y-axis rotation)
    sinp = 2 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = np.copysign(np.pi / 2, sinp)
    else:
        pitch = np.arcsin(sinp)
    
    # Yaw (z-axis rotation)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)
    
    return roll, pitch, yaw


def parse_body_recursive(
    body: ET.Element,
    parent_name: str,
    meshes: Dict[str, str],
    materials: Dict[str, Tuple],
    mjcf_dir: str,
    links: List[str],
    joints: List[str],
    processed_bodies: set,
    skip_free_joint: bool = False
) -> None:
    """Recursively parse MJCF body elements and generate URDF links and joints."""
    body_name = body.get('name')
    if not body_name or body_name in processed_bodies:
        return
    
    processed_bodies.add(body_name)
    
    # Parse position and orientation
    pos_str = body.get('pos', '0 0 0')
    pos = [float(x) for x in pos_str.split()]
    
    quat_str = body.get('quat')
    euler_str = body.get('euler')
    
    if quat_str:
        quat = [float(x) for x in quat_str.split()]
        # MuJoCo uses [w, x, y, z] format
        rpy = quat_to_rpy(quat)
    elif euler_str:
        euler = [float(x) for x in euler_str.split()]
        rpy = tuple(euler)
    else:
        rpy = (0, 0, 0)
    
    # Create URDF link
    link_xml = f'  <link name="{body_name}">\n'
    
    # Add inertial if available
    inertial = body.find('inertial')
    if inertial is not None:
        mass = inertial.get('mass', '0.1')
        inertial_pos = inertial.get('pos', '0 0 0')
        diag = inertial.get('diaginertia', '0.001 0.001 0.001')
        fullinertia = inertial.get('fullinertia')
        
        if fullinertia:
            # MJCF fullinertia order is M(1,1) M(2,2) M(3,3) M(1,2) M(1,3) M(2,3),
            # i.e. ixx iyy izz ixy ixz iyz — NOT the URDF attribute order.
            inertia_vals = [float(x) for x in fullinertia.split()]
            if len(inertia_vals) >= 6:
                ixx, iyy, izz, ixy, ixz, iyz = inertia_vals[:6]
            else:
                ixx = iyy = izz = 0.001
                ixy = ixz = iyz = 0
        else:
            # diaginertia format: ixx iyy izz
            diag_vals = [float(x) for x in diag.split()]
            if len(diag_vals) >= 3:
                ixx, iyy, izz = diag_vals[:3]
            else:
                ixx = iyy = izz = 0.001
            ixy = ixz = iyz = 0
        
        link_xml += f'    <inertial>\n'
        link_xml += f'      <origin xyz="{inertial_pos}" rpy="0 0 0"/>\n'
        link_xml += f'      <mass value="{mass}"/>\n'
        link_xml += f'      <inertia ixx="{ixx}" ixy="{ixy}" ixz="{ixz}" '
        link_xml += f'iyy="{iyy}" iyz="{iyz}" izz="{izz}"/>\n'
        link_xml += f'    </inertial>\n'
    
    # Add visual geometries
    visual_geoms = [g for g in body.findall('geom') if is_visual_geom(g)]
    
    if visual_geoms:
        for i, geom in enumerate(visual_geoms):
            mesh_name = geom.get('mesh')
            if mesh_name and mesh_name in meshes:
                geom_pos = geom.get('pos', '0 0 0')
                geom_quat_str = geom.get('quat')
                
                if geom_quat_str:
                    geom_quat = [float(x) for x in geom_quat_str.split()]
                    geom_rpy = quat_to_rpy(geom_quat)
                else:
                    geom_rpy = (0, 0, 0)
                
                material_name = geom.get('material')
                rgba = geom.get('rgba')
                
                link_xml += f'    <visual>\n'
                link_xml += f'      <origin xyz="{geom_pos}" rpy="{geom_rpy[0]} {geom_rpy[1]} {geom_rpy[2]}"/>\n'
                link_xml += f'      <geometry>\n'
                link_xml += f'        <mesh filename="{meshes[mesh_name]}"/>\n'
                link_xml += f'      </geometry>\n'
                
                # Add material
                if rgba:
                    rgba_vals = rgba
                elif material_name and material_name in materials:
                    rgba_vals = ' '.join(str(x) for x in materials[material_name])
                else:
                    rgba_vals = '0.6 0.6 0.6 1.0'
                
                link_xml += f'      <material name="{body_name}_material_{i}">\n'
                link_xml += f'        <color rgba="{rgba_vals}"/>\n'
                link_xml += f'      </material>\n'
                link_xml += f'    </visual>\n'
    else:
        # Add a default visual if no mesh geometry
        link_xml += f'    <visual>\n'
        link_xml += f'      <origin xyz="0 0 0" rpy="0 0 0"/>\n'
        link_xml += f'      <geometry>\n'
        link_xml += f'        <sphere radius="0.01"/>\n'
        link_xml += f'      </geometry>\n'
        link_xml += f'      <material name="{body_name}_material">\n'
        link_xml += f'        <color rgba="0.5 0.5 0.5 1"/>\n'
        link_xml += f'      </material>\n'
        link_xml += f'    </visual>\n'
    
    link_xml += f'  </link>\n'
    links.append(link_xml)
    
    # Create URDF joint
    joint_elem = body.find('joint')
    if parent_name:
        if joint_elem is not None:
            # Body has a joint - create appropriate URDF joint
            joint_name = joint_elem.get('name', f'{parent_name}_to_{body_name}')
            joint_type = joint_elem.get('type', 'hinge')  # MuJoCo default is hinge
            range_str = joint_elem.get('range')
            
            # Skip free joints - they should not be in URDF for ROS
            # Free joints in MJCF are typically used for the base of mobile robots
            if joint_type == 'free':
                skip_free_joint = True
            
            # Map MuJoCo joint type to URDF
            # For hinge joints: if no range specified, use continuous; otherwise revolute
            if joint_type == 'hinge' or joint_type is None:
                if range_str:
                    urdf_type = 'revolute'
                else:
                    urdf_type = 'continuous'
            elif joint_type == 'slide':
                urdf_type = 'prismatic'
            elif joint_type == 'free':
                # Skip creating joint for free type
                pass
            else:
                # Default to revolute if range exists, continuous otherwise
                urdf_type = 'revolute' if range_str else 'continuous'
            
            # Only create joint if not a free joint
            if joint_type != 'free':
                axis_str = joint_elem.get('axis', '0 0 1')
                
                joint_xml = f'  <joint name="{joint_name}" type="{urdf_type}">\n'
                joint_xml += f'    <origin xyz="{pos[0]} {pos[1]} {pos[2]}" '
                joint_xml += f'rpy="{rpy[0]} {rpy[1]} {rpy[2]}"/>\n'
                joint_xml += f'    <parent link="{parent_name}"/>\n'
                joint_xml += f'    <child link="{body_name}"/>\n'
                joint_xml += f'    <axis xyz="{axis_str}"/>\n'
                
                # Add limits only for revolute and prismatic joints
                if range_str and urdf_type in ['revolute', 'prismatic']:
                    range_vals = [float(x) for x in range_str.split()]
                    joint_xml += f'    <limit lower="{range_vals[0]}" upper="{range_vals[1]}" '
                    joint_xml += f'effort="100" velocity="1.0"/>\n'
                
                joint_xml += f'  </joint>\n'
                joints.append(joint_xml)
        else:
            # Body has no joint - create a fixed joint to parent
            joint_name = f'{parent_name}_to_{body_name}_fixed'
            joint_xml = f'  <joint name="{joint_name}" type="fixed">\n'
            joint_xml += f'    <origin xyz="{pos[0]} {pos[1]} {pos[2]}" '
            joint_xml += f'rpy="{rpy[0]} {rpy[1]} {rpy[2]}"/>\n'
            joint_xml += f'    <parent link="{parent_name}"/>\n'
            joint_xml += f'    <child link="{body_name}"/>\n'
            joint_xml += f'  </joint>\n'
            joints.append(joint_xml)
    
    # Recursively process child bodies
    for child_body in body.findall('body'):
        parse_body_recursive(child_body, body_name, meshes, materials, 
                           mjcf_dir, links, joints, processed_bodies, skip_free_joint)


def mjcf_to_urdf(mjcf_file: str, output_file: Optional[str] = None) -> str:
    """
    Convert MJCF file to URDF.
    
    Args:
        mjcf_file: Path to MJCF file
        output_file: Optional output URDF file path
        
    Returns:
        URDF content as string
    """
    mjcf_dir = os.path.dirname(os.path.abspath(mjcf_file))
    
    # Read and preprocess XML to handle special characters
    with open(mjcf_file, 'r', encoding='utf-8') as f:
        xml_content = f.read()
    
    # Replace unescaped & in attribute values
    import re
    # Fix model attribute if it contains & (like "HuskyA300 & Piper")
    xml_content = re.sub(r'model="([^"]*?)&([^"]*?)"', r'model="\1&amp;\2"', xml_content)
    
    # Parse MJCF from string
    root = ET.fromstring(xml_content)
    
    # Extract model name
    model_name = root.get('model', 'robot')
    # Remove special chars  from model name for URDF
    model_name = re.sub(r'[^\w\-]', '_', model_name)
    
    # Parse meshes and materials
    meshes = parse_mjcf_meshes(root, mjcf_dir)
    materials = parse_mjcf_materials(root)
    
    # Start building URDF
    urdf_lines = ['<?xml version="1.0"?>\n']
    urdf_lines.append(f'<robot name="{model_name}">\n')
    
    # Parse body structure
    links = []
    joints = []
    processed_bodies = set()
    
    worldbody = root.find('worldbody')
    if worldbody is not None:
        # Check if first body has a free joint - if so, don't create world link
        first_body = worldbody.find('body')
        has_free_joint = False
        if first_body is not None:
            joint_elem = first_body.find('joint')
            if joint_elem is not None and joint_elem.get('type') == 'free':
                has_free_joint = True
        
        # Find all top-level bodies
        for body in worldbody.findall('body'):
            # Create a world link as root only if bodies don't have free joints
            if not processed_bodies and not has_free_joint:
                world_link = '  <link name="world"/>\n'
                links.insert(0, world_link)
                processed_bodies.add('world')
                parent = 'world'
            elif not processed_bodies and has_free_joint:
                # Skip world link, body with free joint becomes root
                parent = None
            else:
                parent = 'world'
            
            parse_body_recursive(body, parent, meshes, materials, mjcf_dir, 
                               links, joints, processed_bodies, False)
    
    # Assemble URDF
    urdf_lines.extend(links)
    urdf_lines.extend(joints)
    urdf_lines.append('</robot>\n')
    
    urdf_content = ''.join(urdf_lines)
    
    # Write to file if specified
    if output_file:
        with open(output_file, 'w') as f:
            f.write(urdf_content)
        print(f"URDF written to: {output_file}")
    
    return urdf_content


def main():
    if len(sys.argv) < 2:
        print("Usage: python mjcf2urdf.py <mjcf_file> [output_urdf_file]")
        sys.exit(1)
    
    mjcf_file = sys.argv[1]
    output_file = sys.argv[2] if len(sys.argv) > 2 else None
    
    if not os.path.exists(mjcf_file):
        print(f"Error: MJCF file not found: {mjcf_file}")
        sys.exit(1)
    
    urdf_content = mjcf_to_urdf(mjcf_file, output_file)
    
    if not output_file:
        print(urdf_content)


if __name__ == '__main__':
    main()
