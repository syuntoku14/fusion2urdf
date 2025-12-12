# -*- coding: utf-8 -*-
"""
Created on Sun May 12 20:46:26 2019

@author: syuntoku
"""

import adsk, os
from xml.etree.ElementTree import Element, SubElement
from . import Link, Joint, launch_templates
from ..utils import utils


def write_link_urdf(
    joints_dict,
    repo,
    links_xyz_dict,
    links_rpy_dict,
    file_name,
    inertial_dict,
    link_colors_dict,
    robot_name,
):
    """
    Write links information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: vacant dict
        xyz information of the each link
    file_name: str
        urdf full path
    inertial_dict:
        information of the each inertial

    Note
    ----------
    In this function, links_xyz_dict is set for write_joint_tran_urdf.
    The origin of the coordinate of center_of_mass is the coordinate of the link
    """
    with open(file_name, mode="a") as f:
        # for base_link
        center_of_mass = inertial_dict["base_link"]["center_of_mass"]
        # calculate the dieference between the
        link = Link.Link(
            name="base_link",
            xyz=[0, 0, 0],
            rpy=[0, 0, 0],
            center_of_mass=center_of_mass,
            repo=repo,
            mass=inertial_dict["base_link"]["mass"],
            inertia_tensor=inertial_dict["base_link"]["inertia"],
            material_name=robot_name + "_silver",
        )
        links_xyz_dict[link.name] = link.xyz
        link.make_link_xml()
        f.write(link.link_xml)
        f.write("\n")

        # others
        for joint in joints_dict:
            name = joints_dict[joint]["child"]
            parent_name = joints_dict[joint]["parent"]
            # Ensure every parent link has an entry so later lookups (e.g. transmissions) don't fail
            if parent_name not in links_xyz_dict:
                links_xyz_dict[parent_name] = [0, 0, 0]
            # calculate the offset from the joint until origin of this link

            center_of_mass = [
                i - j
                for i, j in zip(
                    inertial_dict[name]["center_of_mass"], joints_dict[joint]["xyz"]
                )
            ]
            link = Link.Link(
                name=name,
                xyz=[0, 0, 0],
                rpy=[
                    0,
                    0,
                    0,
                ],  # xyz=joints_dict[joint]['xyz_child'] if 'xyz_child' in joints_dict[joint] else [0,0,0], rpy=joints_dict[joint]['rpy_child'] if 'rpy_child' in joints_dict[joint] else [0,0,0], \
                center_of_mass=center_of_mass,
                repo=repo,
                mass=inertial_dict[name]["mass"],
                inertia_tensor=inertial_dict[name]["inertia"],
                material_name=robot_name
                + "_"
                + (link_colors_dict[name] if name in link_colors_dict else "silver"),
            )
            links_xyz_dict[link.name] = (
                link.xyz
            )  # joints_dict[joint]['xyz'] # do not use the inverted distance from Link
            link.make_link_xml()
            f.write(link.link_xml)
            f.write("\n")


def write_joint_urdf(joints_dict, repo, links_xyz_dict, links_rpy_dict, file_name):
    """
    Write joints and transmission information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: dict
        xyz information of the each link
    file_name: str
        urdf full path
    """

    with open(file_name, mode="a") as f:
        for j in joints_dict:
            parent = joints_dict[j]["parent"]
            child = joints_dict[j]["child"]
            joint_type = joints_dict[j]["type"]
            upper_limit = joints_dict[j]["upper_limit"]
            lower_limit = joints_dict[j]["lower_limit"]
            try:
                xyz = joints_dict[j]["xyz"]  # [round(p-c, 6) for p, c in \
                #    zip(links_xyz_dict[parent], links_xyz_dict[child])]  # xyz = child - parent
                rpy = joints_dict[j]["rpy"]
            except KeyError as ke:
                app = adsk.core.Application.get()
                ui = app.userInterface
                ui.messageBox(
                    "There seems to be an error with the connection between\n\n%s\nand\n%s\n\nCheck \
whether the connections\nparent=component2=%s\nchild=component1=%s\nare correct or if you need \
to swap component1<=>component2"
                    % (parent, child, parent, child),
                    "Error!",
                )
                quit()

            joint = Joint.Joint(
                name=j,
                joint_type=joint_type,
                xyz=xyz,
                rpy=rpy,
                axis=joints_dict[j]["axis"],
                parent=parent,
                child=child,
                upper_limit=upper_limit,
                lower_limit=lower_limit,
            )
            joint.make_joint_xml()
            joint.make_transmission_xml()
            f.write(joint.joint_xml)
            f.write("\n")


def write_gazebo_endtag(file_name):
    """
    Write about gazebo_plugin and the </robot> tag at the end of the urdf


    Parameters
    ----------
    file_name: str
        urdf full path
    """
    with open(file_name, mode="a") as f:
        f.write("</xacro:macro>\n")
        f.write("</robot>\n")


def write_urdf(
    joints_dict,
    links_xyz_dict,
    links_rpy_dict,
    inertial_dict,
    package_name,
    robot_name,
    save_dir,
    link_colors_dict,
):
    try:
        os.mkdir(save_dir + "/urdf")
    except:
        pass

    file_name = (
        save_dir + "/urdf/" + robot_name + "_macro.urdf.xacro"
    )  # the name of urdf file
    repo = package_name + "/meshes/"  # the repository of binary stl files
    with open(file_name, mode="w") as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write(
            '<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro">\n'.format(
                robot_name
            )
        )
        f.write("\n")
        f.write(
            '<xacro:macro name="{}" params="prefix load_meta:=true">\n'.format(
                robot_name
            )
        )
        f.write("\n")
        f.write('<xacro:if value="${load_meta}">')
        f.write("\n")
        f.write(
            '  <xacro:include filename="$(find {})/urdf/materials.xacro" />'.format(
                package_name
            )
        )
        f.write("\n")
        f.write(
            '  <xacro:include filename="$(find {})/urdf/{}.trans" />'.format(
                package_name, robot_name
            )
        )
        f.write("\n")
        f.write(
            '  <xacro:include filename="$(find {})/urdf/{}.gazebo" />'.format(
                package_name, robot_name
            )
        )
        f.write("\n")
        f.write("</xacro:if>")
        f.write("\n\n")

    write_link_urdf(
        joints_dict,
        repo,
        links_xyz_dict,
        links_rpy_dict,
        file_name,
        inertial_dict,
        link_colors_dict,
        robot_name,
    )
    write_joint_urdf(joints_dict, repo, links_xyz_dict, links_rpy_dict, file_name)
    write_gazebo_endtag(file_name)


def write_materials_xacro(
    joints_dict,
    links_xyz_dict,
    links_rpy_dict,
    inertial_dict,
    package_name,
    robot_name,
    save_dir,
    colors_dict,
):
    try:
        os.mkdir(save_dir + "/urdf")
    except:
        pass

    file_name = save_dir + "/urdf/materials.xacro"  # the name of urdf file
    with open(file_name, mode="w") as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write(
            '<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(
                robot_name
            )
        )
        f.write("\n")
        f.write('<material name="{}_silver">\n'.format(robot_name))
        f.write('  <color rgba="0.700 0.700 0.700 1.000"/>\n')
        f.write("</material>\n")
        f.write("\n")
        for color in colors_dict:
            f.write('<material name="{}_{}">\n'.format(robot_name, color))
            f.write('  <color rgba="{}"/>\n'.format(colors_dict[color]))
            f.write("</material>\n")
            f.write("\n")
        f.write("</robot>\n")


def write_transmissions_xacro(
    joints_dict,
    links_xyz_dict,
    links_rpy_dict,
    inertial_dict,
    package_name,
    robot_name,
    save_dir,
):
    """
    Write joints and transmission information into urdf "repo/file_name"


    Parameters
    ----------
    joints_dict: dict
        information of the each joint
    repo: str
        the name of the repository to save the xml file
    links_xyz_dict: dict
        xyz information of the each link
    file_name: str
        urdf full path
    """

    file_name = save_dir + "/urdf/{}.trans".format(robot_name)  # the name of urdf file
    with open(file_name, mode="w") as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write(
            '<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(
                robot_name
            )
        )
        f.write("\n")

        for j in joints_dict:
            parent = joints_dict[j]["parent"]
            child = joints_dict[j]["child"]
            joint_type = joints_dict[j]["type"]
            upper_limit = joints_dict[j]["upper_limit"]
            lower_limit = joints_dict[j]["lower_limit"]
            try:
                xyz = [
                    round(p - c, 6)
                    for p, c in zip(
                        links_xyz_dict.get(parent, [0, 0, 0]),
                        links_xyz_dict.get(child, [0, 0, 0]),
                    )
                ]  # xyz = parent - child
            except KeyError as ke:
                app = adsk.core.Application.get()
                ui = app.userInterface
                ui.messageBox(
                    "There seems to be an error with the connection between\n\n%s\nand\n%s\n\nCheck \
whether the connections\nparent=component2=%s\nchild=component1=%s\nare correct or if you need \
to swap component1<=>component2"
                    % (parent, child, parent, child),
                    "Error!",
                )
                quit()

            joint = Joint.Joint(
                name=j,
                joint_type=joint_type,
                xyz=xyz,
                rpy=[0, 0, 0],
                axis=joints_dict[j]["axis"],
                parent=parent,
                child=child,
                upper_limit=upper_limit,
                lower_limit=lower_limit,
            )
            if joint_type != "fixed":
                joint.make_transmission_xml()
                f.write(joint.tran_xml)
                f.write("\n")

        f.write("</robot>\n")


def write_gazebo_xacro(
    joints_dict,
    links_xyz_dict,
    links_rpy_dict,
    inertial_dict,
    package_name,
    robot_name,
    save_dir,
):
    try:
        os.mkdir(save_dir + "/urdf")
    except:
        pass

    file_name = save_dir + "/urdf/" + robot_name + ".gazebo"  # the name of urdf file
    repo = robot_name + "/meshes/"  # the repository of binary stl files
    # repo = package_name + '/' + robot_name + '/bin_stl/'  # the repository of binary stl files
    with open(file_name, mode="w") as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write(
            '<robot name="{}" xmlns:xacro="http://www.ros.org/wiki/xacro" >\n'.format(
                robot_name
            )
        )
        f.write("\n")
        f.write('<xacro:property name="body_color" value="Gazebo/Silver" />\n')
        f.write("\n")

        gazebo = Element("gazebo")
        plugin = SubElement(gazebo, "plugin")
        plugin.attrib = {"name": "control", "filename": "libgazebo_ros_control.so"}
        gazebo_xml = "\n".join(utils.prettify(gazebo).split("\n")[1:])
        f.write(gazebo_xml)

        # for base_link
        f.write('<gazebo reference="base_link">\n')
        f.write("  <material>${body_color}</material>\n")
        f.write("  <mu1>0.2</mu1>\n")
        f.write("  <mu2>0.2</mu2>\n")
        f.write("  <self_collide>true</self_collide>\n")
        f.write("  <gravity>true</gravity>\n")
        f.write("</gazebo>\n")
        f.write("\n")

        # others
        for joint in joints_dict:
            name = joints_dict[joint]["child"]
            f.write('<gazebo reference="{}">\n'.format(name))
            f.write("  <material>${body_color}</material>\n")
            f.write("  <mu1>0.2</mu1>\n")
            f.write("  <mu2>0.2</mu2>\n")
            f.write("  <self_collide>true</self_collide>\n")
            f.write("</gazebo>\n")
            f.write("\n")

        f.write("</robot>\n")


def write_display_launch(package_name, robot_name, save_dir):
    """
    write display launch file "save_dir/launch/display.launch"


    Parameter
    ---------
    robot_name: str
    name of the robot
    save_dir: str
    path of the repository to save
    """
    try:
        os.mkdir(save_dir + "/launch")
    except:
        pass

    file_text = launch_templates.get_display_launch_text(package_name, robot_name)

    file_name = os.path.join(save_dir, "launch", "display.launch.py")
    with open(file_name, mode="w") as f:
        f.write(file_text)


def write_state_publisher_launch(package_name, robot_name, save_dir):
    """
    write state_publisher launch file "save_dir/launch/state_publisher.launch"


    Parameter
    ---------
    robot_name: str
        name of the robot
    save_dir: str
        path of the repository to save
    """

    try:
        os.mkdir(save_dir + "/launch")
    except:
        pass

    file_text = launch_templates.get_state_publisher_launch_text(
        package_name, robot_name
    )

    file_name = os.path.join(save_dir, "launch", "state_publisher.launch.py")
    with open(file_name, mode="w") as f:
        f.write(file_text)


def write_rviz_launch(package_name, robot_name, save_dir):
    """
    write rviz launch file "save_dir/launch/rviz.launch"


    Parameter
    ---------
    robot_name: str
        name of the robot
    save_dir: str
        path of the repository to save
    """

    try:
        os.mkdir(save_dir + "/launch")
    except:
        pass

    file_text = launch_templates.get_rviz_launch_text(package_name, robot_name)

    file_name = os.path.join(save_dir, "launch", "rviz.launch.py")
    with open(file_name, mode="w") as f:
        f.write(file_text)
