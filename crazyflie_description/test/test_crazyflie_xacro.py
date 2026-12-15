"""Check the Crazyflie model generated from urdf/crazyflie.urdf.xacro."""

import os
import xml.etree.ElementTree as ET

import pytest
import xacro

PACKAGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
XACRO_FILE = os.path.join(PACKAGE_DIR, 'urdf', 'crazyflie.urdf.xacro')
PACKAGE_URI = 'package://crazyflie_description/'

PROPELLERS = {
    # Number: (x, y, mesh), clockwise from the front right one.
    1: (0.031, -0.031, 'ccw_prop'),
    2: (-0.031, -0.031, 'cw_prop'),
    3: (-0.031, 0.031, 'ccw_prop'),
    4: (0.031, 0.031, 'cw_prop'),
}


def generate(**mappings):
    """Run xacro and return the parsed URDF."""
    document = xacro.process_file(XACRO_FILE, mappings=mappings)
    return ET.fromstring(document.toxml())


def floats(text):
    return [float(value) for value in text.split()]


@pytest.fixture(scope='module')
def robot():
    return generate()


def test_links_and_joints(robot):
    links = {link.get('name') for link in robot.findall('link')}
    joints = {joint.get('name'): joint for joint in robot.findall('joint')}

    assert links == {'base_footprint', 'base_link',
                     'm1_prop', 'm2_prop', 'm3_prop', 'm4_prop'}

    assert joints['base_to_body'].get('type') == 'fixed'
    assert joints['base_to_body'].find('parent').get('link') == 'base_footprint'
    assert joints['base_to_body'].find('child').get('link') == 'base_link'

    for number, (x, y, _) in PROPELLERS.items():
        joint = joints['body_to_m%d_prop' % number]

        assert joint.get('type') == 'continuous'
        assert joint.find('parent').get('link') == 'base_link'
        assert joint.find('child').get('link') == 'm%d_prop' % number
        assert floats(joint.find('axis').get('xyz')) == [0.0, 0.0, 1.0]
        assert floats(joint.find('origin').get('xyz')) == pytest.approx([x, y, 0.021])


def test_total_mass(robot):
    masses = [float(mass.get('value')) for mass in robot.iter('mass')]

    # Body and four propellers.
    assert len(masses) == 5
    assert sum(masses) == pytest.approx(0.025 + 4 * 0.0008)


def test_inertias_are_physically_valid(robot):
    for link in robot.findall('link'):
        inertia = link.find('inertial/inertia')
        if inertia is None:
            assert link.get('name') == 'base_footprint'
            continue

        ixx, iyy, izz, ixy, ixz, iyz = (
            float(inertia.get(key)) for key in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'))

        # Positive definite, by Sylvester's criterion.
        assert ixx > 0.0
        assert ixx * iyy - ixy ** 2 > 0.0
        determinant = (ixx * (iyy * izz - iyz ** 2) - ixy * (ixy * izz - iyz * ixz)
                       + ixz * (ixy * iyz - iyy * ixz))
        assert determinant > 0.0

        # Triangle inequality on the diagonal, required by simulators like MuJoCo.
        assert ixx + iyy >= izz
        assert iyy + izz >= ixx
        assert izz + ixx >= iyy


def test_propeller_meshes(robot):
    for number, (_, _, mesh) in PROPELLERS.items():
        link = robot.find("link[@name='m%d_prop']" % number)

        assert link.find('visual/geometry/mesh').get('filename').endswith(mesh + '.dae')
        assert link.find('collision/geometry/mesh').get('filename').endswith(mesh + '.stl')


def test_meshes_exist(robot):
    filenames = [mesh.get('filename') for mesh in robot.iter('mesh')]

    assert filenames
    for filename in filenames:
        assert filename.startswith(PACKAGE_URI)
        assert os.path.isfile(os.path.join(PACKAGE_DIR, filename[len(PACKAGE_URI):])), filename


def test_prefix():
    robot = generate(prefix='cf231_')
    names = [element.get('name') for element in robot.findall('link') + robot.findall('joint')]
    references = [element.get('link') for element in robot.iter()
                  if element.tag in ('parent', 'child')]

    assert len(names) == 11
    assert all(name.startswith('cf231_') for name in names + references)
