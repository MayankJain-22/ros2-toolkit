import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET


URDF_XACRO = os.path.abspath(
    os.path.join(os.path.dirname(__file__), '..', 'urdf', 'tkbot.urdf.xacro')
)

VIRTUAL_LINKS = {'base_footprint', 'camera_optical_frame'}

EXPECTED_LINKS = {
    'base_footprint',
    'base_link',
    'left_wheel_link',
    'right_wheel_link',
    'caster_link',
    'lidar_link',
    'imu_link',
    'camera_link',
    'camera_optical_frame',
}


def _expand_xacro():
    result = subprocess.run(
        ['xacro', URDF_XACRO],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, f'xacro failed:\n{result.stderr}'
    assert result.stdout.strip(), 'xacro produced empty output'
    return result.stdout


def test_xacro_and_check_urdf():
    urdf_xml = _expand_xacro()
    with tempfile.NamedTemporaryFile(mode='w', suffix='.urdf', delete=False) as tmp:
        tmp.write(urdf_xml)
        tmp_path = tmp.name

    try:
        result = subprocess.run(
            ['check_urdf', tmp_path],
            capture_output=True,
            text=True,
            check=False,
        )
        assert result.returncode == 0, f'check_urdf failed:\n{result.stdout}\n{result.stderr}'
        assert 'root Link: base_footprint' in result.stdout
    finally:
        os.remove(tmp_path)


def test_links_joints_and_inertials():
    root = ET.fromstring(_expand_xacro())
    assert root.attrib.get('name') == 'tkbot'

    links = {link.attrib['name']: link for link in root.findall('link')}
    assert EXPECTED_LINKS.issubset(links.keys()), (
        f'Missing links: {EXPECTED_LINKS - set(links.keys())}'
    )

    for name, link in links.items():
        if name in VIRTUAL_LINKS:
            continue
        assert link.find('visual') is not None, f'{name} missing <visual>'
        assert link.find('collision') is not None, f'{name} missing <collision>'
        inertial = link.find('inertial')
        assert inertial is not None, f'{name} missing <inertial>'

        mass = float(inertial.find('mass').attrib['value'])
        assert mass > 0.0, f'{name} must have positive mass'

        inertia = inertial.find('inertia')
        for axis in ('ixx', 'iyy', 'izz'):
            assert float(inertia.attrib[axis]) > 0.0, f'{name} {axis} must be > 0'

    joints = {joint.attrib['name']: joint for joint in root.findall('joint')}
    for wheel_joint in ('left_wheel_joint', 'right_wheel_joint'):
        assert wheel_joint in joints, f'Missing {wheel_joint}'
        assert joints[wheel_joint].attrib['type'] == 'continuous'
        axis = joints[wheel_joint].find('axis').attrib['xyz'].split()
        assert [float(v) for v in axis] == [0.0, 1.0, 0.0]


def test_ros2_control_block():
    root = ET.fromstring(_expand_xacro())
    rc = root.find('ros2_control')
    assert rc is not None, 'Missing <ros2_control> block'
    joint_names = {j.attrib['name'] for j in rc.findall('joint')}
    assert {'left_wheel_joint', 'right_wheel_joint'}.issubset(joint_names)
