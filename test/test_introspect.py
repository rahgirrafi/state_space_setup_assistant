import pytest

from state_space_setup_assistant.introspect import parse_joints, parse_robot

from conftest import TWO_LINK_URDF

MIMIC_URDF = """
<robot name="m">
  <link name="a"/><link name="b"/><link name="c"/>
  <joint name="j1" type="revolute">
    <parent link="a"/><child link="b"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="10" velocity="1"/>
  </joint>
  <joint name="j2" type="continuous">
    <parent link="b"/><child link="c"/><axis xyz="0 0 1"/>
    <mimic joint="j1" multiplier="2"/>
  </joint>
</robot>
"""


def test_two_link_joints():
    robot = parse_robot(TWO_LINK_URDF)
    assert robot.name == 'two_link'
    assert [j.name for j in robot.joints] == ['j1', 'j2']
    j1 = robot.joints[0]
    assert j1.type == 'revolute' and j1.movable
    assert j1.lower == -3.14 and j1.upper == 3.14
    assert j1.effort == 100 and j1.velocity == 10
    assert j1.axis == (0.0, 1.0, 0.0)
    assert j1.parent == 'base' and j1.child == 'l1'


def test_fixed_joints_not_movable():
    urdf = TWO_LINK_URDF.replace('name="j2" type="revolute"',
                                 'name="j2" type="fixed"')
    joints = parse_joints(urdf)
    assert [j.movable for j in joints] == [True, False]


def test_mimic_and_continuous_flags():
    joints = parse_joints(MIMIC_URDF)
    j2 = joints[1]
    assert j2.mimic == 'j1'
    assert j2.type == 'continuous'
    assert not j2.movable          # mimic joints are not independent DoFs
    assert j2.lower is None and j2.upper is None


def test_malformed_xml_raises():
    with pytest.raises(ValueError, match='not well-formed'):
        parse_robot('<robot name="x"><link')


def test_non_robot_root_raises():
    with pytest.raises(ValueError, match='robot'):
        parse_robot('<launch/>')
