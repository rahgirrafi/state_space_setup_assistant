"""Shared fixtures: inline URDFs (same pattern as urdf_state_space tests)
and a Flask test client with a fresh session per test."""

import pytest

M, L, G = 1.5, 0.8, 9.81

PENDULUM_URDF = f"""
<robot name="pendulum">
  <link name="base"/>
  <link name="rod">
    <inertial>
      <origin xyz="0 0 -{L}"/>
      <mass value="{M}"/>
      <inertia ixx="1e-9" iyy="1e-9" izz="1e-9" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <joint name="hinge" type="revolute">
    <parent link="base"/>
    <child link="rod"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="10"/>
  </joint>
</robot>
"""

# Wide limits so the upright equilibrium (theta = pi) is inside the bounds.
PENDULUM_WIDE_URDF = PENDULUM_URDF.replace(
    'lower="-3.14" upper="3.14"', 'lower="-6.28" upper="6.28"')

TWO_LINK_URDF = """
<robot name="two_link">
  <link name="base"/>
  <link name="l1">
    <inertial>
      <origin xyz="0 0 -0.5"/>
      <mass value="1.0"/>
      <inertia ixx="1e-9" iyy="1e-9" izz="1e-9" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <link name="l2">
    <inertial>
      <origin xyz="0 0 -0.5"/>
      <mass value="1.0"/>
      <inertia ixx="1e-9" iyy="1e-9" izz="1e-9" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="l1"/><axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="10"/>
  </joint>
  <joint name="j2" type="revolute">
    <parent link="l1"/><child link="l2"/><axis xyz="0 1 0"/>
    <origin xyz="0 0 -1"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="10"/>
  </joint>
</robot>
"""


@pytest.fixture
def pendulum_file(tmp_path):
    path = tmp_path / 'pendulum.urdf'
    path.write_text(PENDULUM_URDF)
    return str(path)


@pytest.fixture
def two_link_file(tmp_path):
    path = tmp_path / 'two_link.urdf'
    path.write_text(TWO_LINK_URDF)
    return str(path)


@pytest.fixture
def client():
    from state_space_setup_assistant.app import create_app
    from state_space_setup_assistant.session import WizardSession
    app = create_app(WizardSession())
    app.config['TESTING'] = True
    with app.test_client() as c:
        yield c
