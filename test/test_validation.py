from state_space_setup_assistant.validation import validate_urdf

from conftest import PENDULUM_URDF, TWO_LINK_URDF


def codes(findings, level=None):
    return [f['code'] for f in findings
            if level is None or f['level'] == level]


def test_clean_urdf_has_no_errors():
    findings = validate_urdf(TWO_LINK_URDF)
    assert not codes(findings, 'error')
    assert 'summary' in codes(findings, 'ok')
    assert 'pinocchio_build' in codes(findings, 'ok')


def test_negative_mass():
    bad = PENDULUM_URDF.replace('value="1.5"', 'value="-1.5"')
    findings = validate_urdf(bad)
    assert 'negative_mass' in codes(findings, 'error')


def test_inertia_not_positive_definite():
    bad = PENDULUM_URDF.replace('ixx="1e-9"', 'ixx="-1e-3"')
    findings = validate_urdf(bad)
    assert 'inertia_not_pd' in codes(findings, 'error')


def test_inertia_triangle_inequality():
    bad = PENDULUM_URDF.replace(
        'ixx="1e-9" iyy="1e-9" izz="1e-9"',
        'ixx="1.0" iyy="0.1" izz="0.1"')   # 0.1 + 0.1 < 1.0
    findings = validate_urdf(bad)
    assert 'inertia_triangle' in codes(findings, 'error')


def test_disconnected_link():
    bad = TWO_LINK_URDF.replace('</robot>', '<link name="orphan"/></robot>')
    findings = validate_urdf(bad)
    assert 'disconnected_links' in codes(findings, 'error')


def test_missing_limits_warns():
    bad = TWO_LINK_URDF.replace(
        '<limit lower="-3.14" upper="3.14" effort="100" velocity="10"/>',
        '', 1)
    findings = validate_urdf(bad)
    assert 'missing_limits' in codes(findings, 'warn')


def test_mimic_warns():
    bad = TWO_LINK_URDF.replace(
        '<origin xyz="0 0 -1"/>',
        '<origin xyz="0 0 -1"/><mimic joint="j1"/>')
    findings = validate_urdf(bad)
    assert 'mimic_joint' in codes(findings, 'warn')


def test_continuous_warns():
    bad = TWO_LINK_URDF.replace('name="j2" type="revolute"',
                                'name="j2" type="continuous"')
    findings = validate_urdf(bad)
    assert 'continuous_joint' in codes(findings, 'warn')


def test_zero_mass_inertial_warns():
    bad = PENDULUM_URDF.replace('value="1.5"', 'value="0"')
    findings = validate_urdf(bad)
    assert 'zero_mass' in codes(findings, 'warn')
