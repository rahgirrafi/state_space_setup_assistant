import numpy as np
import pytest

from state_space_setup_assistant.yamlgen import (
    design_yaml_dict, dump_yaml, model_yaml_dict)

from conftest import TWO_LINK_URDF


def test_generated_yaml_reproduces_direct_build(tmp_path, two_link_file):
    """The dict the wizard writes must drive build_from_yaml to the same
    matrices as calling build_state_space directly."""
    from urdf_state_space import build_from_yaml, build_state_space

    cfg = model_yaml_dict(
        urdf_source=two_link_file,
        joints={
            'j1': {'actuated': True, 'damping': 0.2},
            'j2': {'q_eq': 0.4, 'damping': 0.05},
        },
        velocities=True,
    )
    path = dump_yaml(cfg, str(tmp_path / 'model.yaml'))
    model, export = build_from_yaml(path)

    direct = build_state_space(
        TWO_LINK_URDF, q_eq={'j2': 0.4}, actuated_joints=['j1'],
        joint_damping={'j1': 0.2, 'j2': 0.05}, velocity_outputs=True)
    np.testing.assert_allclose(model.A, direct.A)
    np.testing.assert_allclose(model.B, direct.B)
    np.testing.assert_allclose(model.C, direct.C)
    assert model.actuated_joint_names == ['j1']
    assert export.npz is None


def test_zero_defaults_are_dropped(two_link_file):
    cfg = model_yaml_dict(
        urdf_source=two_link_file,
        joints={
            'j1': {'actuated': True, 'damping': 0.0, 'q_eq': 0.0},
            'j2': {'damping': None, 'q_eq': None},
        })
    assert cfg['joints'] == {'j1': {'actuated': True}}
    assert 'outputs' not in cfg and 'export' not in cfg


def test_no_actuated_raises(two_link_file):
    with pytest.raises(ValueError, match='actuated'):
        model_yaml_dict(urdf_source=two_link_file,
                        joints={'j1': {'damping': 0.1}})


def test_design_yaml_dict():
    cfg = design_yaml_dict('lqr', {'Q': [100, 1, 1, 1], 'R': 0.1})
    assert cfg == {'controller': 'lqr',
                   'params': {'Q': [100, 1, 1, 1], 'R': 0.1}}
    assert design_yaml_dict('lqr') == {'controller': 'lqr'}
