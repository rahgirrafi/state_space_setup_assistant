import numpy as np
import pytest

from state_space_setup_assistant.ros2_control_export import ros2_control_yaml_dict


def _two_link_model():
    from urdf_state_space import build_state_space
    from conftest import TWO_LINK_URDF
    return build_state_space(
        TWO_LINK_URDF, actuated_joints=['j1', 'j2'],
        joint_damping={'j1': 0.1, 'j2': 0.1})


def test_static_gain_design_has_K_not_ctrl(two_link_file):
    from state_space_control import Plant, make_controller
    model = _two_link_model()
    plant = Plant.from_model(model)
    result = make_controller('lqr', Q=[10.0, 10.0, 1.0, 1.0], R=0.1).design(plant)

    cfg = ros2_control_yaml_dict(model, result)

    assert cfg['schema_version'] == 1
    assert cfg['controller_type'] == 'lqr'
    assert cfg['joint_names'] == ['j1', 'j2']
    assert cfg['actuated_joint_names'] == ['j1', 'j2']
    assert cfg['q_eq'] == pytest.approx(model.q_eq.tolist())
    assert cfg['u_eq'] == pytest.approx(model.u_eq.tolist())
    assert cfg['output_names'] == model.output_names
    assert 'K' in cfg and 'ctrl_A' not in cfg
    np.testing.assert_allclose(cfg['K'], result.K)
    # shape: n_actuated x 2*n_joints
    assert len(cfg['K']) == len(cfg['actuated_joint_names'])
    assert len(cfg['K'][0]) == 2 * len(cfg['joint_names'])


def test_dynamic_compensator_design_has_ctrl_not_K(two_link_file):
    from state_space_control import Plant, make_controller
    model = _two_link_model()
    plant = Plant.from_model(model)
    result = make_controller(
        'lqg', Q=[10.0, 10.0, 1.0, 1.0], R=0.1,
        W=1e-3, V=1e-3).design(plant)

    cfg = ros2_control_yaml_dict(model, result)

    assert cfg['controller_type'] == 'lqg'
    assert 'K' not in cfg
    for key in ('ctrl_A', 'ctrl_B', 'ctrl_C', 'ctrl_D'):
        assert key in cfg
    np.testing.assert_allclose(cfg['ctrl_A'], result.controller.A)
    np.testing.assert_allclose(cfg['ctrl_D'], result.controller.D)
    # ctrl_B input width matches the number of measured outputs
    assert len(cfg['ctrl_B'][0]) == len(cfg['output_names'])
    # ctrl_C output height matches the number of actuated joints
    assert len(cfg['ctrl_C']) == len(cfg['actuated_joint_names'])


def test_raises_if_result_has_neither_K_nor_controller():
    from state_space_control.base import ControllerResult, Plant
    model = _two_link_model()
    plant = Plant.from_model(model)
    bad = ControllerResult(name='empty', plant=plant)
    with pytest.raises(ValueError, match='neither'):
        ros2_control_yaml_dict(model, bad)


def test_yaml_roundtrips_with_dump_yaml(tmp_path):
    from state_space_control import Plant, make_controller
    from state_space_setup_assistant.yamlgen import dump_yaml
    import yaml

    model = _two_link_model()
    plant = Plant.from_model(model)
    result = make_controller('lqr', Q=1.0, R=1.0).design(plant)
    cfg = ros2_control_yaml_dict(model, result)

    path = dump_yaml(cfg, str(tmp_path / 'lqr_ros2_control.yaml'))
    with open(path) as f:
        loaded = yaml.safe_load(f)
    assert loaded == cfg
