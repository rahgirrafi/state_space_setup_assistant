import numpy as np
import pytest

from state_space_setup_assistant.equilibrium import (
    _joint_index_maps, find_equilibrium)

from conftest import G, L, M, PENDULUM_URDF, PENDULUM_WIDE_URDF, TWO_LINK_URDF


def test_index_maps_use_pinocchio_indices():
    """The name -> idx_q/idx_v mapping must come from Pinocchio itself.

    Guard against the classic bug of indexing q by position in a Python
    joint-name list: check the maps against Pinocchio's own joint objects.
    """
    from urdf_state_space.state_space import _load_model
    model = _load_model(TWO_LINK_URDF)
    idx = _joint_index_maps(model)
    assert set(idx) == {'j1', 'j2'}
    for name, entry in idx.items():
        j = model.joints[model.getJointId(name)]
        assert entry['idx_q'] == j.idx_q
        assert entry['idx_v'] == j.idx_v
        assert entry['nq'] == j.nq and entry['nv'] == j.nv


def test_pendulum_hanging_equilibrium_from_any_seed():
    out = find_equilibrium(PENDULUM_URDF, actuated_joints=[],
                           q_seed={'hinge': 0.7})
    assert out['converged']
    assert abs(out['q_eq']['hinge']) < 1e-6
    assert out['free_joints'] == ['hinge']


def test_pendulum_upright_equilibrium_from_near_seed():
    out = find_equilibrium(PENDULUM_WIDE_URDF, actuated_joints=[],
                           q_seed={'hinge': 3.0})
    assert out['converged']
    assert abs(abs(out['q_eq']['hinge']) - np.pi) < 1e-6


def test_fully_actuated_returns_seed_and_gravity_torque():
    from urdf_state_space import build_state_space
    out = find_equilibrium(PENDULUM_URDF, actuated_joints=['hinge'],
                           q_seed={'hinge': 0.7})
    assert out['converged']
    assert out['residual_norm'] == 0.0
    assert out['q_eq']['hinge'] == pytest.approx(0.7)
    model = build_state_space(PENDULUM_URDF, q_eq=[0.7])
    assert out['u_eq']['hinge'] == pytest.approx(model.u_eq[0])


def test_two_link_underactuated_free_link_hangs():
    """With j1 held at 0.3, the free link l2 hangs vertical: j2 = -j1."""
    out = find_equilibrium(TWO_LINK_URDF, actuated_joints=['j1'],
                           q_seed={'j1': 0.3, 'j2': 0.1})
    assert out['converged']
    assert out['q_eq']['j1'] == pytest.approx(0.3)
    assert out['q_eq']['j2'] == pytest.approx(-0.3, abs=1e-6)
    # At the found point the linearization warning must not fire.
    import warnings
    from urdf_state_space import build_state_space
    with warnings.catch_warnings():
        warnings.simplefilter('error')
        build_state_space(TWO_LINK_URDF, q_eq=out['q_eq'],
                          actuated_joints=['j1'])


def test_unknown_actuated_joint_raises():
    with pytest.raises(ValueError, match='Unknown actuated joints'):
        find_equilibrium(PENDULUM_URDF, actuated_joints=['nope'])


def test_unknown_seed_joint_raises():
    with pytest.raises(ValueError, match='Unknown joint'):
        find_equilibrium(PENDULUM_URDF, actuated_joints=['hinge'],
                         q_seed={'nope': 1.0})
