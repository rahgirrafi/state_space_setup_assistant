import numpy as np
import pytest

from state_space_setup_assistant.benchmark import (
    run_benchmark, simulate_metrics)

from conftest import PENDULUM_URDF


@pytest.fixture
def plant():
    from state_space_control.base import Plant
    from urdf_state_space import build_state_space
    return Plant.from_model(build_state_space(PENDULUM_URDF))


def test_static_and_dynamic_forms_give_identical_metrics(plant):
    """User-flagged consistency check: the same closed loop expressed as a
    static gain and as an equivalent dynamic (D-only) controller must yield
    identical effort/settling numbers from the shared metric path."""
    from state_space_control.base import ControllerResult, Plant, make_controller

    # Full-state measurements so the D-only controller sees x directly.
    full_plant = Plant(A=plant.A, B=plant.B, C=np.eye(2),
                       D=np.zeros((2, 1)))
    result_k = make_controller('lqr', Q=10.0, R=0.1).design(full_plant)
    K = result_k.K

    d_only = Plant(A=np.zeros((0, 0)), B=np.zeros((0, 2)),
                   C=np.zeros((1, 0)), D=-K)
    result_dyn = ControllerResult(name='static-as-dynamic', plant=full_plant,
                                  controller=d_only)

    t = np.linspace(0.0, 5.0, 400)
    m_static = simulate_metrics(result_k, t=t)
    m_dynamic = simulate_metrics(result_dyn, t=t)

    np.testing.assert_allclose(m_static['u'], m_dynamic['u'], atol=1e-10)
    np.testing.assert_allclose(m_static['y'], m_dynamic['y'], atol=1e-10)
    assert m_static['control_effort'] == pytest.approx(
        m_dynamic['control_effort'], rel=1e-9)
    assert m_static['settling_time'] == pytest.approx(
        m_dynamic['settling_time'])


def test_run_benchmark_lqr_and_pid(plant):
    out = run_benchmark(plant, [
        {'controller': 'lqr', 'params': {'Q': 10.0, 'R': 0.1}},
        {'controller': 'pid', 'params': {'Kp': 50, 'Ki': 10, 'Kd': 5}},
    ])
    table = {row['controller']: row for row in out['table']}
    assert set(table) == {'lqr', 'pid'}
    for row in table.values():
        assert 'error' not in row
        assert row['stable']
        assert np.isfinite(row['control_effort'])
        assert np.isfinite(row['settling_time'])
        assert np.isfinite(row['Ms'])
    # Shared time grid: every trace has the same length as t.
    n = len(out['traces']['t'])
    assert n > 0
    assert all(len(y) == n for y in out['traces']['y'].values())


def test_failed_synthesis_is_error_row_not_exception(plant):
    out = run_benchmark(plant, [
        {'controller': 'lqr', 'params': {'Q': [1, 2, 3], 'R': 0.1}},  # bad dim
        {'controller': 'nope', 'params': {}},
    ])
    assert all('error' in row for row in out['table'])
    assert len(out['table']) == 2


def test_design_controller_timeout_aborts(plant):
    """A synthesis that never returns (slycot gamma iteration on
    imaginary-axis poles) must be killed, not hang the server."""
    import time
    from state_space_control.base import ControllerDesign, register
    from state_space_setup_assistant.benchmark import design_controller

    @register('_sleepy_test')
    class Sleepy(ControllerDesign):
        def design(self, p):
            time.sleep(30)

    with pytest.raises(RuntimeError, match='did not finish'):
        design_controller(plant, '_sleepy_test', {}, timeout=0.5)


def test_design_controller_propagates_value_error(plant):
    from state_space_setup_assistant.benchmark import design_controller
    with pytest.raises(ValueError, match='Q'):
        design_controller(plant, 'lqr', {'Q': [1, 2, 3], 'R': 0.1})


def test_margins_present_for_siso(plant):
    from state_space_control.base import make_controller
    result = make_controller('lqr', Q=10.0, R=0.1).design(plant)
    from state_space_setup_assistant.benchmark import robustness_metrics
    rob = robustness_metrics(result)
    # Kalman inequality: LQR full-state feedback has |S(jw)| <= 1.
    assert np.isfinite(rob['Ms'])
    assert 0.5 < rob['Ms'] <= 1.0 + 1e-6
