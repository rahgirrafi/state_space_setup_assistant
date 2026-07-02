"""Full pipeline through the Flask test client."""

import numpy as np
import pytest

from conftest import PENDULUM_URDF, TWO_LINK_URDF


def load(client, path):
    r = client.post('/api/robot/load', json={'source': path})
    assert r.status_code == 200, r.get_json()
    return r.get_json()


def linearize(client, body):
    r = client.post('/api/model/linearize', json=body)
    assert r.status_code == 200, r.get_json()
    return r.get_json()


def test_load_reports_joints_and_validation(client, two_link_file):
    data = load(client, two_link_file)
    assert data['robot_name'] == 'two_link'
    assert [j['name'] for j in data['joints']] == ['j1', 'j2']
    assert not data['blocked']
    assert any(f['code'] == 'summary' for f in data['validation'])


def test_load_missing_file_404(client):
    r = client.post('/api/robot/load', json={'source': '/nope/robot.urdf'})
    assert r.status_code == 404
    assert 'error' in r.get_json()


def test_urdf_route_serves_processed_xml(client, two_link_file):
    load(client, two_link_file)
    r = client.get('/api/robot/urdf')
    assert r.status_code == 200
    assert r.mimetype == 'text/xml'
    assert b'<robot' in r.data


def test_equilibrium_endpoint(client, two_link_file):
    load(client, two_link_file)
    r = client.post('/api/model/equilibrium', json={
        'actuated': ['j1'], 'q_seed': {'j1': 0.3, 'j2': 0.1}})
    assert r.status_code == 200
    out = r.get_json()
    assert out['converged']
    assert out['q_eq']['j2'] == pytest.approx(-0.3, abs=1e-6)


def test_linearize_matches_direct_build(client, two_link_file):
    from urdf_state_space import build_state_space
    load(client, two_link_file)
    data = linearize(client, {
        'joints': {'j1': {'actuated': True, 'damping': 0.2},
                   'j2': {'q_eq': 0.4, 'damping': 0.05}},
        'outputs': {'velocities': True},
    })
    direct = build_state_space(
        TWO_LINK_URDF, q_eq={'j2': 0.4}, actuated_joints=['j1'],
        joint_damping={'j1': 0.2, 'j2': 0.05}, velocity_outputs=True)
    np.testing.assert_allclose(np.array(data['A']), direct.A)
    np.testing.assert_allclose(np.array(data['B']), direct.B)
    assert data['state_names'] == ['j1.q', 'j2.q', 'j1.qd', 'j2.qd']
    assert data['controllable'] is True
    # j2 held at 0.4 by nothing -> not an equilibrium -> warning surfaced.
    assert any('not an equilibrium' in w for w in data['warnings'])


def test_linearize_at_true_equilibrium_has_no_warning(client, two_link_file):
    load(client, two_link_file)
    data = linearize(client, {
        'joints': {'j1': {'actuated': True, 'q_eq': 0.3},
                   'j2': {'q_eq': -0.3}},
    })
    assert data['warnings'] == []


def test_linearize_unknown_joint_400(client, two_link_file):
    load(client, two_link_file)
    r = client.post('/api/model/linearize', json={
        'joints': {'nope': {'actuated': True}}})
    assert r.status_code == 400


def test_linearize_discrete_model(client, pendulum_file):
    load(client, pendulum_file)
    data = linearize(client, {
        'joints': {'hinge': {'actuated': True}}, 'dt': 0.01})
    assert data['discrete']['dt'] == 0.01
    assert len(data['discrete']['poles']) == 2


def test_controllers_list(client):
    r = client.get('/api/controllers')
    names = {c['name']: c for c in r.get_json()['controllers']}
    assert {'lqr', 'lqg', 'pid'} <= set(names)
    assert names['lqr']['available']
    assert any(p['name'] == 'Q' for p in names['lqr']['params'])


def test_design_matches_direct_synthesis(client, pendulum_file):
    from state_space_control.base import Plant, make_controller
    from urdf_state_space import build_state_space

    load(client, pendulum_file)
    linearize(client, {'joints': {'hinge': {'actuated': True}}})
    r = client.post('/api/controller/design', json={
        'controller': 'lqr', 'params': {'Q': [10, 1], 'R': 0.5}})
    assert r.status_code == 200, r.get_json()
    data = r.get_json()

    model = build_state_space(PENDULUM_URDF)
    direct = make_controller('lqr', Q=[10, 1], R=0.5).design(
        Plant.from_model(model))
    np.testing.assert_allclose(np.array(data['K']), direct.K, rtol=1e-9)
    assert data['stable'] is True
    assert len(data['step']['t']) == len(data['step']['y'])


def test_design_bad_dimension_400(client, pendulum_file):
    load(client, pendulum_file)
    linearize(client, {'joints': {'hinge': {'actuated': True}}})
    r = client.post('/api/controller/design', json={
        'controller': 'lqr', 'params': {'Q': [1, 2, 3], 'R': 0.1}})
    assert r.status_code == 400
    assert 'Q' in r.get_json()['error']


def test_design_synthesis_failure_is_400_not_500(client, pendulum_file):
    """hinf_mixsyn on an undamped plant (poles on the imaginary axis) must
    come back as a JSON 400 the UI can display — never a bare 500, never a
    hung request."""
    pytest.importorskip('slycot')
    client.application.config['SYNTH_TIMEOUT'] = 3.0
    load(client, pendulum_file)
    linearize(client, {'joints': {'hinge': {'actuated': True}}})
    r = client.post('/api/controller/design', json={
        'controller': 'hinf_mixsyn', 'params': {'W1': 2.0, 'W2': 0.1}})
    assert r.status_code == 400
    assert 'synthesis' in r.get_json()['error']


def test_benchmark_endpoint(client, pendulum_file):
    load(client, pendulum_file)
    linearize(client, {'joints': {'hinge': {'actuated': True}}})
    r = client.post('/api/benchmark', json={'entries': [
        {'controller': 'lqr', 'params': {'Q': 10, 'R': 0.1}},
        {'controller': 'pid', 'params': {'Kp': 50, 'Ki': 10, 'Kd': 5}},
    ]})
    assert r.status_code == 200
    table = r.get_json()['table']
    assert len(table) == 2 and all('error' not in row for row in table)


def test_export_roundtrip(client, tmp_path, pendulum_file):
    from state_space_control.base import Plant
    from urdf_state_space import build_from_yaml

    load(client, pendulum_file)
    lin = linearize(client, {'joints': {'hinge': {'actuated': True}},
                             'outputs': {'velocities': True}})
    client.post('/api/controller/design', json={
        'controller': 'lqr', 'params': {'Q': 10, 'R': 0.1}})
    client.post('/api/benchmark', json={'entries': [
        {'controller': 'lqr', 'params': {'Q': 10, 'R': 0.1}}]})

    out_dir = str(tmp_path / 'bundle')
    r = client.post('/api/export', json={'output_dir': out_dir})
    assert r.status_code == 200, r.get_json()
    files = r.get_json()['files']
    for expected in ('model.yaml', 'design.yaml', 'plant.npz',
                     'controller.npz', 'validation.md', 'benchmark.md',
                     'summary.txt'):
        assert expected in files, files

    # The exported model.yaml reproduces the on-screen A through the
    # existing loader, and plant.npz loads as a Plant.
    model, export = build_from_yaml(f'{out_dir}/model.yaml')
    np.testing.assert_allclose(model.A, np.array(lin['A']))
    assert export.npz.endswith('plant.npz')
    plant = Plant.from_npz(f'{out_dir}/plant.npz')
    assert plant.n_states == model.n_states


def test_export_without_model_400(client):
    r = client.post('/api/export', json={'output_dir': '/tmp/x'})
    assert r.status_code == 400


def test_state_rehydration(client, pendulum_file):
    load(client, pendulum_file)
    linearize(client, {'joints': {'hinge': {'actuated': True}}})
    state = client.get('/api/state').get_json()
    assert state['load']['robot_name'] == 'pendulum'
    assert state['linearize']['controllable'] is True
    assert state['design'] is None
