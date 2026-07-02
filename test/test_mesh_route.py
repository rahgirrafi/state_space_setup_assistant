import pytest

from state_space_setup_assistant.resources import safe_share_path


def _workspace_sourced() -> bool:
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory('rws_description')
        return True
    except Exception:
        return False


def test_traversal_rejected():
    try:
        result = safe_share_path('urdf_state_space', '../../../etc/passwd')
    except LookupError:
        pytest.skip('workspace not sourced')
    assert result is None


def test_unknown_package_raises_lookup():
    with pytest.raises(LookupError, match='build and source'):
        safe_share_path('definitely_not_a_package_xyz', 'a.stl')


def test_mesh_route_unknown_package_404(client):
    r = client.get('/pkg/definitely_not_a_package_xyz/mesh.stl')
    assert r.status_code == 404


@pytest.mark.skipif(not _workspace_sourced(),
                    reason='workspace not built/sourced')
def test_mesh_route_serves_rws_urdf(client):
    r = client.get('/pkg/rws_description/urdf/rws.urdf')
    assert r.status_code == 200
    assert b'<robot' in r.data


@pytest.mark.skipif(not _workspace_sourced(),
                    reason='workspace not built/sourced')
def test_mesh_route_missing_file_404(client):
    r = client.get('/pkg/rws_description/urdf/nope.urdf')
    assert r.status_code == 404
