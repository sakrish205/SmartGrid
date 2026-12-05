from app.recent_models import clean_paths, remember, ordered_paths, toggle_pin


def test_recent_order_and_duplicate(tmp_path):
    a, b = [str(tmp_path / n) for n in ('A.STL', 'b.obj')]
    assert remember([a, b], [], b) == [b, a]


def test_limit_preserves_pinned(tmp_path):
    paths = [str(tmp_path / f'{i}.step') for i in range(15)]
    result = remember(paths[1:], [paths[-1]], paths[0])
    assert len(result) == 10
    assert result[:2] == [paths[-1], paths[0]]


def test_bad_settings_and_extensions(tmp_path):
    a = str(tmp_path / 'a.stp')
    assert clean_paths([None, 1, '', 'relative.stl', str(tmp_path/'x.txt'), a, a]) == [a]
    assert clean_paths(a) == [a]
    assert clean_paths({'bad': 1}) == []


def test_pin_limit_and_unpin(tmp_path):
    paths = [str(tmp_path / f'{i}.stl') for i in range(6)]
    pins = []
    for path in paths:
        pins = toggle_pin(pins, path)
    assert pins == paths[:5]
    assert toggle_pin(pins, paths[2]) == paths[:2] + paths[3:5]
    assert ordered_paths(paths, [paths[5]])[0] == paths[5]
