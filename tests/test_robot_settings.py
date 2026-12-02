"""single-settings persistence; isolated from the user's real configuration."""
from dataclasses import replace
import pytest
from app.robot import robot_profile as rp


@pytest.fixture
def store(tmp_path, monkeypatch):
    monkeypatch.setattr(rp, 'PROFILES_PATH', tmp_path/'robots.json')
    return rp.PROFILES_PATH


def test_no_settings_until_save(store):
    assert rp.get_active_profile() is None and not store.exists()
    assert rp.load_profiles() == ([], None)


def test_single_save_migrates_active_and_preserves_legacy_values(store):
    old = rp.RobotProfile('Active', tcp_spray_speed_mmps=425., approach_speed_mmps=875.,
                          standoff_optimal_mm=25., standoff_min_mm=15., standoff_max_mm=25.,
                          nozzle_radius_mm=12., overlap_factor_pct=27.)
    rp.save_profiles([old, rp.RobotProfile('Other')], active_name='Active')
    original = store.read_bytes()
    rp.save_single_settings(rp.get_active_profile())
    profiles, active = rp.load_profiles()
    assert active == 'Robot Settings' and len(profiles) == 1
    assert profiles[0] == replace(old, name='Robot Settings')
    backups = list(store.parent.glob('robots_legacy_*.json'))
    assert len(backups) == 1 and backups[0].read_bytes() == original
    rp.save_single_settings(replace(profiles[0], approach_speed_mmps=950.))
    assert rp.get_active_profile().approach_speed_mmps == 950.
    assert len(list(store.parent.glob('robots_legacy_*.json'))) == 1


@pytest.mark.parametrize('changes', [dict(standoff_min_mm=300.), dict(standoff_optimal_mm=0.),
    dict(approach_speed_mmps=0.), dict(approach_speed_mmps=float('nan')),
    dict(tcp_spray_speed_mmps=-1.), dict(max_orientation_change_deg=0.),
    dict(max_orientation_change_deg=91.), dict(nozzle_radius_mm=-1.),
    dict(default_waypoint_spacing_mm=-1.), dict(default_waypoint_spacing_mm=0.), dict(default_waypoint_spacing_mm=float('nan')),
    dict(default_waypoint_spacing_mm=10001.), dict(default_waypoint_spacing_mm=12.5)])
def test_invalid_settings_do_not_overwrite_saved_file(store, changes):
    rp.save_single_settings(rp.RobotProfile('Original'))
    original = store.read_bytes()
    with pytest.raises(ValueError):
        rp.save_single_settings(replace(rp.get_active_profile(), **changes))
    assert store.read_bytes() == original


def test_save_without_active_legacy_preserves_backup(store):
    rp.save_profiles([rp.RobotProfile('Inactive')], active_name=None)
    original = store.read_bytes()
    assert rp.get_active_profile() is None
    rp.save_single_settings(rp.RobotProfile('New'))
    assert next(store.parent.glob('robots_legacy_*.json')).read_bytes() == original
    assert rp.get_active_profile().name == 'Robot Settings'


def test_waypoint_default_legacy_and_roundtrip(store):
    import json
    store.write_text(json.dumps({'profiles':[{'name':'Legacy'}], 'active':'Legacy'}))
    assert rp.get_active_profile().default_waypoint_spacing_mm == 50
    rp.save_single_settings(replace(rp.get_active_profile(), default_waypoint_spacing_mm=40.0))
    assert rp.get_active_profile().default_waypoint_spacing_mm == 40.0


def test_previous_automatic_zero_migrates_without_overwriting_other_settings(store):
    import json
    raw = {'profiles':[{'name':'Legacy','default_waypoint_spacing_mm':0,'approach_speed_mmps':875}], 'active':'Legacy'}
    store.write_text(json.dumps(raw))
    before = store.read_bytes()
    profile = rp.get_active_profile()
    assert profile.default_waypoint_spacing_mm == 50.0
    assert profile.approach_speed_mmps == 875
    assert store.read_bytes() == before
    rp.save_single_settings(profile)
    assert rp.get_active_profile().default_waypoint_spacing_mm == 50.0


def test_fractional_legacy_interval_migrates_to_whole_mm(store):
    import json
    store.write_text(json.dumps({'profiles':[{'name':'Legacy','default_waypoint_spacing_mm':37.5}], 'active':'Legacy'}))
    assert rp.get_active_profile().default_waypoint_spacing_mm == 38
    rp.save_single_settings(rp.get_active_profile())
    assert json.loads(store.read_text())['profiles'][0]['default_waypoint_spacing_mm'] == 38
