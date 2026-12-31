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
    dict(max_orientation_change_deg=91.), dict(nozzle_radius_mm=-1.)])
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


@pytest.mark.parametrize('legacy',[0,50,37.5,-1,'invalid'])
def test_removed_waypoint_field_migrates_legacy_settings(store,legacy):
    import json
    raw={'profiles':[{'name':'Legacy','default_waypoint_spacing_mm':legacy,'approach_speed_mmps':875}], 'active':'Legacy'}
    store.write_text(json.dumps(raw))
    profile=rp.get_active_profile()
    assert profile.approach_speed_mmps==875
    assert not hasattr(profile,'default_waypoint_spacing_mm')
    rp.save_single_settings(profile)
    saved=json.loads(store.read_text())['profiles'][0]
    assert 'default_waypoint_spacing_mm' not in saved
    assert saved['approach_speed_mmps']==875
