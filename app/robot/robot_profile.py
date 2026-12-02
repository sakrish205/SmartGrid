"""Robot profile data model and JSON persistence."""
from __future__ import annotations
import json

DEFAULT_WAYPOINT_SPACING_MM = 50


def normalize_waypoint_spacing(value):
    """Migrate legacy fractional/automatic settings to a whole-mm interval."""
    import math
    if not isinstance(value, (int, float)) or not math.isfinite(value) or not 0 < value <= 10000:
        return DEFAULT_WAYPOINT_SPACING_MM
    return max(1, int(math.floor(value + 0.5)))

from dataclasses import dataclass, asdict, field
from pathlib import Path


@dataclass
class RobotProfile:
    name: str
    # Speed
    tcp_spray_speed_mmps: float = 500.0
    approach_speed_mmps: float = 1000.0
    max_joint_speed_degps: float = 60.0
    # Angle limits
    max_orientation_change_deg: float = 15.0
    min_approach_angle_deg: float = -15.0
    max_approach_angle_deg: float = 15.0
    max_wrist_tilt_deg: float = 90.0
    # Standoff
    standoff_optimal_mm: float = 200.0
    standoff_min_mm: float = 150.0
    standoff_max_mm: float = 250.0
    # Gun geometry (sphere model)
    nozzle_radius_mm: float = 10.0
    gun_body_length_mm: float = 300.0
    gun_body_diameter_mm: float = 60.0
    # Spray
    spray_cone_deg: float = 30.0
    overlap_factor_pct: float = 15.0
    # Export
    default_speed_mmpm: float = 30000.0
    speed_units: str = 'mm/min'
    # Fixed requested interval, independent of path pitch.
    default_waypoint_spacing_mm: int = DEFAULT_WAYPOINT_SPACING_MM


PROFILES_PATH = Path.home() / 'AppData' / 'Roaming' / 'SmartGrid' / 'robots.json'

_DEFAULT_PROFILE = RobotProfile(name='Default Robot')


def load_profiles() -> tuple[list[RobotProfile], str | None]:
    """Return (profiles, active_name). Empty list + None if file missing."""
    try:
        data = json.loads(PROFILES_PATH.read_text(encoding='utf-8'))
        profiles = []
        for raw in data.get('profiles', []):
            p = dict(raw)
            # Migrate the previous automatic sentinel without changing other settings.
            p['default_waypoint_spacing_mm'] = normalize_waypoint_spacing(p.get('default_waypoint_spacing_mm'))
            profiles.append(RobotProfile(**p))
        active = data.get('active')
        return profiles, active if any(p.name == active for p in profiles) else None
    except Exception:
        return [], None


_KEEP_ACTIVE = object()


def save_profiles(profiles: list[RobotProfile], active_name: str | None | object = _KEEP_ACTIVE) -> None:
    PROFILES_PATH.parent.mkdir(parents=True, exist_ok=True)
    existing_active = None
    try:
        existing_active = json.loads(PROFILES_PATH.read_text(encoding='utf-8')).get('active')
    except Exception:
        pass
    selected = existing_active if active_name is _KEEP_ACTIVE else active_name
    if not any(p.name == selected for p in profiles):
        selected = None
    PROFILES_PATH.write_text(
        json.dumps({
            'profiles': [asdict(p) for p in profiles],
            'active': selected,
        }, indent=2),
        encoding='utf-8',
    )


def get_active_profile() -> RobotProfile | None:
    profiles, active_name = load_profiles()
    if not profiles or not active_name:
        return None
    return next((p for p in profiles if p.name == active_name), None)


def set_active_profile(name: str) -> None:
    profiles, _ = load_profiles()
    save_profiles(profiles, active_name=name)


def save_single_settings(profile: RobotProfile) -> None:
    """Preserve old file on first conversion and atomically save one active profile."""
    import math
    import os
    import tempfile
    from datetime import datetime
    from dataclasses import replace
    profile = replace(profile, name='Robot Settings')
    values = (profile.tcp_spray_speed_mmps, profile.approach_speed_mmps, profile.max_orientation_change_deg,
              profile.standoff_min_mm, profile.standoff_optimal_mm,
              profile.standoff_max_mm, profile.nozzle_radius_mm, profile.default_waypoint_spacing_mm)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('All settings must be finite.')
    if not 0 < profile.standoff_min_mm <= profile.standoff_optimal_mm <= profile.standoff_max_mm:
        raise ValueError('Require minimum standoff ≤ optimal standoff ≤ maximum standoff, all positive.')
    if not (profile.tcp_spray_speed_mmps > 0 and profile.approach_speed_mmps > 0
            and 0 < profile.max_orientation_change_deg <= 90 and profile.nozzle_radius_mm >= 0):
        raise ValueError('Require positive speeds, orientation limit in (0, 90] degrees, and non-negative nozzle radius.')
    if not (1 <= profile.default_waypoint_spacing_mm <= 10000 and float(profile.default_waypoint_spacing_mm).is_integer()):
        raise ValueError('Default waypoint spacing must be a whole number from 1 to 10000 mm.')
    profile = replace(profile, default_waypoint_spacing_mm=int(profile.default_waypoint_spacing_mm))
    PROFILES_PATH.parent.mkdir(parents=True, exist_ok=True)
    if PROFILES_PATH.exists():
        old = PROFILES_PATH.read_bytes()
        try:
            data = json.loads(old)
            single = len(data.get('profiles', [])) == 1 and data.get('active') == 'Robot Settings' and data['profiles'][0].get('name') == 'Robot Settings'
        except (ValueError, TypeError, AttributeError, KeyError):
            single = False
        if not single:
            backup = PROFILES_PATH.with_name('robots_legacy_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.json')
            with backup.open('xb') as f:
                f.write(old)
    fd, temp = tempfile.mkstemp(prefix='robots_', suffix='.tmp', dir=PROFILES_PATH.parent)
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as f:
            json.dump({'profiles': [asdict(profile)], 'active': profile.name}, f, indent=2)
        os.replace(temp, PROFILES_PATH)
    finally:
        Path(temp).unlink(missing_ok=True)

if __name__ == '__main__':
    # Self-check: round-trip a profile through JSON
    p = RobotProfile(name='Test', nozzle_radius_mm=12.5)
    save_profiles([p], active_name='Test')
    profiles, active = load_profiles()
    assert len(profiles) == 1
    assert profiles[0].nozzle_radius_mm == 12.5
    assert active == 'Test'
    assert get_active_profile().name == 'Test'
    print('robot_profile: OK')
