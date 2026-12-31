import re
from pathlib import Path

import pytest

from app.animation.video import compatible_video_filter


@pytest.mark.parametrize('source,target', [((1279,719),(1920,1080)),((1001,1301),(1280,720)),((1600,900),(3840,2160)),((1919,1079),(1920,1080))])
def test_compatible_scale(source,target):
    f=compatible_video_filter(source,target)
    assert 'force_divisible_by' not in f
    w,h=map(int,re.match(r'scale=(\d+):(\d+)',f).groups())
    assert 0<w<=target[0] and 0<h<=target[1] and w%2==h%2==0
    assert abs(w/h-source[0]/source[1])<.02

def test_invalid_output():
    with pytest.raises(ValueError): compatible_video_filter((100,100),(101,100))

def test_meshflow_fallback_contract():
    s=(Path(__file__).resolve().parents[1]/'app/factory/c22_transfers.py').read_text()
    assert 'g.deadline=perf_counter()+30.' in s
    assert 'if best is not None and not meshflow:' in s
    assert 'LOW TRANSFER WARNING' in s
    assert 'if not g.validate(pts,cert,c): continue' in s
