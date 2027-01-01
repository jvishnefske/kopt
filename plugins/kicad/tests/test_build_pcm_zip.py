"""build_pcm_zip: the version goes into a file name, so only the PCM's plain numbers are accepted."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from build_pcm_zip import plain_version  # noqa: E402


@pytest.mark.parametrize("v", ["1", "0.2", "0.2.0", "10.11.12"])
def test_plain_version(v):
    assert plain_version(v) == v


@pytest.mark.parametrize("v", ["", "1.2.3.4", "1.-2", "1.x", "../../x", "0.2.0/../x"])
def test_refused_version(v):
    with pytest.raises(ValueError):
        plain_version(v)
