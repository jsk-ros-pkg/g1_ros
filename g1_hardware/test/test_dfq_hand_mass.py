# Copyright 2026 Choi Junyoung
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

"""Check the installed G1 and standalone DFQ hand models."""

from math import isclose
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
import xacro


def hand_inertials(model, side):
    """Match links by mesh since the standalone thumb joint names differ."""
    return {Path(link.find('visual/geometry/mesh').get('filename')).stem: link.find('inertial')
            for link in model.findall('link')
            if link.get('name').startswith(side + '_') and link.find('inertial') is not None}


def test_dfq_hand_mass():
    """Verify the measured total and proportional link inertias on both sides."""
    source = ET.parse(get_package_share_path('g1_description') /
                      'g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf')
    config = get_package_share_path('g1_hardware') / 'config'
    g1 = ET.fromstring(xacro.process_file(str(config / 'g1_inspire_dfq_real.urdf.xacro')).toxml())
    hands = get_package_share_path('inspire_hand_description') / 'urdf'
    for side, hand in [('L', 'left'), ('R', 'right')]:
        original = hand_inertials(source, side)
        assert len(original) == 13
        scale = 0.58605 / sum(float(i.find('mass').get('value')) for i in original.values())
        for model in (g1, ET.parse(hands / f'rh56dfx_{hand}.urdf')):
            actual = hand_inertials(model, side)
            assert actual.keys() == original.keys()
            for stem, before in original.items():
                after = actual[stem]
                assert after.find('origin').attrib == before.find('origin').attrib
                for prop in ('mass', 'inertia'):
                    for key, value in before.find(prop).items():
                        assert isclose(float(after.find(prop).get(key)), scale * float(value))
