# Copyright 2026 g1_ros contributors
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the copyright holder nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

from types import SimpleNamespace

from gear_sonic_interfaces.srv import ResetJointGains
import rclpy
from rclpy.parameter import Parameter
import zmq

from sonic_joint_gains import JointGains


def test_connect_edit_disconnect_and_reconnect(monkeypatch, tmp_path):
    key = 'right_elbow_joint.kd'
    rclpy.init(args=['--ros-args', '-p', f'endpoint:=ipc://{tmp_path}/gains',
                     '-p', f'{key}:=99.0'])
    node = JointGains()
    try:
        names = ['right_elbow_joint'] + [f'test{i}_joint' for i in range(28)]
        pair = {'kp': [6.0] * 29, 'kd': [2.0] * 29}
        state = dict(v=1, names=names, startup=pair, nominal=pair, max_scale=4,
                     target={'kp': pair['kp'][:], 'kd': pair['kd'][:]},
                     revision=7, sample_ms=1000, active=True, sent=None)
        requests = []

        def call(**request):
            if request:
                requests.append(request)
                if request['revision'] != state['revision']:
                    raise ValueError('stale revision')
                for name, value in request['set'].items():
                    joint, field = name.split('.')
                    state['target'][field][names.index(joint)] = value
                state['revision'] += 1
            return state

        monkeypatch.setattr(node, 'call', call)
        node.refresh()
        assert node.get_parameter(key).value == 2.0 and not requests
        assert node.describe_parameter(key).floating_point_range[0].to_value == 8.0
        assert not node.set_parameters_atomically([Parameter(key, value=10.0)]).successful
        assert not node.set_parameters_atomically([Parameter(key, value=1.0),
                                                   Parameter('use_sim_time', value=True)]).successful
        assert not requests
        assert node.set_parameters_atomically([Parameter(key, value=1.0)]).successful
        assert requests == [{'set': {key: 1.0}, 'revision': 7, 'sample_ms': 1000}]
        state['revision'] += 1
        assert not node.set_parameters_atomically([Parameter(key, value=1.5)]).successful
        assert state['target']['kd'][0] == 1.0

        def offline(**request):
            raise zmq.Again()

        monkeypatch.setattr(node, 'call', offline)
        node.refresh()
        assert not node.has_parameter(key)
        state['revision'] = 100
        state['target']['kd'][0] = 3.0
        monkeypatch.setattr(node, 'call', call)
        node.retry_at = 0
        node.refresh()
        assert node.get_parameter(key).value == 3.0 and len(requests) == 2

        def reset(joint_name):
            request = ResetJointGains.Request(joint_name=joint_name)
            return node.reset(request, ResetJointGains.Response()).successful

        assert not reset('unknown_joint') and len(requests) == 2
        assert reset('right_elbow_joint')
        assert requests[-1]['set'] == {'right_elbow_joint.kp': 6.0, key: 2.0}
        assert node.get_parameter(key).value == 2.0
        assert reset('')
        assert len(requests[-1]['set']) == 58

        published = []
        node.publisher = SimpleNamespace(publish=published.append)
        state['sent'] = dict(stamp_ns=123, kp=pair['kp'], kd=pair['kd'], q=[0.0] * 29)
        node.refresh()
        node.refresh()
        state['active'] = False
        node.refresh()
        assert [m.policy_active for m in published] == [True, False]
        assert all(m.header.stamp.nanosec == 123 for m in published)
    finally:
        node.destroy_node()
        rclpy.shutdown()
