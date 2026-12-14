#!/usr/bin/env python3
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

"""Expose the running SONIC policy's joint gains as ROS 2 parameters."""

import math
import re
from time import monotonic

from gear_sonic_interfaces.msg import JointGainState
from gear_sonic_interfaces.srv import ResetJointGains
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
import zmq


def gain_fields(state):
    names = state['names']
    if (len(names) != 29 or len(set(names)) != 29 or
            not all(re.fullmatch(r'[a-z][a-z0-9_]*_joint', name) for name in names)):
        raise ValueError('invalid G1 joint names')
    fields = {}
    for field in ('kp', 'kd'):
        for name, nominal, startup, target in zip(
                names, state['nominal'][field], state['startup'][field],
                state['target'][field], strict=True):
            upper = nominal * state['max_scale']
            if not (math.isfinite(upper) and upper > 0 and
                    0 <= startup <= upper and 0 <= target <= upper):
                raise ValueError('invalid joint gain bounds or values')
            fields[f'{name}.{field}'] = (float(upper), float(startup), float(target))
    return fields


class JointGains(Node):
    def __init__(self):
        self.fields = {}
        super().__init__('gains', namespace='/gear_sonic_interface')
        endpoint = self.declare_parameter(
            'endpoint', 'tcp://127.0.0.1:5561', ParameterDescriptor(read_only=True)).value
        self.context_zmq = zmq.Context()
        self.socket = self.context_zmq.socket(zmq.REQ)
        self.socket.setsockopt(zmq.LINGER, 0)
        self.socket.setsockopt(zmq.MAXMSGSIZE, 65536)
        self.socket.setsockopt(zmq.IMMEDIATE, 1)
        self.socket.setsockopt(zmq.REQ_RELAXED, 1)
        self.socket.setsockopt(zmq.REQ_CORRELATE, 1)
        self.socket.setsockopt(zmq.SNDTIMEO, 150)
        self.socket.setsockopt(zmq.RCVTIMEO, 150)
        self.socket.connect(endpoint)
        self.revision = None
        self.retry_at = 0.0
        self.last_sample = None
        self.publisher = self.create_publisher(JointGainState, '~/state', 1)
        self.create_service(ResetJointGains, '~/reset', self.reset)
        self.create_timer(0.05, self.refresh, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Reading joint gains from {endpoint}')

    def call(self, **request):
        self.socket.send_json({'v': 1, **request}, allow_nan=False)
        state = self.socket.recv_json()
        if 'error' in state:
            raise ValueError(state['error'])
        if (state['v'] != 1 or type(state['revision']) is not int or
                type(state['sample_ms']) is not int):
            raise ValueError('unsupported SONIC joint gain protocol')
        return state

    def remove_gains(self, keys):
        # NOT_SET emits deletion events so an open rqt window removes unavailable sliders.
        if keys:
            super().set_parameters_atomically([Parameter(key) for key in keys])

    def refresh(self):
        if monotonic() < self.retry_at:
            return
        try:
            state = self.call()
            fields = gain_fields(state)
            sent = state['sent']
            msg = None
            sample = (sent['stamp_ns'], state['active']) if sent is not None else None
            if sample is not None and sample != self.last_sample:
                msg = JointGainState(
                    policy_active=state['active'], name=state['names'],
                    startup_kp=state['startup']['kp'], startup_kd=state['startup']['kd'],
                    target_kp=state['target']['kp'], target_kd=state['target']['kd'],
                    applied_kp=sent['kp'], applied_kd=sent['kd'], commanded_position=sent['q'])
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(sent['stamp_ns'], 10**9)
            self.remove_gains([key for key in self.fields
                               if key not in fields or self.fields[key][:2] != fields[key][:2]])
            changed = []
            for key, (upper, startup, target) in fields.items():
                if not self.has_parameter(key):
                    descriptor = ParameterDescriptor(
                        description=f'Policy target (startup {startup:g})', dynamic_typing=True,
                        floating_point_range=[FloatingPointRange(to_value=upper)])
                    self.declare_parameter(key, target, descriptor, ignore_override=True)
                elif self.get_parameter(key).value != target:
                    changed.append(Parameter(key, value=target))
            if changed:
                super().set_parameters_atomically(changed)
            if not self.fields:
                self.get_logger().info('Connected to the SONIC joint gain server')
            self.fields = fields
            self.revision, self.sample_ms = state['revision'], state['sample_ms']
            if msg is not None:
                self.publisher.publish(msg)
                self.last_sample = sample
        except (zmq.ZMQError, ValueError, KeyError, TypeError, AssertionError, OverflowError) as e:
            if self.fields or self.retry_at == 0.0:
                self.get_logger().warning(f'Joint gains unavailable ({e})')
            self.remove_gains(self.fields)
            self.fields, self.revision, self.last_sample = {}, None, None
            self.retry_at = monotonic() + 1.0

    def set_parameters(self, params):
        return [self.set_parameters_atomically([p]) for p in params]

    def set_parameters_atomically(self, params):
        # Both Jazzy parameter services enter here. Commit at the source before updating the mirror.
        edits = {p.name: p.value for p in params if p.name in self.fields}
        if not edits:
            return super().set_parameters_atomically(params)
        if len(edits) != len(params):
            return SetParametersResult(reason='Submit joint gains in a separate parameter batch')
        if not all(type(v) is float and 0 <= v <= self.fields[k][0] for k, v in edits.items()):
            return SetParametersResult(reason='Joint gains must be doubles in their declared ranges')
        try:
            if self.revision is None:
                raise ValueError('waiting for a fresh SONIC gain snapshot')
            state = self.call(revision=self.revision, sample_ms=self.sample_ms, set=edits)
            accepted = gain_fields(state)
            self.revision, self.sample_ms = state['revision'], state['sample_ms']
            return super().set_parameters_atomically(
                [Parameter(k, value=accepted[k][2]) for k in edits])
        except (zmq.ZMQError, ValueError, KeyError, TypeError) as e:
            self.revision = None
            # rqt edits optimistically. Announce the authoritative values after a rejected write.
            super().set_parameters_atomically([self.get_parameter(k) for k in edits])
            return SetParametersResult(reason=str(e))

    def reset(self, request, response):
        selected = [Parameter(key, value=startup) for key, (_, startup, _) in self.fields.items()
                    if not request.joint_name or key.split('.')[0] == request.joint_name]
        if selected:
            result = self.set_parameters_atomically(selected)
            response.successful, response.reason = result.successful, result.reason
        else:
            response.reason = 'Unknown joint or no connected SONIC gain server'
        return response

    def destroy_node(self):
        self.socket.close()
        self.context_zmq.term()
        super().destroy_node()


def main():
    rclpy.init()
    node = JointGains()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
