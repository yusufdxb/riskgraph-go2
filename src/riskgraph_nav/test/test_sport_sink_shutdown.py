"""Exercise the actual sink callbacks and main loop with a fake ROS executor.

These unit tests inject callback failures deterministically. Real middleware
and the complete command chain are covered separately by the rehearsal.
"""
import importlib.util
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

from riskgraph_nav.sport_sink_core import API_MOVE, API_STOP_MOVE, SinkLogic


@pytest.fixture
def sink_module(monkeypatch):
    import sys

    modules = {
        'rclpy': {'init': lambda **kw: None, 'ok': lambda: True,
                  'shutdown': lambda: None},
        'rclpy.node': {'Node': object},
        'rclpy.executors': {'SingleThreadedExecutor': object},
        'rclpy.signals': {'SignalHandlerOptions': SimpleNamespace(NO=0)},
        'rclpy.qos': {
            'QoSProfile': lambda **kw: kw,
            'DurabilityPolicy': SimpleNamespace(VOLATILE=0),
            'HistoryPolicy': SimpleNamespace(KEEP_LAST=0),
            'ReliabilityPolicy': SimpleNamespace(RELIABLE=0)},
        'geometry_msgs.msg': {'Twist': object},
        'rcl_interfaces.msg': {'ParameterDescriptor': object},
        'std_msgs.msg': {'String': object},
    }
    for name, attrs in modules.items():
        mod = ModuleType(name)
        mod.__dict__.update(attrs)
        monkeypatch.setitem(sys.modules, name, mod)
    path = Path(__file__).resolve().parents[1] / 'riskgraph_nav' / 'sport_sink.py'
    spec = importlib.util.spec_from_file_location('_sink_shutdown_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_shutdown_latches_out_queued_commands(sink_module, monkeypatch):
    now = [1.0]
    monkeypatch.setattr(sink_module.time, 'monotonic', lambda: now[0])
    node = object.__new__(sink_module.RiskGraphSportSink)
    node.logic = SinkLogic('armed')
    node._stopping = False
    sent = []
    node._send = lambda req, cmd: sent.append(req) if req else None
    cmd = SimpleNamespace(linear=SimpleNamespace(x=0.1, y=0.0),
                          angular=SimpleNamespace(z=0.0))
    node._on_cmd(cmd)
    assert sent[-1].api_id == API_MOVE
    node.stop_burst()
    shutdown_index = len(sent)
    now[0] = 2.0
    node._on_cmd(cmd)
    node._on_tick()
    assert all(req.api_id == API_STOP_MOVE for req in sent[1:])
    assert len(sent) == shutdown_index


def test_executor_exception_still_stops_and_cleans_up(sink_module, monkeypatch):
    events = []

    class Sink:
        def stop_burst(self):
            events.append('stop')

        def destroy_node(self):
            events.append('destroy')

    class Executor:
        def add_node(self, node):
            pass

        def remove_node(self, node):
            events.append('remove')

        def spin_once(self, **kw):
            raise RuntimeError('callback failed')

    monkeypatch.setattr(sink_module, 'RiskGraphSportSink', Sink)
    monkeypatch.setattr(sink_module, 'SingleThreadedExecutor', Executor)
    monkeypatch.setattr(sink_module.signal, 'signal', lambda *a: None)
    monkeypatch.setattr(sink_module.time, 'sleep', lambda *a: None)
    monkeypatch.setattr(sink_module.rclpy, 'shutdown', lambda: events.append('shutdown'))
    with pytest.raises(RuntimeError, match='callback failed'):
        sink_module.main()
    assert events == ['stop', 'remove', 'destroy', 'shutdown']


@pytest.mark.parametrize('logger_fails', [False, True])
def test_shutdown_burst_retries_after_publication_failure(sink_module, logger_fails):
    node = object.__new__(sink_module.RiskGraphSportSink)
    node._stopping = False
    attempts = []

    def send(req, cmd):
        attempts.append(req)
        if len(attempts) == 1:
            raise RuntimeError('trace publication failed')

    node._send = send
    def log_error(*args):
        if logger_fails:
            raise RuntimeError('logger unavailable')

    node.get_logger = lambda: SimpleNamespace(error=log_error)
    node.stop_burst()
    assert node._stopping
    assert len(attempts) == 3
    assert all(req.api_id == API_STOP_MOVE for req in attempts)
