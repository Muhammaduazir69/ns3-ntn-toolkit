"""Regression tests for Ns3Env and Experiment that need no ns-3 process.

The shared-memory binding is replaced by a stub, so only the Python logic is
exercised: Gymnasium terminated/truncated semantics, settings and seed kept
across reset(), and the Experiment singleton guard.

Run with: pytest contrib/ns3-ai-ntn/model/gym-interface/py/tests
"""
import os
import sys
import types

import pytest

pytest.importorskip("gymnasium")
pytest.importorskip("google.protobuf")
pytest.importorskip("psutil")

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "..", "python_utils"))
sys.modules.setdefault("ns3ai_gym_msg_py", types.SimpleNamespace(msg_buffer_size=1 << 16))
pb = pytest.importorskip("messages_pb2")
import ns3ai_utils  # noqa: E402
from ns3ai_gym_env.envs.ns3_environment import Ns3Env  # noqa: E402


class FakeExperiment:
    def __init__(self):
        self.settings = []

    def run(self, setting=None, show_output=False):
        self.settings.append(setting)
        return None

    def kill(self):
        pass


def make_env(settings):
    env = Ns3Env.__new__(Ns3Env)  # skip __init__: it launches ns-3
    env.exp = FakeExperiment()
    env.ns3Settings = settings
    env.seedSetting = "RngRun"
    env.obsData, env.reward, env.extraInfo = [1.0], 0.5, ""
    env.gameOver, env.gameOverReason = True, None
    env.envDirty, env.newStateRx = True, True
    env.initialize_env = lambda: True
    env.rx_env_state = lambda: None
    env.send_close_command = lambda: True
    return env


def test_simulation_end_is_truncated_not_terminated():
    env = make_env(None)
    env.gameOverReason = pb.EnvStateMsg.SimulationEnd
    assert env.get_state()[2:4] == (False, True)
    env.gameOverReason = pb.EnvStateMsg.GameOver
    assert env.get_state()[2:4] == (True, False)
    env.gameOver = False
    assert env.get_state()[2:4] == (False, False)


def test_reset_keeps_settings_and_applies_seed():
    env = make_env({"duration": 7})
    env.reset()
    assert env.exp.settings[-1] == {"duration": 7}
    env.envDirty = False
    env.reset(seed=5)  # a seed forces a relaunch even on a fresh episode
    assert env.exp.settings[-1] == {"duration": 7, "RngRun": 5}
    env.envDirty = True
    env.gameOver = True
    env.reset()
    assert env.exp.settings[-1] == {"duration": 7, "RngRun": 5}


def test_experiment_singleton_guard_fires(monkeypatch, tmp_path):
    binding = types.SimpleNamespace(Ns3AiMsgInterfaceImpl=lambda *a: object())
    monkeypatch.setattr(ns3ai_utils.Experiment, "_created", False)
    monkeypatch.chdir(tmp_path)
    first = ns3ai_utils.Experiment("t", ".", binding)
    with pytest.raises(Exception, match="singleton"):
        ns3ai_utils.Experiment("t", ".", binding)
    assert ns3ai_utils.Experiment._created  # the rejected instance released nothing
    del first
    assert not ns3ai_utils.Experiment._created
