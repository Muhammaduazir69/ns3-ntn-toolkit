import threading
import numpy as np
import gymnasium as gym
from gymnasium import spaces
import messages_pb2 as pb

# AI-11: the ns3-ai handshake contract. These must match the C++ constants in
# model/gym-interface/cpp/ns3-ai-gym-interface.cc.
NS3AI_HANDSHAKE_VERSION = "1"
NS3AI_MODULE_VERSION = "1.0.0"


def _schema_hash(sim_init_msg) -> str:
    """FNV-1a over the serialised obs space followed by the serialised act space.

    Computed identically on both sides, so a mismatch means the two peers really
    do disagree about the layout rather than about how the digest is taken. This
    detects an accidental mismatch; it is not a security boundary.
    """
    blob = sim_init_msg.obsSpace.SerializeToString() + sim_init_msg.actSpace.SerializeToString()
    h = 1469598103934665603
    for c in blob:
        h ^= c
        h = (h * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return f"{h:016x}"
import ns3ai_gym_msg_py as py_binding
from ns3ai_utils import Experiment


class Ns3Env(gym.Env):
    """
    Gymnasium environment wrapping an ns-3 simulation via shared memory.

    This is a singleton: only one Ns3Env can exist at a time because
    the shared memory interface is process-global.
    """
    _created = False
    _lock = threading.Lock()  # Thread-safe singleton

    def _create_space(self, spaceDesc):
        space = None
        if spaceDesc.type == pb.Discrete:
            discreteSpacePb = pb.DiscreteSpace()
            spaceDesc.space.Unpack(discreteSpacePb)
            space = spaces.Discrete(discreteSpacePb.n)

        elif spaceDesc.type == pb.Box:
            boxSpacePb = pb.BoxSpace()
            spaceDesc.space.Unpack(boxSpacePb)
            low = boxSpacePb.low
            high = boxSpacePb.high
            shape = tuple(boxSpacePb.shape)
            mtype = boxSpacePb.dtype

            if mtype == pb.INT:
                mtype = np.int64
            elif mtype == pb.UINT:
                mtype = np.uint64
            elif mtype == pb.DOUBLE:
                mtype = np.float64
            else:
                # pb.FLOAT: keep single precision so that _pack_data can tell a
                # float space from a double one. The C++ side builds
                # OpenGymBoxContainer<float> or <double> from the dtype on the
                # wire, and a scenario casts to the one it declared.
                mtype = np.float32

            space = spaces.Box(low=low, high=high, shape=shape, dtype=mtype)

        elif spaceDesc.type == pb.Tuple:
            mySpaceList = []
            tupleSpacePb = pb.TupleSpace()
            spaceDesc.space.Unpack(tupleSpacePb)

            for pbSubSpaceDesc in tupleSpacePb.element:
                subSpace = self._create_space(pbSubSpaceDesc)
                mySpaceList.append(subSpace)

            mySpaceTuple = tuple(mySpaceList)
            space = spaces.Tuple(mySpaceTuple)

        elif spaceDesc.type == pb.Dict:
            mySpaceDict = {}
            dictSpacePb = pb.DictSpace()
            spaceDesc.space.Unpack(dictSpacePb)

            for pbSubSpaceDesc in dictSpacePb.element:
                subSpace = self._create_space(pbSubSpaceDesc)
                mySpaceDict[pbSubSpaceDesc.name] = subSpace

            space = spaces.Dict(mySpaceDict)

        return space

    def _create_data(self, dataContainerPb):
        if dataContainerPb.type == pb.Discrete:
            discreteContainerPb = pb.DiscreteDataContainer()
            dataContainerPb.data.Unpack(discreteContainerPb)
            data = discreteContainerPb.data
            return data

        if dataContainerPb.type == pb.Box:
            boxContainerPb = pb.BoxDataContainer()
            dataContainerPb.data.Unpack(boxContainerPb)
            # print(boxContainerPb.shape, boxContainerPb.dtype, boxContainerPb.uintData)

            if boxContainerPb.dtype == pb.INT:
                data = boxContainerPb.intData
            elif boxContainerPb.dtype == pb.UINT:
                data = boxContainerPb.uintData
            elif boxContainerPb.dtype == pb.DOUBLE:
                data = boxContainerPb.doubleData
            else:
                data = boxContainerPb.floatData

            # TODO: reshape using shape info
            if boxContainerPb.dtype == pb.FLOAT:
                data = np.array(data, dtype=np.float32)
            else:
                data = np.array(data)
            return data

        elif dataContainerPb.type == pb.Tuple:
            tupleDataPb = pb.TupleDataContainer()
            dataContainerPb.data.Unpack(tupleDataPb)

            myDataList = []
            for pbSubData in tupleDataPb.element:
                subData = self._create_data(pbSubData)
                myDataList.append(subData)

            data = tuple(myDataList)
            return data

        elif dataContainerPb.type == pb.Dict:
            dictDataPb = pb.DictDataContainer()
            dataContainerPb.data.Unpack(dictDataPb)

            myDataDict = {}
            for pbSubData in dictDataPb.element:
                subData = self._create_data(pbSubData)
                myDataDict[pbSubData.name] = subData

            data = myDataDict
            return data

    def initialize_env(self):
        simInitMsg = pb.SimInitMsg()
        self.msgInterface.PyRecvBegin()
        request = self.msgInterface.GetCpp2PyStruct().get_buffer()
        simInitMsg.ParseFromString(request)
        self.msgInterface.PyRecvEnd()

        self.action_space = self._create_space(simInitMsg.actSpace)
        self.observation_space = self._create_space(simInitMsg.obsSpace)

        # AI-11: check the peer, and say who we are.
        #
        # The schema hash is computed the same way the C++ side computes it:
        # FNV-1a over the serialised obs space followed by the serialised act
        # space. Both digests are taken over the spaces C++ just sent, so on
        # their own they only catch a protocol-version or digest-algorithm
        # difference. An agent written for a specific layout must state it:
        # pass expectedSchemaHash (the digest printed by a known-good run, or
        # env.schema_hash) and a scenario with another layout is rejected here
        # instead of being indexed wrongly.
        peer_proto = simInitMsg.protocolVersion
        peer_schema = simInitMsg.schemaHash
        local_schema = _schema_hash(simInitMsg)
        incompatible = ""
        if not peer_proto and not peer_schema:
            print("[ns3-ai] handshake: the C++ peer sent no version information. It predates "
                  "AI-11, so nothing has been checked: a layout mismatch will not be detected "
                  "and will produce meaningless numbers rather than an error.")
        else:
            if peer_proto != NS3AI_HANDSHAKE_VERSION:
                incompatible = (f"protocol version mismatch: C++ speaks '{peer_proto}', "
                                f"this agent speaks '{NS3AI_HANDSHAKE_VERSION}'")
            elif peer_schema and peer_schema != local_schema:
                incompatible = (f"observation/action schema mismatch: C++ sent '{peer_schema}', "
                                f"this agent computes '{local_schema}' from the same spaces")
        self.schema_hash = local_schema
        if not incompatible and self.expectedSchemaHash and \
                self.expectedSchemaHash != local_schema:
            incompatible = (f"observation/action schema mismatch: the agent expects "
                            f"'{self.expectedSchemaHash}', the scenario has '{local_schema}'")

        reply = pb.SimInitAck()
        reply.done = True
        reply.stopSimReq = False
        reply.protocolVersion = NS3AI_HANDSHAKE_VERSION
        reply.moduleVersion = NS3AI_MODULE_VERSION
        # State the layout the agent expects when it gave one: the C++ side
        # compares this field with its own digest and aborts on a difference.
        reply.schemaHash = self.expectedSchemaHash or local_schema
        reply.compatible = not incompatible
        if incompatible:
            reply.incompatibleReason = incompatible
        reply_str = reply.SerializeToString()
        assert len(reply_str) <= py_binding.msg_buffer_size

        self.msgInterface.PySendBegin()
        self.msgInterface.GetPy2CppStruct().size = len(reply_str)
        self.msgInterface.GetPy2CppStruct().get_buffer_full()[:len(reply_str)] = reply_str
        self.msgInterface.PySendEnd()
        if incompatible:
            raise RuntimeError("ns3-ai handshake failed: " + incompatible)
        return True

    def send_close_command(self):
        reply = pb.EnvActMsg()
        reply.stopSimReq = True

        replyMsg = reply.SerializeToString()
        assert len(replyMsg) <= py_binding.msg_buffer_size
        self.msgInterface.PySendBegin()
        self.msgInterface.GetPy2CppStruct().size = len(replyMsg)
        self.msgInterface.GetPy2CppStruct().get_buffer_full()[:len(replyMsg)] = replyMsg
        self.msgInterface.PySendEnd()

        self.newStateRx = False
        return True

    def rx_env_state(self):
        if self.newStateRx:
            return

        envStateMsg = pb.EnvStateMsg()
        self.msgInterface.PyRecvBegin()
        request = self.msgInterface.GetCpp2PyStruct().get_buffer()
        envStateMsg.ParseFromString(request)
        self.msgInterface.PyRecvEnd()

        self.obsData = self._create_data(envStateMsg.obsData)
        self.reward = envStateMsg.reward
        self.gameOver = envStateMsg.isGameOver
        self.gameOverReason = envStateMsg.reason

        if self.gameOver:
            self.send_close_command()

        self.extraInfo = envStateMsg.info
        if not self.extraInfo:
            self.extraInfo = {}

        self.newStateRx = True

    def get_obs(self):
        return self.obsData

    def get_reward(self):
        return self.reward

    def is_game_over(self):
        return self.gameOver

    def get_extra_info(self):
        return self.extraInfo

    def _pack_data(self, actions, spaceDesc):
        dataContainer = pb.DataContainer()

        spaceType = spaceDesc.__class__

        if spaceType == spaces.Discrete:
            dataContainer.type = pb.Discrete
            discreteContainerPb = pb.DiscreteDataContainer()
            discreteContainerPb.data = actions
            dataContainer.data.Pack(discreteContainerPb)

        elif spaceType == spaces.Box:
            dataContainer.type = pb.Box
            boxContainerPb = pb.BoxDataContainer()
            shape = [len(actions)]
            boxContainerPb.shape.extend(shape)

            if spaceDesc.dtype in ['int', 'int8', 'int16', 'int32', 'int64']:
                boxContainerPb.dtype = pb.INT
                boxContainerPb.intData.extend(actions)

            elif spaceDesc.dtype in ['uint', 'uint8', 'uint16', 'uint32', 'uint64']:
                boxContainerPb.dtype = pb.UINT
                boxContainerPb.uintData.extend(actions)

            elif spaceDesc.dtype in ['float32']:
                boxContainerPb.dtype = pb.FLOAT
                boxContainerPb.floatData.extend(actions)

            # 'float' and 'double' are float64 in NumPy. They were matched as
            # FLOAT before, so a double action space reached C++ as a float
            # container.
            elif spaceDesc.dtype in ['float', 'float64', 'double']:
                boxContainerPb.dtype = pb.DOUBLE
                boxContainerPb.doubleData.extend(actions)

            else:
                boxContainerPb.dtype = pb.FLOAT
                boxContainerPb.floatData.extend(actions)

            dataContainer.data.Pack(boxContainerPb)

        elif spaceType == spaces.Tuple:
            dataContainer.type = pb.Tuple
            tupleDataPb = pb.TupleDataContainer()

            spaceList = list(self.action_space.spaces)
            subDataList = []
            for subAction, subActSpaceType in zip(actions, spaceList):
                subData = self._pack_data(subAction, subActSpaceType)
                subDataList.append(subData)

            tupleDataPb.element.extend(subDataList)
            dataContainer.data.Pack(tupleDataPb)

        elif spaceType == spaces.Dict:
            dataContainer.type = pb.Dict
            dictDataPb = pb.DictDataContainer()

            subDataList = []
            for sName, subAction in actions.items():
                subActSpaceType = self.action_space.spaces[sName]
                subData = self._pack_data(subAction, subActSpaceType)
                subData.name = sName
                subDataList.append(subData)

            dictDataPb.element.extend(subDataList)
            dataContainer.data.Pack(dictDataPb)

        return dataContainer

    def send_actions(self, actions):
        reply = pb.EnvActMsg()

        actionMsg = self._pack_data(actions, self.action_space)
        reply.actData.CopyFrom(actionMsg)

        replyMsg = reply.SerializeToString()
        assert len(replyMsg) <= py_binding.msg_buffer_size
        self.msgInterface.PySendBegin()
        self.msgInterface.GetPy2CppStruct().size = len(replyMsg)
        self.msgInterface.GetPy2CppStruct().get_buffer_full()[:len(replyMsg)] = replyMsg
        self.msgInterface.PySendEnd()
        self.newStateRx = False
        return True

    def get_state(self):
        obs = self.get_obs()
        reward = self.get_reward()
        done = self.is_game_over()
        # Gymnasium semantics: `terminated` is an end state of the task (the
        # C++ env reported game over); `truncated` is the time limit (the
        # simulation reached its stop time). A learner must keep bootstrapping
        # from the value of the last state in the second case.
        truncated = bool(done and self.gameOverReason == pb.EnvStateMsg.SimulationEnd)
        terminated = bool(done and not truncated)
        extraInfo = {"info": self.get_extra_info()}
        return obs, reward, terminated, truncated, extraInfo

    def __init__(self, targetName, ns3Path, ns3Settings=None, shmSize=32768,
                 expectedSchemaHash=None, seedSetting="RngRun"):
        """
        :param expectedSchemaHash: optional digest of the observation/action
            layout this agent was written for; a scenario with another layout
            fails the handshake.
        :param seedSetting: name of the ns-3 command-line setting that
            reset(seed=...) writes. The default is the ns-3 global RngRun.
        """
        with Ns3Env._lock:
            if Ns3Env._created:
                raise RuntimeError(
                    'ns3-ai: Only one Ns3Env instance allowed per process. '
                    'Call env.close() before creating a new one.')
            Ns3Env._created = True
        self.exp = Experiment(targetName, ns3Path, py_binding, shmSize=shmSize)
        self.ns3Settings = ns3Settings
        self.expectedSchemaHash = expectedSchemaHash
        self.seedSetting = seedSetting
        self.schema_hash = None

        self.newStateRx = False
        self.obsData = None
        self.reward = 0
        self.gameOver = False
        self.gameOverReason = None
        self.extraInfo = None

        self.msgInterface = self.exp.run(setting=self.ns3Settings, show_output=True)
        try:
            self.initialize_env()
        except RuntimeError:
            self.close()
            raise
        # get first observations
        self.rx_env_state()
        self.envDirty = False

    def step(self, actions):
        self.send_actions(actions)
        self.rx_env_state()
        self.envDirty = True
        return self.get_state()

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if not self.envDirty and seed is None:
            obs = self.get_obs()
            return obs, {}

        # A seed is carried to ns-3 as a command-line setting and kept for the
        # following episodes, as Gymnasium specifies for reset(seed=...).
        if seed is not None and self.seedSetting:
            self.ns3Settings = dict(self.ns3Settings or {})
            self.ns3Settings[self.seedSetting] = int(seed)

        # not using self.exp.kill() here in order for semaphores to reset to initial state
        if not self.gameOver:
            self.rx_env_state()
            self.send_close_command()

        self.msgInterface = None
        self.newStateRx = False
        self.obsData = None
        self.reward = 0
        self.gameOver = False
        self.gameOverReason = None
        self.extraInfo = None

        # Relaunch with the settings of the first episode. Without them every
        # episode after the first ran the C++ defaults of the scenario.
        self.msgInterface = self.exp.run(setting=self.ns3Settings, show_output=True)
        self.initialize_env()
        # get first observations
        self.rx_env_state()
        self.envDirty = False

        obs = self.get_obs()
        return obs, {}

    def render(self, mode='human'):
        return

    def get_random_action(self):
        act = self.action_space.sample()
        return act

    def close(self):
        """Clean up: kill ns-3 subprocess, release shared memory, reset singleton."""
        try:
            self.exp.kill()
            del self.exp
        except Exception:
            pass
        finally:
            with Ns3Env._lock:
                Ns3Env._created = False
