"""Mock rclpy + message packages đủ để chạy ExecutiveNode không cần ROS. Test gọi callback đã lưu trực tiếp."""
import copy, sys, types


def make(_n, _consts=None, /, **fields):
    def __init__(self, **kw):
        for k, d in fields.items():
            setattr(self, k, d() if callable(d) else copy.copy(d))
        for k, v in kw.items():
            setattr(self, k, v)
    return type(_n, (), {"__init__": __init__, **(_consts or {})})


Time = make("Time", sec=0, nanosec=0)
Header = make("Header", stamp=Time, frame_id="")
String = make("String", data="")
Heartbeat = make("Heartbeat", dict(STATE_OK=0, STATE_DEGRADED=1, STATE_FAILING=2), header=Header, node="", state=0, detail="")
ModeState = make("ModeState", dict(MODE_AUTO=0, MODE_MANUAL=1, MODE_MAINTENANCE=2, MODE_FAULT=3, MODE_ESTOP=4,
                                   AUTHORITY_NONE=0, AUTHORITY_LOCAL_HMI=1, AUTHORITY_ACS_AUTO=2),
                 header=Header, mode=1, dispatch_authority=1)
MissionState = make("MissionState", dict(STATE_IDLE=0, STATE_EXECUTING=1, STATE_PAUSED=2, STATE_WAITING_TRANSFER=3,
                                         STATE_CHARGING=4, STATE_COMPLETED=5, STATE_FAILED=6, STATE_CANCELLED=7,
                                         STATE_WAITING_CONFIRM=8),
                    header=Header, order_id="", order_type="", source="", state=0, current_step_index=0, total_steps=0,
                    current_station="", progress_pct=0.0, error_code="", detail="")
PoseStamped = make("PoseStamped")
BatteryState = make("BatteryState", percentage=float("nan"), current=float("nan"), voltage=0.0)
_Pos = make("Pos", x=0.0, y=0.0)
_Ori = make("Ori", x=0.0, y=0.0, z=0.0, w=1.0)
_PoseIn = make("PoseIn", position=_Pos, orientation=_Ori)
_PoseCov = make("PoseCov", pose=_PoseIn, covariance=[0.0] * 36)
PoseWithCovarianceStamped = make("PoseWithCovarianceStamped", header=Header, pose=_PoseCov)
PlcIoState = make("PlcIoState", online=True, sensor_mask=0, pio_in_mask=0, pio_out_mask=0)
SpeedLimit = make("SpeedLimit", percentage=False, speed_limit=0.0)


def _srv(name):
    req = make(name + "Request", authority=0, requested_by="", mode=0, engage=False, code="", operator_name="",
               order_id="", station_id="", action="", pallet_id="", timeout_s=0.0)
    return type(name, (), {"Request": req})


class _Obj:
    def __init__(self, **kw): self.__dict__.update(kw)


class _Pub:
    def __init__(self, topic): self.topic, self.sent = topic, []
    def publish(self, m): self.sent.append(m)


class _Cli:
    def __init__(self, name): self.name, self.calls, self.ready = name, [], True
    def service_is_ready(self): return self.ready
    def call_async(self, req): self.calls.append(req)


class _Logger:
    def __init__(self): self.lines = []
    def __getattr__(self, n):
        if n in ("info", "warning", "warn", "error", "debug"):
            return lambda msg, *a, **k: self.lines.append((n, str(msg)))
        raise AttributeError(n)


class _Now:
    def to_msg(self): return Time()


class _Clock:
    def now(self): return _Now()


class Node:
    overrides = {}
    def __init__(self, name):
        self.params, self.subs, self.pubs, self.timers, self.clients = {}, {}, {}, [], {}
        self._logger, self._clock = _Logger(), _Clock()
    def declare_parameter(self, n, d=None): self.params[n] = Node.overrides.get(n, d)
    def get_parameter(self, n): return _Obj(value=self.params[n])
    def create_subscription(self, t, topic, cb, qos): self.subs[topic] = cb
    def create_publisher(self, t, topic, qos): self.pubs[topic] = _Pub(topic); return self.pubs[topic]
    def create_timer(self, p, cb): self.timers.append((p, cb))
    def create_client(self, t, name): self.clients[name] = _Cli(name); return self.clients[name]
    def get_logger(self): return self._logger
    def get_clock(self): return self._clock
    def destroy_node(self): pass


class ActionClient:
    def __init__(self, *a, **k): pass


def install():
    def mod(name, **attrs):
        m = types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name] = m; return m
    mod("rclpy", init=lambda *a, **k: None, spin=lambda *a, **k: None, shutdown=lambda *a, **k: None, ok=lambda: True)
    mod("rclpy.node", Node=Node)
    mod("rclpy.action", ActionClient=ActionClient)
    mod("rclpy.qos", QoSProfile=lambda **k: _Obj(**k), ReliabilityPolicy=_Obj(RELIABLE=1, BEST_EFFORT=2), DurabilityPolicy=_Obj(TRANSIENT_LOCAL=1))
    mod("std_msgs"); mod("std_msgs.msg", String=String)
    mod("geometry_msgs"); mod("geometry_msgs.msg", PoseStamped=PoseStamped, PoseWithCovarianceStamped=PoseWithCovarianceStamped)
    mod("sensor_msgs"); mod("sensor_msgs.msg", BatteryState=BatteryState)
    mod("nav2_msgs"); mod("nav2_msgs.msg", SpeedLimit=SpeedLimit)       # nav2_msgs.action vắng -> NavigateToPose=None (sim)
    mod("agv_interfaces"); mod("agv_interfaces.msg", Heartbeat=Heartbeat, MissionState=MissionState, ModeState=ModeState, PlcIoState=PlcIoState)
    mod("agv_interfaces.srv", AcknowledgeError=_srv("AcknowledgeError"), SetAuthority=_srv("SetAuthority"),
        SetMode=_srv("SetMode"), SoftEstop=_srv("SoftEstop"), TransferCommand=_srv("TransferCommand"))
