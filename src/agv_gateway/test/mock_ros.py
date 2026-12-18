"""A tiny stand-in for rclpy and the message packages, so the ROS wrappers can be exercised without ROS.

Only what the AGV nodes use. `install()` puts fake modules into sys.modules; tests then build the node class and
drive it by calling the stored callbacks (node.subs[topic](msg), node.timers[i][1](), node.services[name](req, res)).
"""
import copy
import math
import sys
import types


def make(_cls_name, _consts=None, /, **fields):
    def __init__(self, **kw):
        for key, default in fields.items():
            setattr(self, key, default() if callable(default) else copy.copy(default))
        for key, value in kw.items():
            setattr(self, key, value)
    return type(_cls_name, (), {"__init__": __init__, **(_consts or {})})


Time = make("Time", sec=0, nanosec=0)
Header = make("Header", stamp=Time, frame_id="")
Vector3 = make("Vector3", x=0.0, y=0.0, z=0.0)
Quaternion = make("Quaternion", x=0.0, y=0.0, z=0.0, w=1.0)
Point = make("Point", x=0.0, y=0.0, z=0.0)
Twist = make("Twist", linear=Vector3, angular=Vector3)
Pose = make("Pose", position=Point, orientation=Quaternion)
PoseWithCovariance = make("PoseWithCovariance", pose=Pose, covariance=lambda: [0.0] * 36)
PoseWithCovarianceStamped = make("PoseWithCovarianceStamped", header=Header, pose=PoseWithCovariance)
TwistWithCovariance = make("TwistWithCovariance", twist=Twist)
Odometry = make("Odometry", header=Header, twist=TwistWithCovariance)
BatteryState = make("BatteryState", header=Header, voltage=float("nan"), current=float("nan"), percentage=float("nan"))
LaserScan = make("LaserScan", header=Header)
Bool = make("Bool", data=False)
String = make("String", data="")
ErrorEvent = make("ErrorEvent", dict(CLASS_WARNING=0, CLASS_STOP=1, CLASS_SAFETY=2, STATE_RAISED=0, STATE_CLEARED=1,
                                           STATE_ACKNOWLEDGED=2, STATE_WAITING_ACK=3, BLOCKS_AUTO=1, BLOCKS_MANUAL=2),
                  stamp=Time, code="", error_class=0, state=0, blocks=0, source="", detail="", trace_id="",
                  config_hash="", occurrences=0)
ActiveErrors = make("ActiveErrors", header=Header, errors=list)
CommLink = make("CommLink", dict(STATE_UNKNOWN=0, STATE_CONNECTED=1, STATE_DEGRADED=2, STATE_DISCONNECTED=3),
                name="", protocol="", state=0, last_rx_age_s=-1.0, rx_count=0, tx_count=0, error_count=0, latency_ms=-1.0,
                last_error_code="", detail="")
CommHealth = make("CommHealth", header=Header, links=list)
ConfigInfo = make("ConfigInfo", loaded_at=Time, schema_version="", model="", robot_name="", config_version="",
                  config_hash="", sources_verified=True, warnings=list)
WheelState = make("WheelState", header=Header, left_fault_code=0, right_fault_code=0, left_current_a=0.0, right_current_a=0.0)
ModeState = make("ModeState", dict(MODE_AUTO=0, MODE_MANUAL=1, MODE_MAINTENANCE=2, MODE_FAULT=3, MODE_ESTOP=4),
                 header=Header, mode=0, requested_mode=0, transition_allowed=True, reason="", blocking_errors=list)
Heartbeat = make("Heartbeat", dict(STATE_OK=0, STATE_DEGRADED=1, STATE_FAILING=2), header=Header, node="", state=0, detail="")
MapMetaData = make("MapMetaData", resolution=0.05, width=0, height=0, origin=Pose)
OccupancyGrid = make("OccupancyGrid", header=Header, info=MapMetaData, data=list)


def service(req_fields, res_fields):
    return type("Srv", (), {"Request": make("Request", **req_fields), "Response": make("Response", **res_fields)})


SetMode = service(dict(mode=0, requested_by=""), dict(accepted=False, reason=""))
SoftEstop = service(dict(engage=False, requested_by=""), dict(accepted=False, reason=""))
AcknowledgeError = service(dict(code="", operator_name=""), dict(accepted=False, reason=""))

MESSAGES = {"sensor_msgs/msg/LaserScan": LaserScan, "std_msgs/msg/String": String, "agv_interfaces/msg/Heartbeat": Heartbeat,
            "sensor_msgs/msg/Imu": make("Imu", header=Header), "sensor_msgs/msg/BatteryState": BatteryState}


class _Obj:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class _Pub:
    def __init__(self, topic):
        self.topic, self.sent = topic, []

    def publish(self, msg):
        self.sent.append(msg)


class _Logger:
    def __init__(self):
        self.lines = []

    def _add(self, level):
        return lambda msg, *a, **k: self.lines.append((level, str(msg)))

    def __getattr__(self, name):
        if name in ("info", "warning", "warn", "error", "debug"):
            return self._add(name)
        raise AttributeError(name)


class _Now:
    def __init__(self, seconds):
        self.nanoseconds = int(seconds * 1e9)

    def to_msg(self):
        return Time(sec=int(self.nanoseconds // 10**9), nanosec=int(self.nanoseconds % 10**9))


class _Clock:
    def now(self):
        return _Now(Node.sim_time)


class _Future:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, cb):
        cb(self)

    def result(self):
        return self._result


class _Client:
    def __init__(self, handler):
        self.handler = handler

    def wait_for_service(self, timeout_sec=0.0):
        return self.handler is not None

    def call_async(self, request):
        return _Future(self.handler(request))


class Node:
    sim_time = 0.0
    overrides: dict = {}
    service_handlers: dict = {}                 # service name -> callable(request) -> response ; absent = service not running

    def __init__(self, name):
        self.name, self.params = name, {}
        self.subs, self.pubs, self.timers, self.services = {}, {}, [], {}
        self._logger, self._clock = _Logger(), _Clock()

    def declare_parameter(self, name, default=None):
        self.params[name] = Node.overrides.get(name, default)
        return _Obj(value=self.params[name])

    def get_parameter(self, name):
        return _Obj(value=self.params[name])

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subs[topic] = callback

    def create_publisher(self, msg_type, topic, qos):
        self.pubs[topic] = _Pub(topic)
        return self.pubs[topic]

    def create_timer(self, period, callback):
        self.timers.append((period, callback))

    def create_client(self, srv_type, name):
        return _Client(Node.service_handlers.get(name))

    def create_service(self, srv_type, name, callback):
        self.services[name] = callback

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return self._clock

    def destroy_node(self):
        pass


class QoSProfile:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def install():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m

    mod("rclpy", init=lambda *a, **k: None, spin=lambda *a, **k: None, shutdown=lambda *a, **k: None)
    mod("rclpy.node", Node=Node)
    mod("rclpy.qos", QoSProfile=QoSProfile, ReliabilityPolicy=_Obj(RELIABLE="reliable", BEST_EFFORT="best_effort"),
        DurabilityPolicy=_Obj(TRANSIENT_LOCAL="transient_local", VOLATILE="volatile"))
    mod("rosidl_runtime_py"); mod("rosidl_runtime_py.utilities", get_message=lambda n: MESSAGES.get(n, make(n.split("/")[-1], header=Header)))
    mod("builtin_interfaces"); mod("builtin_interfaces.msg", Time=Time)
    mod("std_msgs"); mod("std_msgs.msg", Bool=Bool, String=String, Header=Header)
    mod("geometry_msgs"); mod("geometry_msgs.msg", Twist=Twist, PoseWithCovarianceStamped=PoseWithCovarianceStamped)
    mod("nav_msgs"); mod("nav_msgs.msg", Odometry=Odometry, OccupancyGrid=OccupancyGrid)
    mod("sensor_msgs"); mod("sensor_msgs.msg", BatteryState=BatteryState, LaserScan=LaserScan)
    mod("agv_interfaces")
    mod("agv_interfaces.msg", ErrorEvent=ErrorEvent, ActiveErrors=ActiveErrors, CommLink=CommLink, CommHealth=CommHealth,
        ConfigInfo=ConfigInfo, WheelState=WheelState, ModeState=ModeState, Heartbeat=Heartbeat)
    mod("agv_interfaces.srv", SetMode=SetMode, AcknowledgeError=AcknowledgeError, SoftEstop=SoftEstop)
