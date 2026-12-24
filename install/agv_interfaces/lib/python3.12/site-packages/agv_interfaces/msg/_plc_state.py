# generated from rosidl_generator_py/resource/_idl.py.em
# with input from agv_interfaces:msg/PlcState.idl
# generated code does not contain a copyright notice

# This is being done at the module level and not on the instance level to avoid looking
# for the same variable multiple times on each instance. This variable is not supposed to
# change during runtime so it makes sense to only look for it once.
from os import getenv

ros_python_check_fields = getenv('ROS_PYTHON_CHECK_FIELDS', default='')


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

# Member 'conveyor_mode'
import numpy  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_PlcState(type):
    """Metaclass of message 'PlcState'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('agv_interfaces')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'agv_interfaces.msg.PlcState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__plc_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__plc_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__plc_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__plc_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__plc_state

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class PlcState(metaclass=Metaclass_PlcState):
    """Message class 'PlcState'."""

    __slots__ = [
        '_header',
        '_online',
        '_port',
        '_firmware',
        '_uptime_ms',
        '_age_s',
        '_rtt_ms',
        '_rx_count',
        '_tx_count',
        '_crc_errors_host',
        '_crc_errors_plc',
        '_nack_count',
        '_retry_count',
        '_dropped_count',
        '_estop',
        '_stop_button',
        '_start_button',
        '_bumper_left',
        '_bumper_right',
        '_charge_contact',
        '_relay_fault',
        '_horn',
        '_sensor_mask',
        '_cargo_mask',
        '_running_mask',
        '_fault_mask',
        '_conveyor_mode',
        '_tower_light_mask',
        '_raw_valid',
        '_x_mask',
        '_y_mask',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'online': 'boolean',
        'port': 'string',
        'firmware': 'string',
        'uptime_ms': 'uint32',
        'age_s': 'float',
        'rtt_ms': 'float',
        'rx_count': 'uint32',
        'tx_count': 'uint32',
        'crc_errors_host': 'uint32',
        'crc_errors_plc': 'uint32',
        'nack_count': 'uint32',
        'retry_count': 'uint32',
        'dropped_count': 'uint32',
        'estop': 'boolean',
        'stop_button': 'boolean',
        'start_button': 'boolean',
        'bumper_left': 'boolean',
        'bumper_right': 'boolean',
        'charge_contact': 'boolean',
        'relay_fault': 'boolean',
        'horn': 'boolean',
        'sensor_mask': 'uint8',
        'cargo_mask': 'uint8',
        'running_mask': 'uint8',
        'fault_mask': 'uint8',
        'conveyor_mode': 'uint8[4]',
        'tower_light_mask': 'uint8',
        'raw_valid': 'boolean',
        'x_mask': 'uint32',
        'y_mask': 'uint32',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.Array(rosidl_parser.definition.BasicType('uint8'), 4),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        if 'check_fields' in kwargs:
            self._check_fields = kwargs['check_fields']
        else:
            self._check_fields = ros_python_check_fields == '1'
        if self._check_fields:
            assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
                'Invalid arguments passed to constructor: %s' % \
                ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.online = kwargs.get('online', bool())
        self.port = kwargs.get('port', str())
        self.firmware = kwargs.get('firmware', str())
        self.uptime_ms = kwargs.get('uptime_ms', int())
        self.age_s = kwargs.get('age_s', float())
        self.rtt_ms = kwargs.get('rtt_ms', float())
        self.rx_count = kwargs.get('rx_count', int())
        self.tx_count = kwargs.get('tx_count', int())
        self.crc_errors_host = kwargs.get('crc_errors_host', int())
        self.crc_errors_plc = kwargs.get('crc_errors_plc', int())
        self.nack_count = kwargs.get('nack_count', int())
        self.retry_count = kwargs.get('retry_count', int())
        self.dropped_count = kwargs.get('dropped_count', int())
        self.estop = kwargs.get('estop', bool())
        self.stop_button = kwargs.get('stop_button', bool())
        self.start_button = kwargs.get('start_button', bool())
        self.bumper_left = kwargs.get('bumper_left', bool())
        self.bumper_right = kwargs.get('bumper_right', bool())
        self.charge_contact = kwargs.get('charge_contact', bool())
        self.relay_fault = kwargs.get('relay_fault', bool())
        self.horn = kwargs.get('horn', bool())
        self.sensor_mask = kwargs.get('sensor_mask', int())
        self.cargo_mask = kwargs.get('cargo_mask', int())
        self.running_mask = kwargs.get('running_mask', int())
        self.fault_mask = kwargs.get('fault_mask', int())
        if 'conveyor_mode' not in kwargs:
            self.conveyor_mode = numpy.zeros(4, dtype=numpy.uint8)
        else:
            self.conveyor_mode = kwargs.get('conveyor_mode')
        self.tower_light_mask = kwargs.get('tower_light_mask', int())
        self.raw_valid = kwargs.get('raw_valid', bool())
        self.x_mask = kwargs.get('x_mask', int())
        self.y_mask = kwargs.get('y_mask', int())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.get_fields_and_field_types().keys(), self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    if self._check_fields:
                        assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.header != other.header:
            return False
        if self.online != other.online:
            return False
        if self.port != other.port:
            return False
        if self.firmware != other.firmware:
            return False
        if self.uptime_ms != other.uptime_ms:
            return False
        if self.age_s != other.age_s:
            return False
        if self.rtt_ms != other.rtt_ms:
            return False
        if self.rx_count != other.rx_count:
            return False
        if self.tx_count != other.tx_count:
            return False
        if self.crc_errors_host != other.crc_errors_host:
            return False
        if self.crc_errors_plc != other.crc_errors_plc:
            return False
        if self.nack_count != other.nack_count:
            return False
        if self.retry_count != other.retry_count:
            return False
        if self.dropped_count != other.dropped_count:
            return False
        if self.estop != other.estop:
            return False
        if self.stop_button != other.stop_button:
            return False
        if self.start_button != other.start_button:
            return False
        if self.bumper_left != other.bumper_left:
            return False
        if self.bumper_right != other.bumper_right:
            return False
        if self.charge_contact != other.charge_contact:
            return False
        if self.relay_fault != other.relay_fault:
            return False
        if self.horn != other.horn:
            return False
        if self.sensor_mask != other.sensor_mask:
            return False
        if self.cargo_mask != other.cargo_mask:
            return False
        if self.running_mask != other.running_mask:
            return False
        if self.fault_mask != other.fault_mask:
            return False
        if any(self.conveyor_mode != other.conveyor_mode):
            return False
        if self.tower_light_mask != other.tower_light_mask:
            return False
        if self.raw_valid != other.raw_valid:
            return False
        if self.x_mask != other.x_mask:
            return False
        if self.y_mask != other.y_mask:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def header(self):
        """Message field 'header'."""
        return self._header

    @header.setter
    def header(self, value):
        if self._check_fields:
            from std_msgs.msg import Header
            assert \
                isinstance(value, Header), \
                "The 'header' field must be a sub message of type 'Header'"
        self._header = value

    @builtins.property
    def online(self):
        """Message field 'online'."""
        return self._online

    @online.setter
    def online(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'online' field must be of type 'bool'"
        self._online = value

    @builtins.property
    def port(self):
        """Message field 'port'."""
        return self._port

    @port.setter
    def port(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'port' field must be of type 'str'"
        self._port = value

    @builtins.property
    def firmware(self):
        """Message field 'firmware'."""
        return self._firmware

    @firmware.setter
    def firmware(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'firmware' field must be of type 'str'"
        self._firmware = value

    @builtins.property
    def uptime_ms(self):
        """Message field 'uptime_ms'."""
        return self._uptime_ms

    @uptime_ms.setter
    def uptime_ms(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'uptime_ms' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'uptime_ms' field must be an unsigned integer in [0, 4294967295]"
        self._uptime_ms = value

    @builtins.property
    def age_s(self):
        """Message field 'age_s'."""
        return self._age_s

    @age_s.setter
    def age_s(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'age_s' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'age_s' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._age_s = value

    @builtins.property
    def rtt_ms(self):
        """Message field 'rtt_ms'."""
        return self._rtt_ms

    @rtt_ms.setter
    def rtt_ms(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'rtt_ms' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'rtt_ms' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._rtt_ms = value

    @builtins.property
    def rx_count(self):
        """Message field 'rx_count'."""
        return self._rx_count

    @rx_count.setter
    def rx_count(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'rx_count' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'rx_count' field must be an unsigned integer in [0, 4294967295]"
        self._rx_count = value

    @builtins.property
    def tx_count(self):
        """Message field 'tx_count'."""
        return self._tx_count

    @tx_count.setter
    def tx_count(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'tx_count' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'tx_count' field must be an unsigned integer in [0, 4294967295]"
        self._tx_count = value

    @builtins.property
    def crc_errors_host(self):
        """Message field 'crc_errors_host'."""
        return self._crc_errors_host

    @crc_errors_host.setter
    def crc_errors_host(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'crc_errors_host' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'crc_errors_host' field must be an unsigned integer in [0, 4294967295]"
        self._crc_errors_host = value

    @builtins.property
    def crc_errors_plc(self):
        """Message field 'crc_errors_plc'."""
        return self._crc_errors_plc

    @crc_errors_plc.setter
    def crc_errors_plc(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'crc_errors_plc' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'crc_errors_plc' field must be an unsigned integer in [0, 4294967295]"
        self._crc_errors_plc = value

    @builtins.property
    def nack_count(self):
        """Message field 'nack_count'."""
        return self._nack_count

    @nack_count.setter
    def nack_count(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'nack_count' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'nack_count' field must be an unsigned integer in [0, 4294967295]"
        self._nack_count = value

    @builtins.property
    def retry_count(self):
        """Message field 'retry_count'."""
        return self._retry_count

    @retry_count.setter
    def retry_count(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'retry_count' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'retry_count' field must be an unsigned integer in [0, 4294967295]"
        self._retry_count = value

    @builtins.property
    def dropped_count(self):
        """Message field 'dropped_count'."""
        return self._dropped_count

    @dropped_count.setter
    def dropped_count(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'dropped_count' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'dropped_count' field must be an unsigned integer in [0, 4294967295]"
        self._dropped_count = value

    @builtins.property
    def estop(self):
        """Message field 'estop'."""
        return self._estop

    @estop.setter
    def estop(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'estop' field must be of type 'bool'"
        self._estop = value

    @builtins.property
    def stop_button(self):
        """Message field 'stop_button'."""
        return self._stop_button

    @stop_button.setter
    def stop_button(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'stop_button' field must be of type 'bool'"
        self._stop_button = value

    @builtins.property
    def start_button(self):
        """Message field 'start_button'."""
        return self._start_button

    @start_button.setter
    def start_button(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'start_button' field must be of type 'bool'"
        self._start_button = value

    @builtins.property
    def bumper_left(self):
        """Message field 'bumper_left'."""
        return self._bumper_left

    @bumper_left.setter
    def bumper_left(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'bumper_left' field must be of type 'bool'"
        self._bumper_left = value

    @builtins.property
    def bumper_right(self):
        """Message field 'bumper_right'."""
        return self._bumper_right

    @bumper_right.setter
    def bumper_right(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'bumper_right' field must be of type 'bool'"
        self._bumper_right = value

    @builtins.property
    def charge_contact(self):
        """Message field 'charge_contact'."""
        return self._charge_contact

    @charge_contact.setter
    def charge_contact(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'charge_contact' field must be of type 'bool'"
        self._charge_contact = value

    @builtins.property
    def relay_fault(self):
        """Message field 'relay_fault'."""
        return self._relay_fault

    @relay_fault.setter
    def relay_fault(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'relay_fault' field must be of type 'bool'"
        self._relay_fault = value

    @builtins.property
    def horn(self):
        """Message field 'horn'."""
        return self._horn

    @horn.setter
    def horn(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'horn' field must be of type 'bool'"
        self._horn = value

    @builtins.property
    def sensor_mask(self):
        """Message field 'sensor_mask'."""
        return self._sensor_mask

    @sensor_mask.setter
    def sensor_mask(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'sensor_mask' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'sensor_mask' field must be an unsigned integer in [0, 255]"
        self._sensor_mask = value

    @builtins.property
    def cargo_mask(self):
        """Message field 'cargo_mask'."""
        return self._cargo_mask

    @cargo_mask.setter
    def cargo_mask(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'cargo_mask' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'cargo_mask' field must be an unsigned integer in [0, 255]"
        self._cargo_mask = value

    @builtins.property
    def running_mask(self):
        """Message field 'running_mask'."""
        return self._running_mask

    @running_mask.setter
    def running_mask(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'running_mask' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'running_mask' field must be an unsigned integer in [0, 255]"
        self._running_mask = value

    @builtins.property
    def fault_mask(self):
        """Message field 'fault_mask'."""
        return self._fault_mask

    @fault_mask.setter
    def fault_mask(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'fault_mask' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'fault_mask' field must be an unsigned integer in [0, 255]"
        self._fault_mask = value

    @builtins.property
    def conveyor_mode(self):
        """Message field 'conveyor_mode'."""
        return self._conveyor_mode

    @conveyor_mode.setter
    def conveyor_mode(self, value):
        if self._check_fields:
            if isinstance(value, numpy.ndarray):
                assert value.dtype == numpy.uint8, \
                    "The 'conveyor_mode' numpy.ndarray() must have the dtype of 'numpy.uint8'"
                assert value.size == 4, \
                    "The 'conveyor_mode' numpy.ndarray() must have a size of 4"
                self._conveyor_mode = value
                return
            from collections.abc import Sequence
            from collections.abc import Set
            from collections import UserList
            from collections import UserString
            assert \
                ((isinstance(value, Sequence) or
                  isinstance(value, Set) or
                  isinstance(value, UserList)) and
                 not isinstance(value, str) and
                 not isinstance(value, UserString) and
                 len(value) == 4 and
                 all(isinstance(v, int) for v in value) and
                 all(val >= 0 and val < 256 for val in value)), \
                "The 'conveyor_mode' field must be a set or sequence with length 4 and each value of type 'int' and each unsigned integer in [0, 255]"
        self._conveyor_mode = numpy.array(value, dtype=numpy.uint8)

    @builtins.property
    def tower_light_mask(self):
        """Message field 'tower_light_mask'."""
        return self._tower_light_mask

    @tower_light_mask.setter
    def tower_light_mask(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'tower_light_mask' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'tower_light_mask' field must be an unsigned integer in [0, 255]"
        self._tower_light_mask = value

    @builtins.property
    def raw_valid(self):
        """Message field 'raw_valid'."""
        return self._raw_valid

    @raw_valid.setter
    def raw_valid(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'raw_valid' field must be of type 'bool'"
        self._raw_valid = value

    @builtins.property
    def x_mask(self):
        """Message field 'x_mask'."""
        return self._x_mask

    @x_mask.setter
    def x_mask(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'x_mask' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'x_mask' field must be an unsigned integer in [0, 4294967295]"
        self._x_mask = value

    @builtins.property
    def y_mask(self):
        """Message field 'y_mask'."""
        return self._y_mask

    @y_mask.setter
    def y_mask(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'y_mask' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'y_mask' field must be an unsigned integer in [0, 4294967295]"
        self._y_mask = value
