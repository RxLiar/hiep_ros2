# generated from rosidl_generator_py/resource/_idl.py.em
# with input from agv_interfaces:msg/BmsState.idl
# generated code does not contain a copyright notice

# This is being done at the module level and not on the instance level to avoid looking
# for the same variable multiple times on each instance. This variable is not supposed to
# change during runtime so it makes sense to only look for it once.
from os import getenv

ros_python_check_fields = getenv('ROS_PYTHON_CHECK_FIELDS', default='')


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_BmsState(type):
    """Metaclass of message 'BmsState'."""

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
                'agv_interfaces.msg.BmsState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__bms_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__bms_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__bms_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__bms_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__bms_state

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


class BmsState(metaclass=Metaclass_BmsState):
    """Message class 'BmsState'."""

    __slots__ = [
        '_header',
        '_online',
        '_transport',
        '_detail',
        '_age_s',
        '_rx_count',
        '_tx_count',
        '_error_count',
        '_voltage_v',
        '_current_a',
        '_temperature_c',
        '_soc_pct',
        '_soh_pct',
        '_remaining_ah',
        '_remaining_wh',
        '_time_to_full_min',
        '_time_to_empty_min',
        '_cycles',
        '_charging',
        '_status_bits',
        '_part_number',
        '_cells',
        '_fw_version',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'online': 'boolean',
        'transport': 'string',
        'detail': 'string',
        'age_s': 'float',
        'rx_count': 'uint32',
        'tx_count': 'uint32',
        'error_count': 'uint32',
        'voltage_v': 'float',
        'current_a': 'float',
        'temperature_c': 'float',
        'soc_pct': 'int16',
        'soh_pct': 'int16',
        'remaining_ah': 'float',
        'remaining_wh': 'float',
        'time_to_full_min': 'int32',
        'time_to_empty_min': 'int32',
        'cycles': 'int32',
        'charging': 'boolean',
        'status_bits': 'uint16',
        'part_number': 'string',
        'cells': 'int16',
        'fw_version': 'int16',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint32'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.BasicType('int32'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint16'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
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
        self.transport = kwargs.get('transport', str())
        self.detail = kwargs.get('detail', str())
        self.age_s = kwargs.get('age_s', float())
        self.rx_count = kwargs.get('rx_count', int())
        self.tx_count = kwargs.get('tx_count', int())
        self.error_count = kwargs.get('error_count', int())
        self.voltage_v = kwargs.get('voltage_v', float())
        self.current_a = kwargs.get('current_a', float())
        self.temperature_c = kwargs.get('temperature_c', float())
        self.soc_pct = kwargs.get('soc_pct', int())
        self.soh_pct = kwargs.get('soh_pct', int())
        self.remaining_ah = kwargs.get('remaining_ah', float())
        self.remaining_wh = kwargs.get('remaining_wh', float())
        self.time_to_full_min = kwargs.get('time_to_full_min', int())
        self.time_to_empty_min = kwargs.get('time_to_empty_min', int())
        self.cycles = kwargs.get('cycles', int())
        self.charging = kwargs.get('charging', bool())
        self.status_bits = kwargs.get('status_bits', int())
        self.part_number = kwargs.get('part_number', str())
        self.cells = kwargs.get('cells', int())
        self.fw_version = kwargs.get('fw_version', int())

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
        if self.transport != other.transport:
            return False
        if self.detail != other.detail:
            return False
        if self.age_s != other.age_s:
            return False
        if self.rx_count != other.rx_count:
            return False
        if self.tx_count != other.tx_count:
            return False
        if self.error_count != other.error_count:
            return False
        if self.voltage_v != other.voltage_v:
            return False
        if self.current_a != other.current_a:
            return False
        if self.temperature_c != other.temperature_c:
            return False
        if self.soc_pct != other.soc_pct:
            return False
        if self.soh_pct != other.soh_pct:
            return False
        if self.remaining_ah != other.remaining_ah:
            return False
        if self.remaining_wh != other.remaining_wh:
            return False
        if self.time_to_full_min != other.time_to_full_min:
            return False
        if self.time_to_empty_min != other.time_to_empty_min:
            return False
        if self.cycles != other.cycles:
            return False
        if self.charging != other.charging:
            return False
        if self.status_bits != other.status_bits:
            return False
        if self.part_number != other.part_number:
            return False
        if self.cells != other.cells:
            return False
        if self.fw_version != other.fw_version:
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
    def transport(self):
        """Message field 'transport'."""
        return self._transport

    @transport.setter
    def transport(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'transport' field must be of type 'str'"
        self._transport = value

    @builtins.property
    def detail(self):
        """Message field 'detail'."""
        return self._detail

    @detail.setter
    def detail(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'detail' field must be of type 'str'"
        self._detail = value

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
    def error_count(self):
        """Message field 'error_count'."""
        return self._error_count

    @error_count.setter
    def error_count(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'error_count' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'error_count' field must be an unsigned integer in [0, 4294967295]"
        self._error_count = value

    @builtins.property
    def voltage_v(self):
        """Message field 'voltage_v'."""
        return self._voltage_v

    @voltage_v.setter
    def voltage_v(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'voltage_v' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'voltage_v' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._voltage_v = value

    @builtins.property
    def current_a(self):
        """Message field 'current_a'."""
        return self._current_a

    @current_a.setter
    def current_a(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'current_a' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'current_a' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._current_a = value

    @builtins.property
    def temperature_c(self):
        """Message field 'temperature_c'."""
        return self._temperature_c

    @temperature_c.setter
    def temperature_c(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'temperature_c' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'temperature_c' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._temperature_c = value

    @builtins.property
    def soc_pct(self):
        """Message field 'soc_pct'."""
        return self._soc_pct

    @soc_pct.setter
    def soc_pct(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'soc_pct' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'soc_pct' field must be an integer in [-32768, 32767]"
        self._soc_pct = value

    @builtins.property
    def soh_pct(self):
        """Message field 'soh_pct'."""
        return self._soh_pct

    @soh_pct.setter
    def soh_pct(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'soh_pct' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'soh_pct' field must be an integer in [-32768, 32767]"
        self._soh_pct = value

    @builtins.property
    def remaining_ah(self):
        """Message field 'remaining_ah'."""
        return self._remaining_ah

    @remaining_ah.setter
    def remaining_ah(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'remaining_ah' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'remaining_ah' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._remaining_ah = value

    @builtins.property
    def remaining_wh(self):
        """Message field 'remaining_wh'."""
        return self._remaining_wh

    @remaining_wh.setter
    def remaining_wh(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'remaining_wh' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'remaining_wh' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._remaining_wh = value

    @builtins.property
    def time_to_full_min(self):
        """Message field 'time_to_full_min'."""
        return self._time_to_full_min

    @time_to_full_min.setter
    def time_to_full_min(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'time_to_full_min' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'time_to_full_min' field must be an integer in [-2147483648, 2147483647]"
        self._time_to_full_min = value

    @builtins.property
    def time_to_empty_min(self):
        """Message field 'time_to_empty_min'."""
        return self._time_to_empty_min

    @time_to_empty_min.setter
    def time_to_empty_min(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'time_to_empty_min' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'time_to_empty_min' field must be an integer in [-2147483648, 2147483647]"
        self._time_to_empty_min = value

    @builtins.property
    def cycles(self):
        """Message field 'cycles'."""
        return self._cycles

    @cycles.setter
    def cycles(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'cycles' field must be of type 'int'"
            assert value >= -2147483648 and value < 2147483648, \
                "The 'cycles' field must be an integer in [-2147483648, 2147483647]"
        self._cycles = value

    @builtins.property
    def charging(self):
        """Message field 'charging'."""
        return self._charging

    @charging.setter
    def charging(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'charging' field must be of type 'bool'"
        self._charging = value

    @builtins.property
    def status_bits(self):
        """Message field 'status_bits'."""
        return self._status_bits

    @status_bits.setter
    def status_bits(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'status_bits' field must be of type 'int'"
            assert value >= 0 and value < 65536, \
                "The 'status_bits' field must be an unsigned integer in [0, 65535]"
        self._status_bits = value

    @builtins.property
    def part_number(self):
        """Message field 'part_number'."""
        return self._part_number

    @part_number.setter
    def part_number(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'part_number' field must be of type 'str'"
        self._part_number = value

    @builtins.property
    def cells(self):
        """Message field 'cells'."""
        return self._cells

    @cells.setter
    def cells(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'cells' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'cells' field must be an integer in [-32768, 32767]"
        self._cells = value

    @builtins.property
    def fw_version(self):
        """Message field 'fw_version'."""
        return self._fw_version

    @fw_version.setter
    def fw_version(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'fw_version' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'fw_version' field must be an integer in [-32768, 32767]"
        self._fw_version = value
