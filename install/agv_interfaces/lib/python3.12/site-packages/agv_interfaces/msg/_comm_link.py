# generated from rosidl_generator_py/resource/_idl.py.em
# with input from agv_interfaces:msg/CommLink.idl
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


class Metaclass_CommLink(type):
    """Metaclass of message 'CommLink'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'STATE_UNKNOWN': 0,
        'STATE_CONNECTED': 1,
        'STATE_DEGRADED': 2,
        'STATE_DISCONNECTED': 3,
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
                'agv_interfaces.msg.CommLink')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__comm_link
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__comm_link
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__comm_link
            cls._TYPE_SUPPORT = module.type_support_msg__msg__comm_link
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__comm_link

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'STATE_UNKNOWN': cls.__constants['STATE_UNKNOWN'],
            'STATE_CONNECTED': cls.__constants['STATE_CONNECTED'],
            'STATE_DEGRADED': cls.__constants['STATE_DEGRADED'],
            'STATE_DISCONNECTED': cls.__constants['STATE_DISCONNECTED'],
        }

    @property
    def STATE_UNKNOWN(self):
        """Message constant 'STATE_UNKNOWN'."""
        return Metaclass_CommLink.__constants['STATE_UNKNOWN']

    @property
    def STATE_CONNECTED(self):
        """Message constant 'STATE_CONNECTED'."""
        return Metaclass_CommLink.__constants['STATE_CONNECTED']

    @property
    def STATE_DEGRADED(self):
        """Message constant 'STATE_DEGRADED'."""
        return Metaclass_CommLink.__constants['STATE_DEGRADED']

    @property
    def STATE_DISCONNECTED(self):
        """Message constant 'STATE_DISCONNECTED'."""
        return Metaclass_CommLink.__constants['STATE_DISCONNECTED']


class CommLink(metaclass=Metaclass_CommLink):
    """
    Message class 'CommLink'.

    Constants:
      STATE_UNKNOWN
      STATE_CONNECTED
      STATE_DEGRADED
      STATE_DISCONNECTED
    """

    __slots__ = [
        '_name',
        '_protocol',
        '_state',
        '_last_rx_age_s',
        '_rx_count',
        '_tx_count',
        '_error_count',
        '_latency_ms',
        '_last_error_code',
        '_detail',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'name': 'string',
        'protocol': 'string',
        'state': 'uint8',
        'last_rx_age_s': 'float',
        'rx_count': 'uint64',
        'tx_count': 'uint64',
        'error_count': 'uint64',
        'latency_ms': 'float',
        'last_error_code': 'string',
        'detail': 'string',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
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
        self.name = kwargs.get('name', str())
        self.protocol = kwargs.get('protocol', str())
        self.state = kwargs.get('state', int())
        self.last_rx_age_s = kwargs.get('last_rx_age_s', float())
        self.rx_count = kwargs.get('rx_count', int())
        self.tx_count = kwargs.get('tx_count', int())
        self.error_count = kwargs.get('error_count', int())
        self.latency_ms = kwargs.get('latency_ms', float())
        self.last_error_code = kwargs.get('last_error_code', str())
        self.detail = kwargs.get('detail', str())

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
        if self.name != other.name:
            return False
        if self.protocol != other.protocol:
            return False
        if self.state != other.state:
            return False
        if self.last_rx_age_s != other.last_rx_age_s:
            return False
        if self.rx_count != other.rx_count:
            return False
        if self.tx_count != other.tx_count:
            return False
        if self.error_count != other.error_count:
            return False
        if self.latency_ms != other.latency_ms:
            return False
        if self.last_error_code != other.last_error_code:
            return False
        if self.detail != other.detail:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def name(self):
        """Message field 'name'."""
        return self._name

    @name.setter
    def name(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'name' field must be of type 'str'"
        self._name = value

    @builtins.property
    def protocol(self):
        """Message field 'protocol'."""
        return self._protocol

    @protocol.setter
    def protocol(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'protocol' field must be of type 'str'"
        self._protocol = value

    @builtins.property
    def state(self):
        """Message field 'state'."""
        return self._state

    @state.setter
    def state(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'state' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'state' field must be an unsigned integer in [0, 255]"
        self._state = value

    @builtins.property
    def last_rx_age_s(self):
        """Message field 'last_rx_age_s'."""
        return self._last_rx_age_s

    @last_rx_age_s.setter
    def last_rx_age_s(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'last_rx_age_s' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'last_rx_age_s' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._last_rx_age_s = value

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
            assert value >= 0 and value < 18446744073709551616, \
                "The 'rx_count' field must be an unsigned integer in [0, 18446744073709551615]"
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
            assert value >= 0 and value < 18446744073709551616, \
                "The 'tx_count' field must be an unsigned integer in [0, 18446744073709551615]"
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
            assert value >= 0 and value < 18446744073709551616, \
                "The 'error_count' field must be an unsigned integer in [0, 18446744073709551615]"
        self._error_count = value

    @builtins.property
    def latency_ms(self):
        """Message field 'latency_ms'."""
        return self._latency_ms

    @latency_ms.setter
    def latency_ms(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'latency_ms' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'latency_ms' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._latency_ms = value

    @builtins.property
    def last_error_code(self):
        """Message field 'last_error_code'."""
        return self._last_error_code

    @last_error_code.setter
    def last_error_code(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'last_error_code' field must be of type 'str'"
        self._last_error_code = value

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
