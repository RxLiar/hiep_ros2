# generated from rosidl_generator_py/resource/_idl.py.em
# with input from agv_interfaces:msg/MissionState.idl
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


class Metaclass_MissionState(type):
    """Metaclass of message 'MissionState'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'STATE_IDLE': 0,
        'STATE_EXECUTING': 1,
        'STATE_PAUSED': 2,
        'STATE_WAITING_TRANSFER': 3,
        'STATE_CHARGING': 4,
        'STATE_COMPLETED': 5,
        'STATE_FAILED': 6,
        'STATE_CANCELLED': 7,
        'STATE_WAITING_CONFIRM': 8,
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
                'agv_interfaces.msg.MissionState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__mission_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__mission_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__mission_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__mission_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__mission_state

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'STATE_IDLE': cls.__constants['STATE_IDLE'],
            'STATE_EXECUTING': cls.__constants['STATE_EXECUTING'],
            'STATE_PAUSED': cls.__constants['STATE_PAUSED'],
            'STATE_WAITING_TRANSFER': cls.__constants['STATE_WAITING_TRANSFER'],
            'STATE_CHARGING': cls.__constants['STATE_CHARGING'],
            'STATE_COMPLETED': cls.__constants['STATE_COMPLETED'],
            'STATE_FAILED': cls.__constants['STATE_FAILED'],
            'STATE_CANCELLED': cls.__constants['STATE_CANCELLED'],
            'STATE_WAITING_CONFIRM': cls.__constants['STATE_WAITING_CONFIRM'],
        }

    @property
    def STATE_IDLE(self):
        """Message constant 'STATE_IDLE'."""
        return Metaclass_MissionState.__constants['STATE_IDLE']

    @property
    def STATE_EXECUTING(self):
        """Message constant 'STATE_EXECUTING'."""
        return Metaclass_MissionState.__constants['STATE_EXECUTING']

    @property
    def STATE_PAUSED(self):
        """Message constant 'STATE_PAUSED'."""
        return Metaclass_MissionState.__constants['STATE_PAUSED']

    @property
    def STATE_WAITING_TRANSFER(self):
        """Message constant 'STATE_WAITING_TRANSFER'."""
        return Metaclass_MissionState.__constants['STATE_WAITING_TRANSFER']

    @property
    def STATE_CHARGING(self):
        """Message constant 'STATE_CHARGING'."""
        return Metaclass_MissionState.__constants['STATE_CHARGING']

    @property
    def STATE_COMPLETED(self):
        """Message constant 'STATE_COMPLETED'."""
        return Metaclass_MissionState.__constants['STATE_COMPLETED']

    @property
    def STATE_FAILED(self):
        """Message constant 'STATE_FAILED'."""
        return Metaclass_MissionState.__constants['STATE_FAILED']

    @property
    def STATE_CANCELLED(self):
        """Message constant 'STATE_CANCELLED'."""
        return Metaclass_MissionState.__constants['STATE_CANCELLED']

    @property
    def STATE_WAITING_CONFIRM(self):
        """Message constant 'STATE_WAITING_CONFIRM'."""
        return Metaclass_MissionState.__constants['STATE_WAITING_CONFIRM']


class MissionState(metaclass=Metaclass_MissionState):
    """
    Message class 'MissionState'.

    Constants:
      STATE_IDLE
      STATE_EXECUTING
      STATE_PAUSED
      STATE_WAITING_TRANSFER
      STATE_CHARGING
      STATE_COMPLETED
      STATE_FAILED
      STATE_CANCELLED
      STATE_WAITING_CONFIRM
    """

    __slots__ = [
        '_header',
        '_order_id',
        '_order_type',
        '_source',
        '_state',
        '_current_step_index',
        '_total_steps',
        '_current_station',
        '_progress_pct',
        '_error_code',
        '_detail',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'order_id': 'string',
        'order_type': 'string',
        'source': 'string',
        'state': 'uint8',
        'current_step_index': 'uint16',
        'total_steps': 'uint16',
        'current_station': 'string',
        'progress_pct': 'float',
        'error_code': 'string',
        'detail': 'string',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint16'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint16'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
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
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.order_id = kwargs.get('order_id', str())
        self.order_type = kwargs.get('order_type', str())
        self.source = kwargs.get('source', str())
        self.state = kwargs.get('state', int())
        self.current_step_index = kwargs.get('current_step_index', int())
        self.total_steps = kwargs.get('total_steps', int())
        self.current_station = kwargs.get('current_station', str())
        self.progress_pct = kwargs.get('progress_pct', float())
        self.error_code = kwargs.get('error_code', str())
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
        if self.header != other.header:
            return False
        if self.order_id != other.order_id:
            return False
        if self.order_type != other.order_type:
            return False
        if self.source != other.source:
            return False
        if self.state != other.state:
            return False
        if self.current_step_index != other.current_step_index:
            return False
        if self.total_steps != other.total_steps:
            return False
        if self.current_station != other.current_station:
            return False
        if self.progress_pct != other.progress_pct:
            return False
        if self.error_code != other.error_code:
            return False
        if self.detail != other.detail:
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
    def order_id(self):
        """Message field 'order_id'."""
        return self._order_id

    @order_id.setter
    def order_id(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'order_id' field must be of type 'str'"
        self._order_id = value

    @builtins.property
    def order_type(self):
        """Message field 'order_type'."""
        return self._order_type

    @order_type.setter
    def order_type(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'order_type' field must be of type 'str'"
        self._order_type = value

    @builtins.property
    def source(self):
        """Message field 'source'."""
        return self._source

    @source.setter
    def source(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'source' field must be of type 'str'"
        self._source = value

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
    def current_step_index(self):
        """Message field 'current_step_index'."""
        return self._current_step_index

    @current_step_index.setter
    def current_step_index(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'current_step_index' field must be of type 'int'"
            assert value >= 0 and value < 65536, \
                "The 'current_step_index' field must be an unsigned integer in [0, 65535]"
        self._current_step_index = value

    @builtins.property
    def total_steps(self):
        """Message field 'total_steps'."""
        return self._total_steps

    @total_steps.setter
    def total_steps(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'total_steps' field must be of type 'int'"
            assert value >= 0 and value < 65536, \
                "The 'total_steps' field must be an unsigned integer in [0, 65535]"
        self._total_steps = value

    @builtins.property
    def current_station(self):
        """Message field 'current_station'."""
        return self._current_station

    @current_station.setter
    def current_station(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'current_station' field must be of type 'str'"
        self._current_station = value

    @builtins.property
    def progress_pct(self):
        """Message field 'progress_pct'."""
        return self._progress_pct

    @progress_pct.setter
    def progress_pct(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'progress_pct' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'progress_pct' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._progress_pct = value

    @builtins.property
    def error_code(self):
        """Message field 'error_code'."""
        return self._error_code

    @error_code.setter
    def error_code(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'error_code' field must be of type 'str'"
        self._error_code = value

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
