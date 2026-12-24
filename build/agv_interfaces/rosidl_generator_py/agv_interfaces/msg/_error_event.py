# generated from rosidl_generator_py/resource/_idl.py.em
# with input from agv_interfaces:msg/ErrorEvent.idl
# generated code does not contain a copyright notice

# This is being done at the module level and not on the instance level to avoid looking
# for the same variable multiple times on each instance. This variable is not supposed to
# change during runtime so it makes sense to only look for it once.
from os import getenv

ros_python_check_fields = getenv('ROS_PYTHON_CHECK_FIELDS', default='')


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ErrorEvent(type):
    """Metaclass of message 'ErrorEvent'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'CLASS_WARNING': 0,
        'CLASS_STOP': 1,
        'CLASS_SAFETY': 2,
        'STATE_RAISED': 0,
        'STATE_CLEARED': 1,
        'STATE_ACKNOWLEDGED': 2,
        'STATE_WAITING_ACK': 3,
        'BLOCKS_AUTO': 1,
        'BLOCKS_MANUAL': 2,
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
                'agv_interfaces.msg.ErrorEvent')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__error_event
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__error_event
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__error_event
            cls._TYPE_SUPPORT = module.type_support_msg__msg__error_event
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__error_event

            from builtin_interfaces.msg import Time
            if Time.__class__._TYPE_SUPPORT is None:
                Time.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'CLASS_WARNING': cls.__constants['CLASS_WARNING'],
            'CLASS_STOP': cls.__constants['CLASS_STOP'],
            'CLASS_SAFETY': cls.__constants['CLASS_SAFETY'],
            'STATE_RAISED': cls.__constants['STATE_RAISED'],
            'STATE_CLEARED': cls.__constants['STATE_CLEARED'],
            'STATE_ACKNOWLEDGED': cls.__constants['STATE_ACKNOWLEDGED'],
            'STATE_WAITING_ACK': cls.__constants['STATE_WAITING_ACK'],
            'BLOCKS_AUTO': cls.__constants['BLOCKS_AUTO'],
            'BLOCKS_MANUAL': cls.__constants['BLOCKS_MANUAL'],
        }

    @property
    def CLASS_WARNING(self):
        """Message constant 'CLASS_WARNING'."""
        return Metaclass_ErrorEvent.__constants['CLASS_WARNING']

    @property
    def CLASS_STOP(self):
        """Message constant 'CLASS_STOP'."""
        return Metaclass_ErrorEvent.__constants['CLASS_STOP']

    @property
    def CLASS_SAFETY(self):
        """Message constant 'CLASS_SAFETY'."""
        return Metaclass_ErrorEvent.__constants['CLASS_SAFETY']

    @property
    def STATE_RAISED(self):
        """Message constant 'STATE_RAISED'."""
        return Metaclass_ErrorEvent.__constants['STATE_RAISED']

    @property
    def STATE_CLEARED(self):
        """Message constant 'STATE_CLEARED'."""
        return Metaclass_ErrorEvent.__constants['STATE_CLEARED']

    @property
    def STATE_ACKNOWLEDGED(self):
        """Message constant 'STATE_ACKNOWLEDGED'."""
        return Metaclass_ErrorEvent.__constants['STATE_ACKNOWLEDGED']

    @property
    def STATE_WAITING_ACK(self):
        """Message constant 'STATE_WAITING_ACK'."""
        return Metaclass_ErrorEvent.__constants['STATE_WAITING_ACK']

    @property
    def BLOCKS_AUTO(self):
        """Message constant 'BLOCKS_AUTO'."""
        return Metaclass_ErrorEvent.__constants['BLOCKS_AUTO']

    @property
    def BLOCKS_MANUAL(self):
        """Message constant 'BLOCKS_MANUAL'."""
        return Metaclass_ErrorEvent.__constants['BLOCKS_MANUAL']


class ErrorEvent(metaclass=Metaclass_ErrorEvent):
    """
    Message class 'ErrorEvent'.

    Constants:
      CLASS_WARNING
      CLASS_STOP
      CLASS_SAFETY
      STATE_RAISED
      STATE_CLEARED
      STATE_ACKNOWLEDGED
      STATE_WAITING_ACK
      BLOCKS_AUTO
      BLOCKS_MANUAL
    """

    __slots__ = [
        '_stamp',
        '_code',
        '_error_class',
        '_state',
        '_blocks',
        '_source',
        '_detail',
        '_trace_id',
        '_config_hash',
        '_occurrences',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'stamp': 'builtin_interfaces/Time',
        'code': 'string',
        'error_class': 'uint8',
        'state': 'uint8',
        'blocks': 'uint8',
        'source': 'string',
        'detail': 'string',
        'trace_id': 'string',
        'config_hash': 'string',
        'occurrences': 'uint32',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['builtin_interfaces', 'msg'], 'Time'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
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
        from builtin_interfaces.msg import Time
        self.stamp = kwargs.get('stamp', Time())
        self.code = kwargs.get('code', str())
        self.error_class = kwargs.get('error_class', int())
        self.state = kwargs.get('state', int())
        self.blocks = kwargs.get('blocks', int())
        self.source = kwargs.get('source', str())
        self.detail = kwargs.get('detail', str())
        self.trace_id = kwargs.get('trace_id', str())
        self.config_hash = kwargs.get('config_hash', str())
        self.occurrences = kwargs.get('occurrences', int())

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
        if self.stamp != other.stamp:
            return False
        if self.code != other.code:
            return False
        if self.error_class != other.error_class:
            return False
        if self.state != other.state:
            return False
        if self.blocks != other.blocks:
            return False
        if self.source != other.source:
            return False
        if self.detail != other.detail:
            return False
        if self.trace_id != other.trace_id:
            return False
        if self.config_hash != other.config_hash:
            return False
        if self.occurrences != other.occurrences:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def stamp(self):
        """Message field 'stamp'."""
        return self._stamp

    @stamp.setter
    def stamp(self, value):
        if self._check_fields:
            from builtin_interfaces.msg import Time
            assert \
                isinstance(value, Time), \
                "The 'stamp' field must be a sub message of type 'Time'"
        self._stamp = value

    @builtins.property
    def code(self):
        """Message field 'code'."""
        return self._code

    @code.setter
    def code(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'code' field must be of type 'str'"
        self._code = value

    @builtins.property
    def error_class(self):
        """Message field 'error_class'."""
        return self._error_class

    @error_class.setter
    def error_class(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'error_class' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'error_class' field must be an unsigned integer in [0, 255]"
        self._error_class = value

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
    def blocks(self):
        """Message field 'blocks'."""
        return self._blocks

    @blocks.setter
    def blocks(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'blocks' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'blocks' field must be an unsigned integer in [0, 255]"
        self._blocks = value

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
    def trace_id(self):
        """Message field 'trace_id'."""
        return self._trace_id

    @trace_id.setter
    def trace_id(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'trace_id' field must be of type 'str'"
        self._trace_id = value

    @builtins.property
    def config_hash(self):
        """Message field 'config_hash'."""
        return self._config_hash

    @config_hash.setter
    def config_hash(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'config_hash' field must be of type 'str'"
        self._config_hash = value

    @builtins.property
    def occurrences(self):
        """Message field 'occurrences'."""
        return self._occurrences

    @occurrences.setter
    def occurrences(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'occurrences' field must be of type 'int'"
            assert value >= 0 and value < 4294967296, \
                "The 'occurrences' field must be an unsigned integer in [0, 4294967295]"
        self._occurrences = value
