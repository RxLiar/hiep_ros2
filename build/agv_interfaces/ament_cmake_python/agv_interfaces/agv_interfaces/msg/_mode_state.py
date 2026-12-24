# generated from rosidl_generator_py/resource/_idl.py.em
# with input from agv_interfaces:msg/ModeState.idl
# generated code does not contain a copyright notice

# This is being done at the module level and not on the instance level to avoid looking
# for the same variable multiple times on each instance. This variable is not supposed to
# change during runtime so it makes sense to only look for it once.
from os import getenv

ros_python_check_fields = getenv('ROS_PYTHON_CHECK_FIELDS', default='')


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ModeState(type):
    """Metaclass of message 'ModeState'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'MODE_AUTO': 0,
        'MODE_MANUAL': 1,
        'MODE_MAINTENANCE': 2,
        'MODE_FAULT': 3,
        'MODE_ESTOP': 4,
        'AUTHORITY_NONE': 0,
        'AUTHORITY_LOCAL_HMI': 1,
        'AUTHORITY_ACS_AUTO': 2,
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
                'agv_interfaces.msg.ModeState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__mode_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__mode_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__mode_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__mode_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__mode_state

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'MODE_AUTO': cls.__constants['MODE_AUTO'],
            'MODE_MANUAL': cls.__constants['MODE_MANUAL'],
            'MODE_MAINTENANCE': cls.__constants['MODE_MAINTENANCE'],
            'MODE_FAULT': cls.__constants['MODE_FAULT'],
            'MODE_ESTOP': cls.__constants['MODE_ESTOP'],
            'AUTHORITY_NONE': cls.__constants['AUTHORITY_NONE'],
            'AUTHORITY_LOCAL_HMI': cls.__constants['AUTHORITY_LOCAL_HMI'],
            'AUTHORITY_ACS_AUTO': cls.__constants['AUTHORITY_ACS_AUTO'],
        }

    @property
    def MODE_AUTO(self):
        """Message constant 'MODE_AUTO'."""
        return Metaclass_ModeState.__constants['MODE_AUTO']

    @property
    def MODE_MANUAL(self):
        """Message constant 'MODE_MANUAL'."""
        return Metaclass_ModeState.__constants['MODE_MANUAL']

    @property
    def MODE_MAINTENANCE(self):
        """Message constant 'MODE_MAINTENANCE'."""
        return Metaclass_ModeState.__constants['MODE_MAINTENANCE']

    @property
    def MODE_FAULT(self):
        """Message constant 'MODE_FAULT'."""
        return Metaclass_ModeState.__constants['MODE_FAULT']

    @property
    def MODE_ESTOP(self):
        """Message constant 'MODE_ESTOP'."""
        return Metaclass_ModeState.__constants['MODE_ESTOP']

    @property
    def AUTHORITY_NONE(self):
        """Message constant 'AUTHORITY_NONE'."""
        return Metaclass_ModeState.__constants['AUTHORITY_NONE']

    @property
    def AUTHORITY_LOCAL_HMI(self):
        """Message constant 'AUTHORITY_LOCAL_HMI'."""
        return Metaclass_ModeState.__constants['AUTHORITY_LOCAL_HMI']

    @property
    def AUTHORITY_ACS_AUTO(self):
        """Message constant 'AUTHORITY_ACS_AUTO'."""
        return Metaclass_ModeState.__constants['AUTHORITY_ACS_AUTO']


class ModeState(metaclass=Metaclass_ModeState):
    """
    Message class 'ModeState'.

    Constants:
      MODE_AUTO
      MODE_MANUAL
      MODE_MAINTENANCE
      MODE_FAULT
      MODE_ESTOP
      AUTHORITY_NONE
      AUTHORITY_LOCAL_HMI
      AUTHORITY_ACS_AUTO
    """

    __slots__ = [
        '_header',
        '_mode',
        '_requested_mode',
        '_transition_allowed',
        '_reason',
        '_blocking_errors',
        '_dispatch_authority',
        '_authority_owner',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'mode': 'uint8',
        'requested_mode': 'uint8',
        'transition_allowed': 'boolean',
        'reason': 'string',
        'blocking_errors': 'sequence<string>',
        'dispatch_authority': 'uint8',
        'authority_owner': 'string',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.UnboundedString()),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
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
        self.mode = kwargs.get('mode', int())
        self.requested_mode = kwargs.get('requested_mode', int())
        self.transition_allowed = kwargs.get('transition_allowed', bool())
        self.reason = kwargs.get('reason', str())
        self.blocking_errors = kwargs.get('blocking_errors', [])
        self.dispatch_authority = kwargs.get('dispatch_authority', int())
        self.authority_owner = kwargs.get('authority_owner', str())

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
        if self.mode != other.mode:
            return False
        if self.requested_mode != other.requested_mode:
            return False
        if self.transition_allowed != other.transition_allowed:
            return False
        if self.reason != other.reason:
            return False
        if self.blocking_errors != other.blocking_errors:
            return False
        if self.dispatch_authority != other.dispatch_authority:
            return False
        if self.authority_owner != other.authority_owner:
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
    def mode(self):
        """Message field 'mode'."""
        return self._mode

    @mode.setter
    def mode(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'mode' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'mode' field must be an unsigned integer in [0, 255]"
        self._mode = value

    @builtins.property
    def requested_mode(self):
        """Message field 'requested_mode'."""
        return self._requested_mode

    @requested_mode.setter
    def requested_mode(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'requested_mode' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'requested_mode' field must be an unsigned integer in [0, 255]"
        self._requested_mode = value

    @builtins.property
    def transition_allowed(self):
        """Message field 'transition_allowed'."""
        return self._transition_allowed

    @transition_allowed.setter
    def transition_allowed(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'transition_allowed' field must be of type 'bool'"
        self._transition_allowed = value

    @builtins.property
    def reason(self):
        """Message field 'reason'."""
        return self._reason

    @reason.setter
    def reason(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'reason' field must be of type 'str'"
        self._reason = value

    @builtins.property
    def blocking_errors(self):
        """Message field 'blocking_errors'."""
        return self._blocking_errors

    @blocking_errors.setter
    def blocking_errors(self, value):
        if self._check_fields:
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
                 all(isinstance(v, str) for v in value) and
                 True), \
                "The 'blocking_errors' field must be a set or sequence and each value of type 'str'"
        self._blocking_errors = value

    @builtins.property
    def dispatch_authority(self):
        """Message field 'dispatch_authority'."""
        return self._dispatch_authority

    @dispatch_authority.setter
    def dispatch_authority(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'dispatch_authority' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'dispatch_authority' field must be an unsigned integer in [0, 255]"
        self._dispatch_authority = value

    @builtins.property
    def authority_owner(self):
        """Message field 'authority_owner'."""
        return self._authority_owner

    @authority_owner.setter
    def authority_owner(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'authority_owner' field must be of type 'str'"
        self._authority_owner = value
