# generated from rosidl_generator_py/resource/_idl.py.em
# with input from agv_interfaces:msg/WheelState.idl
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


class Metaclass_WheelState(type):
    """Metaclass of message 'WheelState'."""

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
                'agv_interfaces.msg.WheelState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__wheel_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__wheel_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__wheel_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__wheel_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__wheel_state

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


class WheelState(metaclass=Metaclass_WheelState):
    """Message class 'WheelState'."""

    __slots__ = [
        '_header',
        '_left_position_rad',
        '_right_position_rad',
        '_left_velocity_rad_s',
        '_right_velocity_rad_s',
        '_left_current_a',
        '_right_current_a',
        '_left_temperature_c',
        '_right_temperature_c',
        '_left_fault_code',
        '_right_fault_code',
        '_enabled',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'left_position_rad': 'double',
        'right_position_rad': 'double',
        'left_velocity_rad_s': 'double',
        'right_velocity_rad_s': 'double',
        'left_current_a': 'float',
        'right_current_a': 'float',
        'left_temperature_c': 'float',
        'right_temperature_c': 'float',
        'left_fault_code': 'uint16',
        'right_fault_code': 'uint16',
        'enabled': 'boolean',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint16'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint16'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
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
        self.left_position_rad = kwargs.get('left_position_rad', float())
        self.right_position_rad = kwargs.get('right_position_rad', float())
        self.left_velocity_rad_s = kwargs.get('left_velocity_rad_s', float())
        self.right_velocity_rad_s = kwargs.get('right_velocity_rad_s', float())
        self.left_current_a = kwargs.get('left_current_a', float())
        self.right_current_a = kwargs.get('right_current_a', float())
        self.left_temperature_c = kwargs.get('left_temperature_c', float())
        self.right_temperature_c = kwargs.get('right_temperature_c', float())
        self.left_fault_code = kwargs.get('left_fault_code', int())
        self.right_fault_code = kwargs.get('right_fault_code', int())
        self.enabled = kwargs.get('enabled', bool())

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
        if self.left_position_rad != other.left_position_rad:
            return False
        if self.right_position_rad != other.right_position_rad:
            return False
        if self.left_velocity_rad_s != other.left_velocity_rad_s:
            return False
        if self.right_velocity_rad_s != other.right_velocity_rad_s:
            return False
        if self.left_current_a != other.left_current_a:
            return False
        if self.right_current_a != other.right_current_a:
            return False
        if self.left_temperature_c != other.left_temperature_c:
            return False
        if self.right_temperature_c != other.right_temperature_c:
            return False
        if self.left_fault_code != other.left_fault_code:
            return False
        if self.right_fault_code != other.right_fault_code:
            return False
        if self.enabled != other.enabled:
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
    def left_position_rad(self):
        """Message field 'left_position_rad'."""
        return self._left_position_rad

    @left_position_rad.setter
    def left_position_rad(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'left_position_rad' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'left_position_rad' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._left_position_rad = value

    @builtins.property
    def right_position_rad(self):
        """Message field 'right_position_rad'."""
        return self._right_position_rad

    @right_position_rad.setter
    def right_position_rad(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'right_position_rad' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'right_position_rad' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._right_position_rad = value

    @builtins.property
    def left_velocity_rad_s(self):
        """Message field 'left_velocity_rad_s'."""
        return self._left_velocity_rad_s

    @left_velocity_rad_s.setter
    def left_velocity_rad_s(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'left_velocity_rad_s' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'left_velocity_rad_s' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._left_velocity_rad_s = value

    @builtins.property
    def right_velocity_rad_s(self):
        """Message field 'right_velocity_rad_s'."""
        return self._right_velocity_rad_s

    @right_velocity_rad_s.setter
    def right_velocity_rad_s(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'right_velocity_rad_s' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'right_velocity_rad_s' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._right_velocity_rad_s = value

    @builtins.property
    def left_current_a(self):
        """Message field 'left_current_a'."""
        return self._left_current_a

    @left_current_a.setter
    def left_current_a(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'left_current_a' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'left_current_a' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._left_current_a = value

    @builtins.property
    def right_current_a(self):
        """Message field 'right_current_a'."""
        return self._right_current_a

    @right_current_a.setter
    def right_current_a(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'right_current_a' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'right_current_a' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._right_current_a = value

    @builtins.property
    def left_temperature_c(self):
        """Message field 'left_temperature_c'."""
        return self._left_temperature_c

    @left_temperature_c.setter
    def left_temperature_c(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'left_temperature_c' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'left_temperature_c' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._left_temperature_c = value

    @builtins.property
    def right_temperature_c(self):
        """Message field 'right_temperature_c'."""
        return self._right_temperature_c

    @right_temperature_c.setter
    def right_temperature_c(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'right_temperature_c' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'right_temperature_c' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._right_temperature_c = value

    @builtins.property
    def left_fault_code(self):
        """Message field 'left_fault_code'."""
        return self._left_fault_code

    @left_fault_code.setter
    def left_fault_code(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'left_fault_code' field must be of type 'int'"
            assert value >= 0 and value < 65536, \
                "The 'left_fault_code' field must be an unsigned integer in [0, 65535]"
        self._left_fault_code = value

    @builtins.property
    def right_fault_code(self):
        """Message field 'right_fault_code'."""
        return self._right_fault_code

    @right_fault_code.setter
    def right_fault_code(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'right_fault_code' field must be of type 'int'"
            assert value >= 0 and value < 65536, \
                "The 'right_fault_code' field must be an unsigned integer in [0, 65535]"
        self._right_fault_code = value

    @builtins.property
    def enabled(self):
        """Message field 'enabled'."""
        return self._enabled

    @enabled.setter
    def enabled(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'enabled' field must be of type 'bool'"
        self._enabled = value
