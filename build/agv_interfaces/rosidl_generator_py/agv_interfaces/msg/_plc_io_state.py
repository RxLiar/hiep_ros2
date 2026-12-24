# generated from rosidl_generator_py/resource/_idl.py.em
# with input from agv_interfaces:msg/PlcIoState.idl
# generated code does not contain a copyright notice

# This is being done at the module level and not on the instance level to avoid looking
# for the same variable multiple times on each instance. This variable is not supposed to
# change during runtime so it makes sense to only look for it once.
from os import getenv

ros_python_check_fields = getenv('ROS_PYTHON_CHECK_FIELDS', default='')


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_PlcIoState(type):
    """Metaclass of message 'PlcIoState'."""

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
                'agv_interfaces.msg.PlcIoState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__plc_io_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__plc_io_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__plc_io_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__plc_io_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__plc_io_state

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


class PlcIoState(metaclass=Metaclass_PlcIoState):
    """Message class 'PlcIoState'."""

    __slots__ = [
        '_header',
        '_online',
        '_estop_hw',
        '_start_button',
        '_stop_button',
        '_bumper_left',
        '_bumper_right',
        '_cargo_present',
        '_tower_light_mask',
        '_sensor_mask',
        '_pio_in_mask',
        '_pio_out_mask',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'online': 'boolean',
        'estop_hw': 'boolean',
        'start_button': 'boolean',
        'stop_button': 'boolean',
        'bumper_left': 'boolean',
        'bumper_right': 'boolean',
        'cargo_present': 'boolean',
        'tower_light_mask': 'uint8',
        'sensor_mask': 'uint16',
        'pio_in_mask': 'uint8',
        'pio_out_mask': 'uint8',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint16'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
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
        self.estop_hw = kwargs.get('estop_hw', bool())
        self.start_button = kwargs.get('start_button', bool())
        self.stop_button = kwargs.get('stop_button', bool())
        self.bumper_left = kwargs.get('bumper_left', bool())
        self.bumper_right = kwargs.get('bumper_right', bool())
        self.cargo_present = kwargs.get('cargo_present', bool())
        self.tower_light_mask = kwargs.get('tower_light_mask', int())
        self.sensor_mask = kwargs.get('sensor_mask', int())
        self.pio_in_mask = kwargs.get('pio_in_mask', int())
        self.pio_out_mask = kwargs.get('pio_out_mask', int())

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
        if self.estop_hw != other.estop_hw:
            return False
        if self.start_button != other.start_button:
            return False
        if self.stop_button != other.stop_button:
            return False
        if self.bumper_left != other.bumper_left:
            return False
        if self.bumper_right != other.bumper_right:
            return False
        if self.cargo_present != other.cargo_present:
            return False
        if self.tower_light_mask != other.tower_light_mask:
            return False
        if self.sensor_mask != other.sensor_mask:
            return False
        if self.pio_in_mask != other.pio_in_mask:
            return False
        if self.pio_out_mask != other.pio_out_mask:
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
    def estop_hw(self):
        """Message field 'estop_hw'."""
        return self._estop_hw

    @estop_hw.setter
    def estop_hw(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'estop_hw' field must be of type 'bool'"
        self._estop_hw = value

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
    def cargo_present(self):
        """Message field 'cargo_present'."""
        return self._cargo_present

    @cargo_present.setter
    def cargo_present(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'cargo_present' field must be of type 'bool'"
        self._cargo_present = value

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
    def sensor_mask(self):
        """Message field 'sensor_mask'."""
        return self._sensor_mask

    @sensor_mask.setter
    def sensor_mask(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'sensor_mask' field must be of type 'int'"
            assert value >= 0 and value < 65536, \
                "The 'sensor_mask' field must be an unsigned integer in [0, 65535]"
        self._sensor_mask = value

    @builtins.property
    def pio_in_mask(self):
        """Message field 'pio_in_mask'."""
        return self._pio_in_mask

    @pio_in_mask.setter
    def pio_in_mask(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'pio_in_mask' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'pio_in_mask' field must be an unsigned integer in [0, 255]"
        self._pio_in_mask = value

    @builtins.property
    def pio_out_mask(self):
        """Message field 'pio_out_mask'."""
        return self._pio_out_mask

    @pio_out_mask.setter
    def pio_out_mask(self, value):
        if self._check_fields:
            assert \
                isinstance(value, int), \
                "The 'pio_out_mask' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'pio_out_mask' field must be an unsigned integer in [0, 255]"
        self._pio_out_mask = value
