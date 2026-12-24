# generated from rosidl_generator_py/resource/_idl.py.em
# with input from agv_interfaces:msg/ConfigInfo.idl
# generated code does not contain a copyright notice

# This is being done at the module level and not on the instance level to avoid looking
# for the same variable multiple times on each instance. This variable is not supposed to
# change during runtime so it makes sense to only look for it once.
from os import getenv

ros_python_check_fields = getenv('ROS_PYTHON_CHECK_FIELDS', default='')


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ConfigInfo(type):
    """Metaclass of message 'ConfigInfo'."""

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
                'agv_interfaces.msg.ConfigInfo')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__config_info
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__config_info
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__config_info
            cls._TYPE_SUPPORT = module.type_support_msg__msg__config_info
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__config_info

            from builtin_interfaces.msg import Time
            if Time.__class__._TYPE_SUPPORT is None:
                Time.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class ConfigInfo(metaclass=Metaclass_ConfigInfo):
    """Message class 'ConfigInfo'."""

    __slots__ = [
        '_loaded_at',
        '_schema_version',
        '_model',
        '_robot_name',
        '_config_version',
        '_config_hash',
        '_sources_verified',
        '_warnings',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'loaded_at': 'builtin_interfaces/Time',
        'schema_version': 'string',
        'model': 'string',
        'robot_name': 'string',
        'config_version': 'string',
        'config_hash': 'string',
        'sources_verified': 'boolean',
        'warnings': 'sequence<string>',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['builtin_interfaces', 'msg'], 'Time'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.UnboundedSequence(rosidl_parser.definition.UnboundedString()),  # noqa: E501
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
        self.loaded_at = kwargs.get('loaded_at', Time())
        self.schema_version = kwargs.get('schema_version', str())
        self.model = kwargs.get('model', str())
        self.robot_name = kwargs.get('robot_name', str())
        self.config_version = kwargs.get('config_version', str())
        self.config_hash = kwargs.get('config_hash', str())
        self.sources_verified = kwargs.get('sources_verified', bool())
        self.warnings = kwargs.get('warnings', [])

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
        if self.loaded_at != other.loaded_at:
            return False
        if self.schema_version != other.schema_version:
            return False
        if self.model != other.model:
            return False
        if self.robot_name != other.robot_name:
            return False
        if self.config_version != other.config_version:
            return False
        if self.config_hash != other.config_hash:
            return False
        if self.sources_verified != other.sources_verified:
            return False
        if self.warnings != other.warnings:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def loaded_at(self):
        """Message field 'loaded_at'."""
        return self._loaded_at

    @loaded_at.setter
    def loaded_at(self, value):
        if self._check_fields:
            from builtin_interfaces.msg import Time
            assert \
                isinstance(value, Time), \
                "The 'loaded_at' field must be a sub message of type 'Time'"
        self._loaded_at = value

    @builtins.property
    def schema_version(self):
        """Message field 'schema_version'."""
        return self._schema_version

    @schema_version.setter
    def schema_version(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'schema_version' field must be of type 'str'"
        self._schema_version = value

    @builtins.property
    def model(self):
        """Message field 'model'."""
        return self._model

    @model.setter
    def model(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'model' field must be of type 'str'"
        self._model = value

    @builtins.property
    def robot_name(self):
        """Message field 'robot_name'."""
        return self._robot_name

    @robot_name.setter
    def robot_name(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'robot_name' field must be of type 'str'"
        self._robot_name = value

    @builtins.property
    def config_version(self):
        """Message field 'config_version'."""
        return self._config_version

    @config_version.setter
    def config_version(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'config_version' field must be of type 'str'"
        self._config_version = value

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
    def sources_verified(self):
        """Message field 'sources_verified'."""
        return self._sources_verified

    @sources_verified.setter
    def sources_verified(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'sources_verified' field must be of type 'bool'"
        self._sources_verified = value

    @builtins.property
    def warnings(self):
        """Message field 'warnings'."""
        return self._warnings

    @warnings.setter
    def warnings(self, value):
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
                "The 'warnings' field must be a set or sequence and each value of type 'str'"
        self._warnings = value
