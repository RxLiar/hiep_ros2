# generated from rosidl_generator_py/resource/_idl.py.em
# with input from agv_interfaces:msg/PioState.idl
# generated code does not contain a copyright notice

# This is being done at the module level and not on the instance level to avoid looking
# for the same variable multiple times on each instance. This variable is not supposed to
# change during runtime so it makes sense to only look for it once.
from os import getenv

ros_python_check_fields = getenv('ROS_PYTHON_CHECK_FIELDS', default='')


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_PioState(type):
    """Metaclass of message 'PioState'."""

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
                'agv_interfaces.msg.PioState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__pio_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__pio_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__pio_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__pio_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__pio_state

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


class PioState(metaclass=Metaclass_PioState):
    """Message class 'PioState'."""

    __slots__ = [
        '_header',
        '_station_id',
        '_valid',
        '_es_ok',
        '_ho_avbl',
        '_l_req',
        '_u_req',
        '_ready',
        '_tr_req',
        '_busy',
        '_compt',
        '_detail',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'station_id': 'string',
        'valid': 'boolean',
        'es_ok': 'boolean',
        'ho_avbl': 'boolean',
        'l_req': 'boolean',
        'u_req': 'boolean',
        'ready': 'boolean',
        'tr_req': 'boolean',
        'busy': 'boolean',
        'compt': 'boolean',
        'detail': 'string',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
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
        self.station_id = kwargs.get('station_id', str())
        self.valid = kwargs.get('valid', bool())
        self.es_ok = kwargs.get('es_ok', bool())
        self.ho_avbl = kwargs.get('ho_avbl', bool())
        self.l_req = kwargs.get('l_req', bool())
        self.u_req = kwargs.get('u_req', bool())
        self.ready = kwargs.get('ready', bool())
        self.tr_req = kwargs.get('tr_req', bool())
        self.busy = kwargs.get('busy', bool())
        self.compt = kwargs.get('compt', bool())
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
        if self.station_id != other.station_id:
            return False
        if self.valid != other.valid:
            return False
        if self.es_ok != other.es_ok:
            return False
        if self.ho_avbl != other.ho_avbl:
            return False
        if self.l_req != other.l_req:
            return False
        if self.u_req != other.u_req:
            return False
        if self.ready != other.ready:
            return False
        if self.tr_req != other.tr_req:
            return False
        if self.busy != other.busy:
            return False
        if self.compt != other.compt:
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
    def station_id(self):
        """Message field 'station_id'."""
        return self._station_id

    @station_id.setter
    def station_id(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'station_id' field must be of type 'str'"
        self._station_id = value

    @builtins.property
    def valid(self):
        """Message field 'valid'."""
        return self._valid

    @valid.setter
    def valid(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'valid' field must be of type 'bool'"
        self._valid = value

    @builtins.property
    def es_ok(self):
        """Message field 'es_ok'."""
        return self._es_ok

    @es_ok.setter
    def es_ok(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'es_ok' field must be of type 'bool'"
        self._es_ok = value

    @builtins.property
    def ho_avbl(self):
        """Message field 'ho_avbl'."""
        return self._ho_avbl

    @ho_avbl.setter
    def ho_avbl(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'ho_avbl' field must be of type 'bool'"
        self._ho_avbl = value

    @builtins.property
    def l_req(self):
        """Message field 'l_req'."""
        return self._l_req

    @l_req.setter
    def l_req(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'l_req' field must be of type 'bool'"
        self._l_req = value

    @builtins.property
    def u_req(self):
        """Message field 'u_req'."""
        return self._u_req

    @u_req.setter
    def u_req(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'u_req' field must be of type 'bool'"
        self._u_req = value

    @builtins.property
    def ready(self):
        """Message field 'ready'."""
        return self._ready

    @ready.setter
    def ready(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'ready' field must be of type 'bool'"
        self._ready = value

    @builtins.property
    def tr_req(self):
        """Message field 'tr_req'."""
        return self._tr_req

    @tr_req.setter
    def tr_req(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'tr_req' field must be of type 'bool'"
        self._tr_req = value

    @builtins.property
    def busy(self):
        """Message field 'busy'."""
        return self._busy

    @busy.setter
    def busy(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'busy' field must be of type 'bool'"
        self._busy = value

    @builtins.property
    def compt(self):
        """Message field 'compt'."""
        return self._compt

    @compt.setter
    def compt(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'compt' field must be of type 'bool'"
        self._compt = value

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
