// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from agv_interfaces:msg/BmsState.idl
// generated code does not contain a copyright notice
#define NPY_NO_DEPRECATED_API NPY_1_7_API_VERSION
#include <Python.h>
#include <stdbool.h>
#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "numpy/ndarrayobject.h"
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif
#include "rosidl_runtime_c/visibility_control.h"
#include "agv_interfaces/msg/detail/bms_state__struct.h"
#include "agv_interfaces/msg/detail/bms_state__functions.h"

#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool agv_interfaces__msg__bms_state__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[39];
    {
      char * class_name = NULL;
      char * module_name = NULL;
      {
        PyObject * class_attr = PyObject_GetAttrString(_pymsg, "__class__");
        if (class_attr) {
          PyObject * name_attr = PyObject_GetAttrString(class_attr, "__name__");
          if (name_attr) {
            class_name = (char *)PyUnicode_1BYTE_DATA(name_attr);
            Py_DECREF(name_attr);
          }
          PyObject * module_attr = PyObject_GetAttrString(class_attr, "__module__");
          if (module_attr) {
            module_name = (char *)PyUnicode_1BYTE_DATA(module_attr);
            Py_DECREF(module_attr);
          }
          Py_DECREF(class_attr);
        }
      }
      if (!class_name || !module_name) {
        return false;
      }
      snprintf(full_classname_dest, sizeof(full_classname_dest), "%s.%s", module_name, class_name);
    }
    assert(strncmp("agv_interfaces.msg._bms_state.BmsState", full_classname_dest, 38) == 0);
  }
  agv_interfaces__msg__BmsState * ros_message = _ros_message;
  {  // header
    PyObject * field = PyObject_GetAttrString(_pymsg, "header");
    if (!field) {
      return false;
    }
    if (!std_msgs__msg__header__convert_from_py(field, &ros_message->header)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // online
    PyObject * field = PyObject_GetAttrString(_pymsg, "online");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->online = (Py_True == field);
    Py_DECREF(field);
  }
  {  // transport
    PyObject * field = PyObject_GetAttrString(_pymsg, "transport");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->transport, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // detail
    PyObject * field = PyObject_GetAttrString(_pymsg, "detail");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->detail, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // age_s
    PyObject * field = PyObject_GetAttrString(_pymsg, "age_s");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->age_s = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // rx_count
    PyObject * field = PyObject_GetAttrString(_pymsg, "rx_count");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->rx_count = PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // tx_count
    PyObject * field = PyObject_GetAttrString(_pymsg, "tx_count");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->tx_count = PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // error_count
    PyObject * field = PyObject_GetAttrString(_pymsg, "error_count");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->error_count = PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // voltage_v
    PyObject * field = PyObject_GetAttrString(_pymsg, "voltage_v");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->voltage_v = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // current_a
    PyObject * field = PyObject_GetAttrString(_pymsg, "current_a");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->current_a = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // temperature_c
    PyObject * field = PyObject_GetAttrString(_pymsg, "temperature_c");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->temperature_c = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // soc_pct
    PyObject * field = PyObject_GetAttrString(_pymsg, "soc_pct");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->soc_pct = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // soh_pct
    PyObject * field = PyObject_GetAttrString(_pymsg, "soh_pct");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->soh_pct = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // remaining_ah
    PyObject * field = PyObject_GetAttrString(_pymsg, "remaining_ah");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->remaining_ah = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // remaining_wh
    PyObject * field = PyObject_GetAttrString(_pymsg, "remaining_wh");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->remaining_wh = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // time_to_full_min
    PyObject * field = PyObject_GetAttrString(_pymsg, "time_to_full_min");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->time_to_full_min = (int32_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // time_to_empty_min
    PyObject * field = PyObject_GetAttrString(_pymsg, "time_to_empty_min");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->time_to_empty_min = (int32_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // cycles
    PyObject * field = PyObject_GetAttrString(_pymsg, "cycles");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->cycles = (int32_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // charging
    PyObject * field = PyObject_GetAttrString(_pymsg, "charging");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->charging = (Py_True == field);
    Py_DECREF(field);
  }
  {  // status_bits
    PyObject * field = PyObject_GetAttrString(_pymsg, "status_bits");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->status_bits = (uint16_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // part_number
    PyObject * field = PyObject_GetAttrString(_pymsg, "part_number");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->part_number, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // cells
    PyObject * field = PyObject_GetAttrString(_pymsg, "cells");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->cells = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // fw_version
    PyObject * field = PyObject_GetAttrString(_pymsg, "fw_version");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->fw_version = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * agv_interfaces__msg__bms_state__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of BmsState */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("agv_interfaces.msg._bms_state");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "BmsState");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  agv_interfaces__msg__BmsState * ros_message = (agv_interfaces__msg__BmsState *)raw_ros_message;
  {  // header
    PyObject * field = NULL;
    field = std_msgs__msg__header__convert_to_py(&ros_message->header);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "header", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // online
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->online ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "online", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // transport
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->transport.data,
      strlen(ros_message->transport.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "transport", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // detail
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->detail.data,
      strlen(ros_message->detail.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "detail", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // age_s
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->age_s);
    {
      int rc = PyObject_SetAttrString(_pymessage, "age_s", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // rx_count
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->rx_count);
    {
      int rc = PyObject_SetAttrString(_pymessage, "rx_count", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // tx_count
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->tx_count);
    {
      int rc = PyObject_SetAttrString(_pymessage, "tx_count", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // error_count
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->error_count);
    {
      int rc = PyObject_SetAttrString(_pymessage, "error_count", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // voltage_v
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->voltage_v);
    {
      int rc = PyObject_SetAttrString(_pymessage, "voltage_v", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // current_a
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->current_a);
    {
      int rc = PyObject_SetAttrString(_pymessage, "current_a", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // temperature_c
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->temperature_c);
    {
      int rc = PyObject_SetAttrString(_pymessage, "temperature_c", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // soc_pct
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->soc_pct);
    {
      int rc = PyObject_SetAttrString(_pymessage, "soc_pct", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // soh_pct
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->soh_pct);
    {
      int rc = PyObject_SetAttrString(_pymessage, "soh_pct", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // remaining_ah
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->remaining_ah);
    {
      int rc = PyObject_SetAttrString(_pymessage, "remaining_ah", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // remaining_wh
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->remaining_wh);
    {
      int rc = PyObject_SetAttrString(_pymessage, "remaining_wh", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // time_to_full_min
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->time_to_full_min);
    {
      int rc = PyObject_SetAttrString(_pymessage, "time_to_full_min", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // time_to_empty_min
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->time_to_empty_min);
    {
      int rc = PyObject_SetAttrString(_pymessage, "time_to_empty_min", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // cycles
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->cycles);
    {
      int rc = PyObject_SetAttrString(_pymessage, "cycles", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // charging
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->charging ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "charging", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // status_bits
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->status_bits);
    {
      int rc = PyObject_SetAttrString(_pymessage, "status_bits", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // part_number
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->part_number.data,
      strlen(ros_message->part_number.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "part_number", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // cells
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->cells);
    {
      int rc = PyObject_SetAttrString(_pymessage, "cells", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // fw_version
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->fw_version);
    {
      int rc = PyObject_SetAttrString(_pymessage, "fw_version", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
