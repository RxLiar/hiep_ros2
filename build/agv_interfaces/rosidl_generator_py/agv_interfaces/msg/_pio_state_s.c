// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from agv_interfaces:msg/PioState.idl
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
#include "agv_interfaces/msg/detail/pio_state__struct.h"
#include "agv_interfaces/msg/detail/pio_state__functions.h"

#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool agv_interfaces__msg__pio_state__convert_from_py(PyObject * _pymsg, void * _ros_message)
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
    assert(strncmp("agv_interfaces.msg._pio_state.PioState", full_classname_dest, 38) == 0);
  }
  agv_interfaces__msg__PioState * ros_message = _ros_message;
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
  {  // station_id
    PyObject * field = PyObject_GetAttrString(_pymsg, "station_id");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->station_id, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // valid
    PyObject * field = PyObject_GetAttrString(_pymsg, "valid");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->valid = (Py_True == field);
    Py_DECREF(field);
  }
  {  // es_ok
    PyObject * field = PyObject_GetAttrString(_pymsg, "es_ok");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->es_ok = (Py_True == field);
    Py_DECREF(field);
  }
  {  // ho_avbl
    PyObject * field = PyObject_GetAttrString(_pymsg, "ho_avbl");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->ho_avbl = (Py_True == field);
    Py_DECREF(field);
  }
  {  // l_req
    PyObject * field = PyObject_GetAttrString(_pymsg, "l_req");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->l_req = (Py_True == field);
    Py_DECREF(field);
  }
  {  // u_req
    PyObject * field = PyObject_GetAttrString(_pymsg, "u_req");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->u_req = (Py_True == field);
    Py_DECREF(field);
  }
  {  // ready
    PyObject * field = PyObject_GetAttrString(_pymsg, "ready");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->ready = (Py_True == field);
    Py_DECREF(field);
  }
  {  // tr_req
    PyObject * field = PyObject_GetAttrString(_pymsg, "tr_req");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->tr_req = (Py_True == field);
    Py_DECREF(field);
  }
  {  // busy
    PyObject * field = PyObject_GetAttrString(_pymsg, "busy");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->busy = (Py_True == field);
    Py_DECREF(field);
  }
  {  // compt
    PyObject * field = PyObject_GetAttrString(_pymsg, "compt");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->compt = (Py_True == field);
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

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * agv_interfaces__msg__pio_state__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of PioState */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("agv_interfaces.msg._pio_state");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "PioState");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  agv_interfaces__msg__PioState * ros_message = (agv_interfaces__msg__PioState *)raw_ros_message;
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
  {  // station_id
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->station_id.data,
      strlen(ros_message->station_id.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "station_id", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // valid
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->valid ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "valid", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // es_ok
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->es_ok ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "es_ok", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // ho_avbl
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->ho_avbl ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "ho_avbl", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // l_req
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->l_req ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "l_req", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // u_req
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->u_req ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "u_req", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // ready
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->ready ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "ready", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // tr_req
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->tr_req ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "tr_req", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // busy
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->busy ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "busy", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // compt
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->compt ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "compt", field);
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

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
