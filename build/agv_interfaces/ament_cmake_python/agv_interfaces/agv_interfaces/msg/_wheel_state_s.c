// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from agv_interfaces:msg/WheelState.idl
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
#include "agv_interfaces/msg/detail/wheel_state__struct.h"
#include "agv_interfaces/msg/detail/wheel_state__functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool agv_interfaces__msg__wheel_state__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[43];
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
    assert(strncmp("agv_interfaces.msg._wheel_state.WheelState", full_classname_dest, 42) == 0);
  }
  agv_interfaces__msg__WheelState * ros_message = _ros_message;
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
  {  // left_position_rad
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_position_rad");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->left_position_rad = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // right_position_rad
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_position_rad");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->right_position_rad = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // left_velocity_rad_s
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_velocity_rad_s");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->left_velocity_rad_s = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // right_velocity_rad_s
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_velocity_rad_s");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->right_velocity_rad_s = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // left_current_a
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_current_a");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->left_current_a = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // right_current_a
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_current_a");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->right_current_a = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // left_temperature_c
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_temperature_c");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->left_temperature_c = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // right_temperature_c
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_temperature_c");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->right_temperature_c = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // left_fault_code
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_fault_code");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->left_fault_code = (uint16_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // right_fault_code
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_fault_code");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->right_fault_code = (uint16_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // enabled
    PyObject * field = PyObject_GetAttrString(_pymsg, "enabled");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->enabled = (Py_True == field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * agv_interfaces__msg__wheel_state__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of WheelState */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("agv_interfaces.msg._wheel_state");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "WheelState");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  agv_interfaces__msg__WheelState * ros_message = (agv_interfaces__msg__WheelState *)raw_ros_message;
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
  {  // left_position_rad
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->left_position_rad);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_position_rad", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_position_rad
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->right_position_rad);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_position_rad", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_velocity_rad_s
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->left_velocity_rad_s);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_velocity_rad_s", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_velocity_rad_s
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->right_velocity_rad_s);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_velocity_rad_s", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_current_a
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->left_current_a);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_current_a", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_current_a
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->right_current_a);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_current_a", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_temperature_c
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->left_temperature_c);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_temperature_c", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_temperature_c
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->right_temperature_c);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_temperature_c", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_fault_code
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->left_fault_code);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_fault_code", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_fault_code
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->right_fault_code);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_fault_code", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // enabled
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->enabled ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "enabled", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
