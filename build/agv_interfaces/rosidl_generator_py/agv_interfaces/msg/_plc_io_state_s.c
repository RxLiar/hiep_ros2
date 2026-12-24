// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from agv_interfaces:msg/PlcIoState.idl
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
#include "agv_interfaces/msg/detail/plc_io_state__struct.h"
#include "agv_interfaces/msg/detail/plc_io_state__functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool agv_interfaces__msg__plc_io_state__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[44];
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
    assert(strncmp("agv_interfaces.msg._plc_io_state.PlcIoState", full_classname_dest, 43) == 0);
  }
  agv_interfaces__msg__PlcIoState * ros_message = _ros_message;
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
  {  // estop_hw
    PyObject * field = PyObject_GetAttrString(_pymsg, "estop_hw");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->estop_hw = (Py_True == field);
    Py_DECREF(field);
  }
  {  // start_button
    PyObject * field = PyObject_GetAttrString(_pymsg, "start_button");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->start_button = (Py_True == field);
    Py_DECREF(field);
  }
  {  // stop_button
    PyObject * field = PyObject_GetAttrString(_pymsg, "stop_button");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->stop_button = (Py_True == field);
    Py_DECREF(field);
  }
  {  // bumper_left
    PyObject * field = PyObject_GetAttrString(_pymsg, "bumper_left");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->bumper_left = (Py_True == field);
    Py_DECREF(field);
  }
  {  // bumper_right
    PyObject * field = PyObject_GetAttrString(_pymsg, "bumper_right");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->bumper_right = (Py_True == field);
    Py_DECREF(field);
  }
  {  // cargo_present
    PyObject * field = PyObject_GetAttrString(_pymsg, "cargo_present");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->cargo_present = (Py_True == field);
    Py_DECREF(field);
  }
  {  // tower_light_mask
    PyObject * field = PyObject_GetAttrString(_pymsg, "tower_light_mask");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->tower_light_mask = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // sensor_mask
    PyObject * field = PyObject_GetAttrString(_pymsg, "sensor_mask");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sensor_mask = (uint16_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // pio_in_mask
    PyObject * field = PyObject_GetAttrString(_pymsg, "pio_in_mask");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->pio_in_mask = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // pio_out_mask
    PyObject * field = PyObject_GetAttrString(_pymsg, "pio_out_mask");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->pio_out_mask = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * agv_interfaces__msg__plc_io_state__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of PlcIoState */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("agv_interfaces.msg._plc_io_state");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "PlcIoState");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  agv_interfaces__msg__PlcIoState * ros_message = (agv_interfaces__msg__PlcIoState *)raw_ros_message;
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
  {  // estop_hw
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->estop_hw ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "estop_hw", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // start_button
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->start_button ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "start_button", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // stop_button
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->stop_button ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "stop_button", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // bumper_left
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->bumper_left ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "bumper_left", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // bumper_right
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->bumper_right ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "bumper_right", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // cargo_present
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->cargo_present ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "cargo_present", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // tower_light_mask
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->tower_light_mask);
    {
      int rc = PyObject_SetAttrString(_pymessage, "tower_light_mask", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // sensor_mask
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->sensor_mask);
    {
      int rc = PyObject_SetAttrString(_pymessage, "sensor_mask", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // pio_in_mask
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->pio_in_mask);
    {
      int rc = PyObject_SetAttrString(_pymessage, "pio_in_mask", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // pio_out_mask
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->pio_out_mask);
    {
      int rc = PyObject_SetAttrString(_pymessage, "pio_out_mask", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
