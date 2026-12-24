// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from agv_interfaces:msg/PlcState.idl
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
#include "agv_interfaces/msg/detail/plc_state__struct.h"
#include "agv_interfaces/msg/detail/plc_state__functions.h"

#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

#include "rosidl_runtime_c/primitives_sequence.h"
#include "rosidl_runtime_c/primitives_sequence_functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool agv_interfaces__msg__plc_state__convert_from_py(PyObject * _pymsg, void * _ros_message)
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
    assert(strncmp("agv_interfaces.msg._plc_state.PlcState", full_classname_dest, 38) == 0);
  }
  agv_interfaces__msg__PlcState * ros_message = _ros_message;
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
  {  // port
    PyObject * field = PyObject_GetAttrString(_pymsg, "port");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->port, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // firmware
    PyObject * field = PyObject_GetAttrString(_pymsg, "firmware");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->firmware, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // uptime_ms
    PyObject * field = PyObject_GetAttrString(_pymsg, "uptime_ms");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->uptime_ms = PyLong_AsUnsignedLong(field);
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
  {  // rtt_ms
    PyObject * field = PyObject_GetAttrString(_pymsg, "rtt_ms");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->rtt_ms = (float)PyFloat_AS_DOUBLE(field);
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
  {  // crc_errors_host
    PyObject * field = PyObject_GetAttrString(_pymsg, "crc_errors_host");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->crc_errors_host = PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // crc_errors_plc
    PyObject * field = PyObject_GetAttrString(_pymsg, "crc_errors_plc");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->crc_errors_plc = PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // nack_count
    PyObject * field = PyObject_GetAttrString(_pymsg, "nack_count");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->nack_count = PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // retry_count
    PyObject * field = PyObject_GetAttrString(_pymsg, "retry_count");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->retry_count = PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // dropped_count
    PyObject * field = PyObject_GetAttrString(_pymsg, "dropped_count");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->dropped_count = PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // estop
    PyObject * field = PyObject_GetAttrString(_pymsg, "estop");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->estop = (Py_True == field);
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
  {  // start_button
    PyObject * field = PyObject_GetAttrString(_pymsg, "start_button");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->start_button = (Py_True == field);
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
  {  // charge_contact
    PyObject * field = PyObject_GetAttrString(_pymsg, "charge_contact");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->charge_contact = (Py_True == field);
    Py_DECREF(field);
  }
  {  // relay_fault
    PyObject * field = PyObject_GetAttrString(_pymsg, "relay_fault");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->relay_fault = (Py_True == field);
    Py_DECREF(field);
  }
  {  // horn
    PyObject * field = PyObject_GetAttrString(_pymsg, "horn");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->horn = (Py_True == field);
    Py_DECREF(field);
  }
  {  // sensor_mask
    PyObject * field = PyObject_GetAttrString(_pymsg, "sensor_mask");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sensor_mask = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // cargo_mask
    PyObject * field = PyObject_GetAttrString(_pymsg, "cargo_mask");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->cargo_mask = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // running_mask
    PyObject * field = PyObject_GetAttrString(_pymsg, "running_mask");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->running_mask = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // fault_mask
    PyObject * field = PyObject_GetAttrString(_pymsg, "fault_mask");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->fault_mask = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // conveyor_mode
    PyObject * field = PyObject_GetAttrString(_pymsg, "conveyor_mode");
    if (!field) {
      return false;
    }
    {
      // TODO(dirk-thomas) use a better way to check the type before casting
      assert(field->ob_type != NULL);
      assert(field->ob_type->tp_name != NULL);
      assert(strcmp(field->ob_type->tp_name, "numpy.ndarray") == 0);
      PyArrayObject * seq_field = (PyArrayObject *)field;
      Py_INCREF(seq_field);
      assert(PyArray_NDIM(seq_field) == 1);
      assert(PyArray_TYPE(seq_field) == NPY_UINT8);
      Py_ssize_t size = 4;
      uint8_t * dest = ros_message->conveyor_mode;
      for (Py_ssize_t i = 0; i < size; ++i) {
        uint8_t tmp = *(npy_uint8 *)PyArray_GETPTR1(seq_field, i);
        memcpy(&dest[i], &tmp, sizeof(uint8_t));
      }
      Py_DECREF(seq_field);
    }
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
  {  // raw_valid
    PyObject * field = PyObject_GetAttrString(_pymsg, "raw_valid");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->raw_valid = (Py_True == field);
    Py_DECREF(field);
  }
  {  // x_mask
    PyObject * field = PyObject_GetAttrString(_pymsg, "x_mask");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->x_mask = PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // y_mask
    PyObject * field = PyObject_GetAttrString(_pymsg, "y_mask");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->y_mask = PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * agv_interfaces__msg__plc_state__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of PlcState */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("agv_interfaces.msg._plc_state");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "PlcState");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  agv_interfaces__msg__PlcState * ros_message = (agv_interfaces__msg__PlcState *)raw_ros_message;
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
  {  // port
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->port.data,
      strlen(ros_message->port.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "port", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // firmware
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->firmware.data,
      strlen(ros_message->firmware.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "firmware", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // uptime_ms
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->uptime_ms);
    {
      int rc = PyObject_SetAttrString(_pymessage, "uptime_ms", field);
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
  {  // rtt_ms
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->rtt_ms);
    {
      int rc = PyObject_SetAttrString(_pymessage, "rtt_ms", field);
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
  {  // crc_errors_host
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->crc_errors_host);
    {
      int rc = PyObject_SetAttrString(_pymessage, "crc_errors_host", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // crc_errors_plc
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->crc_errors_plc);
    {
      int rc = PyObject_SetAttrString(_pymessage, "crc_errors_plc", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // nack_count
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->nack_count);
    {
      int rc = PyObject_SetAttrString(_pymessage, "nack_count", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // retry_count
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->retry_count);
    {
      int rc = PyObject_SetAttrString(_pymessage, "retry_count", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // dropped_count
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->dropped_count);
    {
      int rc = PyObject_SetAttrString(_pymessage, "dropped_count", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // estop
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->estop ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "estop", field);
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
  {  // charge_contact
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->charge_contact ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "charge_contact", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // relay_fault
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->relay_fault ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "relay_fault", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // horn
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->horn ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "horn", field);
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
  {  // cargo_mask
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->cargo_mask);
    {
      int rc = PyObject_SetAttrString(_pymessage, "cargo_mask", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // running_mask
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->running_mask);
    {
      int rc = PyObject_SetAttrString(_pymessage, "running_mask", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // fault_mask
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->fault_mask);
    {
      int rc = PyObject_SetAttrString(_pymessage, "fault_mask", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // conveyor_mode
    PyObject * field = NULL;
    field = PyObject_GetAttrString(_pymessage, "conveyor_mode");
    if (!field) {
      return NULL;
    }
    assert(field->ob_type != NULL);
    assert(field->ob_type->tp_name != NULL);
    assert(strcmp(field->ob_type->tp_name, "numpy.ndarray") == 0);
    PyArrayObject * seq_field = (PyArrayObject *)field;
    assert(PyArray_NDIM(seq_field) == 1);
    assert(PyArray_TYPE(seq_field) == NPY_UINT8);
    assert(sizeof(npy_uint8) == sizeof(uint8_t));
    npy_uint8 * dst = (npy_uint8 *)PyArray_GETPTR1(seq_field, 0);
    uint8_t * src = &(ros_message->conveyor_mode[0]);
    memcpy(dst, src, 4 * sizeof(uint8_t));
    Py_DECREF(field);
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
  {  // raw_valid
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->raw_valid ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "raw_valid", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // x_mask
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->x_mask);
    {
      int rc = PyObject_SetAttrString(_pymessage, "x_mask", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // y_mask
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->y_mask);
    {
      int rc = PyObject_SetAttrString(_pymessage, "y_mask", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
