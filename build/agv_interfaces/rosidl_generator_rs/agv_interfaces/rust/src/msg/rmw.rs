#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__ConfigInfo() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__ConfigInfo__init(msg: *mut ConfigInfo) -> bool;
    fn agv_interfaces__msg__ConfigInfo__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ConfigInfo>, size: usize) -> bool;
    fn agv_interfaces__msg__ConfigInfo__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ConfigInfo>);
    fn agv_interfaces__msg__ConfigInfo__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ConfigInfo>, out_seq: *mut rosidl_runtime_rs::Sequence<ConfigInfo>) -> bool;
}

// Corresponds to agv_interfaces__msg__ConfigInfo
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Which configuration is this robot running?  Published once by agv_config/config_info_node
/// (QoS: reliable + transient_local, depth 1) so any node, the gateway and the ACS can read it late.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ConfigInfo {

    // This member is not documented.
    #[allow(missing_docs)]
    pub loaded_at: builtin_interfaces::msg::rmw::Time,

    /// layout of agv_config.yaml, e.g. "1"
    pub schema_version: rosidl_runtime_rs::String,

    /// product line, e.g. BUSAN_AMR
    pub model: rosidl_runtime_rs::String,

    /// e.g. BUSAN_AMR_01
    pub robot_name: rosidl_runtime_rs::String,

    /// semver written in the config, e.g. 0.1.0
    pub config_version: rosidl_runtime_rs::String,

    /// sha256 (hex) of the resolved configuration: same hash = same behaviour
    pub config_hash: rosidl_runtime_rs::String,

    /// false when the files on disk no longer match the generated outputs
    pub sources_verified: bool,

    /// non-fatal findings of the validator
    pub warnings: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,

}



impl Default for ConfigInfo {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__ConfigInfo__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__ConfigInfo__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ConfigInfo {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ConfigInfo__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ConfigInfo__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ConfigInfo__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ConfigInfo {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ConfigInfo where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/ConfigInfo";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__ConfigInfo() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__ErrorEvent() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__ErrorEvent__init(msg: *mut ErrorEvent) -> bool;
    fn agv_interfaces__msg__ErrorEvent__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ErrorEvent>, size: usize) -> bool;
    fn agv_interfaces__msg__ErrorEvent__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ErrorEvent>);
    fn agv_interfaces__msg__ErrorEvent__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ErrorEvent>, out_seq: *mut rosidl_runtime_rs::Sequence<ErrorEvent>) -> bool;
}

// Corresponds to agv_interfaces__msg__ErrorEvent
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// One change of one error (raised / cleared / acknowledged). The catalog (error_catalog.yaml) gives
/// the text, cause and fix for every code; the message only carries the code and the context.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ErrorEvent {

    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

    /// E001 ...
    pub code: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub error_class: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub state: u8,

    /// BLOCKS_* bit mask, effective now (an escalated warning blocks more)
    pub blocks: u8,

    /// node or adapter that detected it
    pub source: rosidl_runtime_rs::String,

    /// free text for the log, not translated
    pub detail: rosidl_runtime_rs::String,

    /// mission / order the robot was working on, "" if none
    pub trace_id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub config_hash: rosidl_runtime_rs::String,

    /// how many times this code was raised since boot
    pub occurrences: u32,

}

impl ErrorEvent {
    /// keeps running, must be recorded
    pub const CLASS_WARNING: u8 = 0;

    /// motion stopped; clears itself or needs a reset
    pub const CLASS_STOP: u8 = 1;

    /// stopped and latched; cleared only by an authorised acknowledgement
    pub const CLASS_SAFETY: u8 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_RAISED: u8 = 0;

    /// the condition ended and no acknowledgement was needed
    pub const STATE_CLEARED: u8 = 1;

    /// an operator cleared a latched error
    pub const STATE_ACKNOWLEDGED: u8 = 2;

    /// the condition ended but the error stays active until it is acknowledged
    pub const STATE_WAITING_ACK: u8 = 3;

    /// bit mask of the modes this error forbids (while active)
    pub const BLOCKS_AUTO: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const BLOCKS_MANUAL: u8 = 2;

}


impl Default for ErrorEvent {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__ErrorEvent__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__ErrorEvent__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ErrorEvent {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ErrorEvent__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ErrorEvent__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ErrorEvent__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ErrorEvent {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ErrorEvent where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/ErrorEvent";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__ErrorEvent() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__ActiveErrors() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__ActiveErrors__init(msg: *mut ActiveErrors) -> bool;
    fn agv_interfaces__msg__ActiveErrors__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ActiveErrors>, size: usize) -> bool;
    fn agv_interfaces__msg__ActiveErrors__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ActiveErrors>);
    fn agv_interfaces__msg__ActiveErrors__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ActiveErrors>, out_seq: *mut rosidl_runtime_rs::Sequence<ActiveErrors>) -> bool;
}

// Corresponds to agv_interfaces__msg__ActiveErrors
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Everything that is switched on right now. Latched topic /agv/errors/active.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ActiveErrors {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub errors: rosidl_runtime_rs::Sequence<super::super::msg::rmw::ErrorEvent>,

}



impl Default for ActiveErrors {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__ActiveErrors__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__ActiveErrors__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ActiveErrors {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ActiveErrors__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ActiveErrors__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ActiveErrors__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ActiveErrors {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ActiveErrors where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/ActiveErrors";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__ActiveErrors() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__CommLink() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__CommLink__init(msg: *mut CommLink) -> bool;
    fn agv_interfaces__msg__CommLink__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<CommLink>, size: usize) -> bool;
    fn agv_interfaces__msg__CommLink__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<CommLink>);
    fn agv_interfaces__msg__CommLink__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<CommLink>, out_seq: *mut rosidl_runtime_rs::Sequence<CommLink>) -> bool;
}

// Corresponds to agv_interfaces__msg__CommLink
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Health of ONE communication link (one CAN bus, one OPC UA station, the MQTT broker, the gateway ...).

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CommLink {
    /// can0, mqtt, opcua:ST_A, gateway
    pub name: rosidl_runtime_rs::String,

    /// can | mqtt | opcua | http
    pub protocol: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub state: u8,

    /// seconds since the last frame / message / heartbeat received; -1 = never
    pub last_rx_age_s: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rx_count: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub tx_count: u64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub error_count: u64,

    /// round trip where it can be measured, -1 otherwise
    pub latency_ms: f32,

    /// E0xx of the last error of this link, "" if none
    pub last_error_code: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub detail: rosidl_runtime_rs::String,

}

impl CommLink {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_UNKNOWN: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_CONNECTED: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_DEGRADED: u8 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_DISCONNECTED: u8 = 3;

}


impl Default for CommLink {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__CommLink__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__CommLink__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for CommLink {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__CommLink__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__CommLink__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__CommLink__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for CommLink {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for CommLink where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/CommLink";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__CommLink() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__CommHealth() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__CommHealth__init(msg: *mut CommHealth) -> bool;
    fn agv_interfaces__msg__CommHealth__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<CommHealth>, size: usize) -> bool;
    fn agv_interfaces__msg__CommHealth__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<CommHealth>);
    fn agv_interfaces__msg__CommHealth__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<CommHealth>, out_seq: *mut rosidl_runtime_rs::Sequence<CommHealth>) -> bool;
}

// Corresponds to agv_interfaces__msg__CommHealth
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// All links of the robot. Topic /agv/comm/health, about 1 Hz, reliable + transient_local.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CommHealth {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub links: rosidl_runtime_rs::Sequence<super::super::msg::rmw::CommLink>,

}



impl Default for CommHealth {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__CommHealth__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__CommHealth__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for CommHealth {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__CommHealth__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__CommHealth__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__CommHealth__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for CommHealth {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for CommHealth where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/CommHealth";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__CommHealth() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__WheelCommand() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__WheelCommand__init(msg: *mut WheelCommand) -> bool;
    fn agv_interfaces__msg__WheelCommand__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<WheelCommand>, size: usize) -> bool;
    fn agv_interfaces__msg__WheelCommand__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<WheelCommand>);
    fn agv_interfaces__msg__WheelCommand__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<WheelCommand>, out_seq: *mut rosidl_runtime_rs::Sequence<WheelCommand>) -> bool;
}

// Corresponds to agv_interfaces__msg__WheelCommand
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Wheel speed request from agv_control/velocity_controller to the motor adapter (agv_comm_can ...).
/// The adapter knows nothing about cmd_vel or kinematics.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WheelCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub left_rad_s: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_rad_s: f64,

    /// false = release / brake as the driver defines it
    pub enable: bool,

}



impl Default for WheelCommand {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__WheelCommand__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__WheelCommand__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for WheelCommand {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__WheelCommand__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__WheelCommand__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__WheelCommand__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for WheelCommand {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for WheelCommand where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/WheelCommand";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__WheelCommand() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__WheelState() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__WheelState__init(msg: *mut WheelState) -> bool;
    fn agv_interfaces__msg__WheelState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<WheelState>, size: usize) -> bool;
    fn agv_interfaces__msg__WheelState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<WheelState>);
    fn agv_interfaces__msg__WheelState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<WheelState>, out_seq: *mut rosidl_runtime_rs::Sequence<WheelState>) -> bool;
}

// Corresponds to agv_interfaces__msg__WheelState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Feedback of both drive wheels from the motor adapter.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WheelState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub left_position_rad: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_position_rad: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub left_velocity_rad_s: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_velocity_rad_s: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub left_current_a: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_current_a: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub left_temperature_c: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_temperature_c: f32,

    /// raw driver fault word, 0 = none
    pub left_fault_code: u16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub right_fault_code: u16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub enabled: bool,

}



impl Default for WheelState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__WheelState__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__WheelState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for WheelState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__WheelState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__WheelState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__WheelState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for WheelState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for WheelState where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/WheelState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__WheelState() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__ModeState() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__ModeState__init(msg: *mut ModeState) -> bool;
    fn agv_interfaces__msg__ModeState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ModeState>, size: usize) -> bool;
    fn agv_interfaces__msg__ModeState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ModeState>);
    fn agv_interfaces__msg__ModeState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ModeState>, out_seq: *mut rosidl_runtime_rs::Sequence<ModeState>) -> bool;
}

// Corresponds to agv_interfaces__msg__ModeState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Operating mode & dispatch authority of the robot (owned by mode_manager). Topic /agv/mode, latched.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ModeState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub mode: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub requested_mode: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub transition_allowed: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub blocking_errors: rosidl_runtime_rs::Sequence<rosidl_runtime_rs::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub dispatch_authority: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub authority_owner: rosidl_runtime_rs::String,

}

impl ModeState {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MODE_AUTO: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MODE_MANUAL: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MODE_MAINTENANCE: u8 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MODE_FAULT: u8 = 3;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const MODE_ESTOP: u8 = 4;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const AUTHORITY_NONE: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const AUTHORITY_LOCAL_HMI: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const AUTHORITY_ACS_AUTO: u8 = 2;

}


impl Default for ModeState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__ModeState__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__ModeState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ModeState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ModeState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ModeState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__ModeState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ModeState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ModeState where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/ModeState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__ModeState() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__Heartbeat() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__Heartbeat__init(msg: *mut Heartbeat) -> bool;
    fn agv_interfaces__msg__Heartbeat__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Heartbeat>, size: usize) -> bool;
    fn agv_interfaces__msg__Heartbeat__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Heartbeat>);
    fn agv_interfaces__msg__Heartbeat__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Heartbeat>, out_seq: *mut rosidl_runtime_rs::Sequence<Heartbeat>) -> bool;
}

// Corresponds to agv_interfaces__msg__Heartbeat
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Liveness of a critical node. Topic /agv/heartbeat/<node>, best effort, 1-2 Hz.
/// A watchdog (agv_diagnostics) raises E019 when it stops.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Heartbeat {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub node: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub state: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub detail: rosidl_runtime_rs::String,

}

impl Heartbeat {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_OK: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_DEGRADED: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_FAILING: u8 = 2;

}


impl Default for Heartbeat {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__Heartbeat__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__Heartbeat__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Heartbeat {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__Heartbeat__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__Heartbeat__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__Heartbeat__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Heartbeat {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Heartbeat where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/Heartbeat";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__Heartbeat() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__MissionState() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__MissionState__init(msg: *mut MissionState) -> bool;
    fn agv_interfaces__msg__MissionState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<MissionState>, size: usize) -> bool;
    fn agv_interfaces__msg__MissionState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<MissionState>);
    fn agv_interfaces__msg__MissionState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<MissionState>, out_seq: *mut rosidl_runtime_rs::Sequence<MissionState>) -> bool;
}

// Corresponds to agv_interfaces__msg__MissionState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MissionState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub order_id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub order_type: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub source: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub state: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub current_step_index: u16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub total_steps: u16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub current_station: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub progress_pct: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub error_code: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub detail: rosidl_runtime_rs::String,

}

impl MissionState {

    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_IDLE: u8 = 0;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_EXECUTING: u8 = 1;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_PAUSED: u8 = 2;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_WAITING_TRANSFER: u8 = 3;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_CHARGING: u8 = 4;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_COMPLETED: u8 = 5;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_FAILED: u8 = 6;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_CANCELLED: u8 = 7;


    // This constant is not documented.
    #[allow(missing_docs)]
    pub const STATE_WAITING_CONFIRM: u8 = 8;

}


impl Default for MissionState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__MissionState__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__MissionState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for MissionState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__MissionState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__MissionState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__MissionState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for MissionState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for MissionState where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/MissionState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__MissionState() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__PioState() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__PioState__init(msg: *mut PioState) -> bool;
    fn agv_interfaces__msg__PioState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<PioState>, size: usize) -> bool;
    fn agv_interfaces__msg__PioState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<PioState>);
    fn agv_interfaces__msg__PioState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<PioState>, out_seq: *mut rosidl_runtime_rs::Sequence<PioState>) -> bool;
}

// Corresponds to agv_interfaces__msg__PioState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PioState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub station_id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub valid: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub es_ok: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub ho_avbl: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub l_req: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub u_req: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub ready: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub tr_req: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub busy: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub compt: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub detail: rosidl_runtime_rs::String,

}



impl Default for PioState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__PioState__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__PioState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for PioState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PioState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PioState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PioState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for PioState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for PioState where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/PioState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__PioState() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__PlcIoState() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__PlcIoState__init(msg: *mut PlcIoState) -> bool;
    fn agv_interfaces__msg__PlcIoState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<PlcIoState>, size: usize) -> bool;
    fn agv_interfaces__msg__PlcIoState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<PlcIoState>);
    fn agv_interfaces__msg__PlcIoState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<PlcIoState>, out_seq: *mut rosidl_runtime_rs::Sequence<PlcIoState>) -> bool;
}

// Corresponds to agv_interfaces__msg__PlcIoState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PlcIoState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub online: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub estop_hw: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub start_button: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stop_button: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub bumper_left: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub bumper_right: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub cargo_present: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub tower_light_mask: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sensor_mask: u16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pio_in_mask: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pio_out_mask: u8,

}



impl Default for PlcIoState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__PlcIoState__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__PlcIoState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for PlcIoState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PlcIoState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PlcIoState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PlcIoState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for PlcIoState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for PlcIoState where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/PlcIoState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__PlcIoState() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__PlcState() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__PlcState__init(msg: *mut PlcState) -> bool;
    fn agv_interfaces__msg__PlcState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<PlcState>, size: usize) -> bool;
    fn agv_interfaces__msg__PlcState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<PlcState>);
    fn agv_interfaces__msg__PlcState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<PlcState>, out_seq: *mut rosidl_runtime_rs::Sequence<PlcState>) -> bool;
}

// Corresponds to agv_interfaces__msg__PlcState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 4.29.0 - trạng thái đầy đủ của PLC IO Mega2560, một nguồn duy nhất. Phát sau mỗi POLL (20 Hz), 5 Hz khi mất kết nối.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PlcState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// có dữ liệu trong 1 s gần nhất
    pub online: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub port: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub firmware: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub uptime_ms: u32,

    /// tuổi dữ liệu, -1 = chưa có
    pub age_s: f32,

    /// POLL -> ACK, -1 = chưa có
    pub rtt_ms: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rx_count: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub tx_count: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub crc_errors_host: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub crc_errors_plc: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub nack_count: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub retry_count: u32,

    /// lệnh bị bỏ vì quá tuổi / mất cổng
    pub dropped_count: u32,

    /// đầu vào đã lọc rung và hiểu theo nghĩa vận hành
    pub estop: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub stop_button: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub start_button: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub bumper_left: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub bumper_right: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub charge_contact: bool,

    /// nhấn E-stop nhưng rơ-le không nhả
    pub relay_fault: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub horn: bool,

    /// bit 0..7 = cảm biến 1A 1B 2A 2B 3A 3B 4A 4B
    pub sensor_mask: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub cargo_mask: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub running_mask: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fault_mask: u8,

    /// 0 nghỉ, 1 nhận, 2 trả, 3 lỗi
    pub conveyor_mode: [u8; 4],


    // This member is not documented.
    #[allow(missing_docs)]
    pub tower_light_mask: u8,

    /// đầu nối trên bo (firmware >= 0.7.0)
    pub raw_valid: bool,

    /// bit n = Xn đang có tín hiệu (opto dẫn)
    pub x_mask: u32,

    /// bit n = Yn đang bật
    pub y_mask: u32,

}



impl Default for PlcState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__PlcState__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__PlcState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for PlcState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PlcState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PlcState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PlcState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for PlcState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for PlcState where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/PlcState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__PlcState() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__PlcCmdResult() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__PlcCmdResult__init(msg: *mut PlcCmdResult) -> bool;
    fn agv_interfaces__msg__PlcCmdResult__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<PlcCmdResult>, size: usize) -> bool;
    fn agv_interfaces__msg__PlcCmdResult__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<PlcCmdResult>);
    fn agv_interfaces__msg__PlcCmdResult__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<PlcCmdResult>, out_seq: *mut rosidl_runtime_rs::Sequence<PlcCmdResult>) -> bool;
}

// Corresponds to agv_interfaces__msg__PlcCmdResult
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 4.29.0 - kết quả từng lệnh gửi PLC

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PlcCmdResult {

    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::rmw::Time,

    /// CV | LED | HORN | AUX | FORK | STOPALL
    pub command: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub description: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub ok: bool,

    /// rỗng nếu ok; SAFETY_ACTIVE, DESTINATION_OCCUPIED, LINK_LOST, EXPIRED, NO_REPLY...
    pub reason: rosidl_runtime_rs::String,

    /// từ lúc nhận lệnh tới lúc có kết quả
    pub latency_ms: f32,

}



impl Default for PlcCmdResult {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__PlcCmdResult__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__PlcCmdResult__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for PlcCmdResult {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PlcCmdResult__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PlcCmdResult__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__PlcCmdResult__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for PlcCmdResult {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for PlcCmdResult where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/PlcCmdResult";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__PlcCmdResult() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__BmsState() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__msg__BmsState__init(msg: *mut BmsState) -> bool;
    fn agv_interfaces__msg__BmsState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<BmsState>, size: usize) -> bool;
    fn agv_interfaces__msg__BmsState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<BmsState>);
    fn agv_interfaces__msg__BmsState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<BmsState>, out_seq: *mut rosidl_runtime_rs::Sequence<BmsState>) -> bool;
}

// Corresponds to agv_interfaces__msg__BmsState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// 4.30.0 - số liệu đầy đủ của pin (BMU). Số chưa biết: float = NaN, int = -1, chuỗi rỗng.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct BmsState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// có điện áp, dòng, SOC mới trong rx_timeout_s
    pub online: bool,

    /// can | serial | sim
    pub transport: rosidl_runtime_rs::String,

    /// lý do khi mất liên lạc (tiếng Việt, cho kỹ sư)
    pub detail: rosidl_runtime_rs::String,

    /// tuổi số liệu chính, -1 = chưa có
    pub age_s: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub rx_count: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub tx_count: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub error_count: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub voltage_v: f32,

    /// dương = sạc, âm = xả
    pub current_a: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub temperature_c: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub soc_pct: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub soh_pct: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub remaining_ah: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub remaining_wh: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub time_to_full_min: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub time_to_empty_min: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub cycles: i32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub charging: bool,

    /// bit 0 quá áp, 1 thấp áp, 2 quá dòng sạc, 3 quá dòng xả, 4 nóng, 5 lạnh, 6 lỗi BMU, 7 lỗi quạt
    pub status_bits: u16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub part_number: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub cells: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fw_version: i16,

}



impl Default for BmsState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__msg__BmsState__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__msg__BmsState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for BmsState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__BmsState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__BmsState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__msg__BmsState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for BmsState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for BmsState where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/msg/BmsState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__msg__BmsState() }
  }
}


