#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SetMode_Request() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__srv__SetMode_Request__init(msg: *mut SetMode_Request) -> bool;
    fn agv_interfaces__srv__SetMode_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetMode_Request>, size: usize) -> bool;
    fn agv_interfaces__srv__SetMode_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetMode_Request>);
    fn agv_interfaces__srv__SetMode_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetMode_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SetMode_Request>) -> bool;
}

// Corresponds to agv_interfaces__srv__SetMode_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetMode_Request {
    /// ModeState.MODE_*
    pub mode: u8,

    /// user name or client id, goes to the audit log
    pub requested_by: rosidl_runtime_rs::String,

}



impl Default for SetMode_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__srv__SetMode_Request__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__srv__SetMode_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetMode_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetMode_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetMode_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetMode_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetMode_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetMode_Request where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/srv/SetMode_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SetMode_Request() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SetMode_Response() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__srv__SetMode_Response__init(msg: *mut SetMode_Response) -> bool;
    fn agv_interfaces__srv__SetMode_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetMode_Response>, size: usize) -> bool;
    fn agv_interfaces__srv__SetMode_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetMode_Response>);
    fn agv_interfaces__srv__SetMode_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetMode_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SetMode_Response>) -> bool;
}

// Corresponds to agv_interfaces__srv__SetMode_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetMode_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,

    /// "" when accepted
    pub reason: rosidl_runtime_rs::String,

}



impl Default for SetMode_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__srv__SetMode_Response__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__srv__SetMode_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetMode_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetMode_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetMode_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetMode_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetMode_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetMode_Response where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/srv/SetMode_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SetMode_Response() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SetAuthority_Request() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__srv__SetAuthority_Request__init(msg: *mut SetAuthority_Request) -> bool;
    fn agv_interfaces__srv__SetAuthority_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetAuthority_Request>, size: usize) -> bool;
    fn agv_interfaces__srv__SetAuthority_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetAuthority_Request>);
    fn agv_interfaces__srv__SetAuthority_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetAuthority_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SetAuthority_Request>) -> bool;
}

// Corresponds to agv_interfaces__srv__SetAuthority_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetAuthority_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub authority: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub requested_by: rosidl_runtime_rs::String,

}



impl Default for SetAuthority_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__srv__SetAuthority_Request__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__srv__SetAuthority_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetAuthority_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetAuthority_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetAuthority_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetAuthority_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetAuthority_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetAuthority_Request where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/srv/SetAuthority_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SetAuthority_Request() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SetAuthority_Response() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__srv__SetAuthority_Response__init(msg: *mut SetAuthority_Response) -> bool;
    fn agv_interfaces__srv__SetAuthority_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SetAuthority_Response>, size: usize) -> bool;
    fn agv_interfaces__srv__SetAuthority_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SetAuthority_Response>);
    fn agv_interfaces__srv__SetAuthority_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SetAuthority_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SetAuthority_Response>) -> bool;
}

// Corresponds to agv_interfaces__srv__SetAuthority_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetAuthority_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: rosidl_runtime_rs::String,

}



impl Default for SetAuthority_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__srv__SetAuthority_Response__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__srv__SetAuthority_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SetAuthority_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetAuthority_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetAuthority_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SetAuthority_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SetAuthority_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SetAuthority_Response where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/srv/SetAuthority_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SetAuthority_Response() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__AcknowledgeError_Request() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__srv__AcknowledgeError_Request__init(msg: *mut AcknowledgeError_Request) -> bool;
    fn agv_interfaces__srv__AcknowledgeError_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AcknowledgeError_Request>, size: usize) -> bool;
    fn agv_interfaces__srv__AcknowledgeError_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AcknowledgeError_Request>);
    fn agv_interfaces__srv__AcknowledgeError_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AcknowledgeError_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<AcknowledgeError_Request>) -> bool;
}

// Corresponds to agv_interfaces__srv__AcknowledgeError_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AcknowledgeError_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub code: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub operator_name: rosidl_runtime_rs::String,

}



impl Default for AcknowledgeError_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__srv__AcknowledgeError_Request__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__srv__AcknowledgeError_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AcknowledgeError_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__AcknowledgeError_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__AcknowledgeError_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__AcknowledgeError_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AcknowledgeError_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AcknowledgeError_Request where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/srv/AcknowledgeError_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__AcknowledgeError_Request() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__AcknowledgeError_Response() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__srv__AcknowledgeError_Response__init(msg: *mut AcknowledgeError_Response) -> bool;
    fn agv_interfaces__srv__AcknowledgeError_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<AcknowledgeError_Response>, size: usize) -> bool;
    fn agv_interfaces__srv__AcknowledgeError_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<AcknowledgeError_Response>);
    fn agv_interfaces__srv__AcknowledgeError_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<AcknowledgeError_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<AcknowledgeError_Response>) -> bool;
}

// Corresponds to agv_interfaces__srv__AcknowledgeError_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AcknowledgeError_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: rosidl_runtime_rs::String,

}



impl Default for AcknowledgeError_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__srv__AcknowledgeError_Response__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__srv__AcknowledgeError_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for AcknowledgeError_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__AcknowledgeError_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__AcknowledgeError_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__AcknowledgeError_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for AcknowledgeError_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for AcknowledgeError_Response where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/srv/AcknowledgeError_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__AcknowledgeError_Response() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SoftEstop_Request() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__srv__SoftEstop_Request__init(msg: *mut SoftEstop_Request) -> bool;
    fn agv_interfaces__srv__SoftEstop_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SoftEstop_Request>, size: usize) -> bool;
    fn agv_interfaces__srv__SoftEstop_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SoftEstop_Request>);
    fn agv_interfaces__srv__SoftEstop_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SoftEstop_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<SoftEstop_Request>) -> bool;
}

// Corresponds to agv_interfaces__srv__SoftEstop_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SoftEstop_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub engage: bool,

    /// "operator:<name>" | "engineer:<name>" | "local:<button>"
    pub requested_by: rosidl_runtime_rs::String,

}



impl Default for SoftEstop_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__srv__SoftEstop_Request__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__srv__SoftEstop_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SoftEstop_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SoftEstop_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SoftEstop_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SoftEstop_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SoftEstop_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SoftEstop_Request where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/srv/SoftEstop_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SoftEstop_Request() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SoftEstop_Response() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__srv__SoftEstop_Response__init(msg: *mut SoftEstop_Response) -> bool;
    fn agv_interfaces__srv__SoftEstop_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<SoftEstop_Response>, size: usize) -> bool;
    fn agv_interfaces__srv__SoftEstop_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<SoftEstop_Response>);
    fn agv_interfaces__srv__SoftEstop_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<SoftEstop_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<SoftEstop_Response>) -> bool;
}

// Corresponds to agv_interfaces__srv__SoftEstop_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SoftEstop_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: rosidl_runtime_rs::String,

}



impl Default for SoftEstop_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__srv__SoftEstop_Response__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__srv__SoftEstop_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for SoftEstop_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SoftEstop_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SoftEstop_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__SoftEstop_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for SoftEstop_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for SoftEstop_Response where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/srv/SoftEstop_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__SoftEstop_Response() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__TransferCommand_Request() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__srv__TransferCommand_Request__init(msg: *mut TransferCommand_Request) -> bool;
    fn agv_interfaces__srv__TransferCommand_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<TransferCommand_Request>, size: usize) -> bool;
    fn agv_interfaces__srv__TransferCommand_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<TransferCommand_Request>);
    fn agv_interfaces__srv__TransferCommand_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<TransferCommand_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<TransferCommand_Request>) -> bool;
}

// Corresponds to agv_interfaces__srv__TransferCommand_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TransferCommand_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub order_id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub station_id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub action: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pallet_id: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub timeout_s: f32,

}



impl Default for TransferCommand_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__srv__TransferCommand_Request__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__srv__TransferCommand_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for TransferCommand_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__TransferCommand_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__TransferCommand_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__TransferCommand_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for TransferCommand_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for TransferCommand_Request where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/srv/TransferCommand_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__TransferCommand_Request() }
  }
}


#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__TransferCommand_Response() -> *const std::ffi::c_void;
}

#[link(name = "agv_interfaces__rosidl_generator_c")]
extern "C" {
    fn agv_interfaces__srv__TransferCommand_Response__init(msg: *mut TransferCommand_Response) -> bool;
    fn agv_interfaces__srv__TransferCommand_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<TransferCommand_Response>, size: usize) -> bool;
    fn agv_interfaces__srv__TransferCommand_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<TransferCommand_Response>);
    fn agv_interfaces__srv__TransferCommand_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<TransferCommand_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<TransferCommand_Response>) -> bool;
}

// Corresponds to agv_interfaces__srv__TransferCommand_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TransferCommand_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: rosidl_runtime_rs::String,

}



impl Default for TransferCommand_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !agv_interfaces__srv__TransferCommand_Response__init(&mut msg as *mut _) {
        panic!("Call to agv_interfaces__srv__TransferCommand_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for TransferCommand_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__TransferCommand_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__TransferCommand_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { agv_interfaces__srv__TransferCommand_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for TransferCommand_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for TransferCommand_Response where Self: Sized {
  const TYPE_NAME: &'static str = "agv_interfaces/srv/TransferCommand_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__agv_interfaces__srv__TransferCommand_Response() }
  }
}






#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__agv_interfaces__srv__SetMode() -> *const std::ffi::c_void;
}

// Corresponds to agv_interfaces__srv__SetMode
#[allow(missing_docs, non_camel_case_types)]
pub struct SetMode;

impl rosidl_runtime_rs::Service for SetMode {
    type Request = SetMode_Request;
    type Response = SetMode_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__agv_interfaces__srv__SetMode() }
    }
}




#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__agv_interfaces__srv__SetAuthority() -> *const std::ffi::c_void;
}

// Corresponds to agv_interfaces__srv__SetAuthority
#[allow(missing_docs, non_camel_case_types)]
pub struct SetAuthority;

impl rosidl_runtime_rs::Service for SetAuthority {
    type Request = SetAuthority_Request;
    type Response = SetAuthority_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__agv_interfaces__srv__SetAuthority() }
    }
}




#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__agv_interfaces__srv__AcknowledgeError() -> *const std::ffi::c_void;
}

// Corresponds to agv_interfaces__srv__AcknowledgeError
#[allow(missing_docs, non_camel_case_types)]
pub struct AcknowledgeError;

impl rosidl_runtime_rs::Service for AcknowledgeError {
    type Request = AcknowledgeError_Request;
    type Response = AcknowledgeError_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__agv_interfaces__srv__AcknowledgeError() }
    }
}




#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__agv_interfaces__srv__SoftEstop() -> *const std::ffi::c_void;
}

// Corresponds to agv_interfaces__srv__SoftEstop
#[allow(missing_docs, non_camel_case_types)]
pub struct SoftEstop;

impl rosidl_runtime_rs::Service for SoftEstop {
    type Request = SoftEstop_Request;
    type Response = SoftEstop_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__agv_interfaces__srv__SoftEstop() }
    }
}




#[link(name = "agv_interfaces__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__agv_interfaces__srv__TransferCommand() -> *const std::ffi::c_void;
}

// Corresponds to agv_interfaces__srv__TransferCommand
#[allow(missing_docs, non_camel_case_types)]
pub struct TransferCommand;

impl rosidl_runtime_rs::Service for TransferCommand {
    type Request = TransferCommand_Request;
    type Response = TransferCommand_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__agv_interfaces__srv__TransferCommand() }
    }
}


