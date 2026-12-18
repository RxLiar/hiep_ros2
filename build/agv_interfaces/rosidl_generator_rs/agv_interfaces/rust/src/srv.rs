#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};




// Corresponds to agv_interfaces__srv__SetMode_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetMode_Request {
    /// ModeState.MODE_*
    pub mode: u8,

    /// user name or client id, goes to the audit log
    pub requested_by: std::string::String,

}



impl Default for SetMode_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetMode_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SetMode_Request {
  type RmwMsg = super::srv::rmw::SetMode_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        mode: msg.mode,
        requested_by: msg.requested_by.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      mode: msg.mode,
        requested_by: msg.requested_by.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      mode: msg.mode,
      requested_by: msg.requested_by.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__srv__SetMode_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetMode_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,

    /// "" when accepted
    pub reason: std::string::String,

}



impl Default for SetMode_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetMode_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SetMode_Response {
  type RmwMsg = super::srv::rmw::SetMode_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        reason: msg.reason.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        reason: msg.reason.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      reason: msg.reason.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__srv__SetAuthority_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetAuthority_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub authority: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub requested_by: std::string::String,

}



impl Default for SetAuthority_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetAuthority_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SetAuthority_Request {
  type RmwMsg = super::srv::rmw::SetAuthority_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        authority: msg.authority,
        requested_by: msg.requested_by.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      authority: msg.authority,
        requested_by: msg.requested_by.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      authority: msg.authority,
      requested_by: msg.requested_by.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__srv__SetAuthority_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SetAuthority_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: std::string::String,

}



impl Default for SetAuthority_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SetAuthority_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SetAuthority_Response {
  type RmwMsg = super::srv::rmw::SetAuthority_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        reason: msg.reason.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        reason: msg.reason.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      reason: msg.reason.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__srv__AcknowledgeError_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AcknowledgeError_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub code: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub operator_name: std::string::String,

}



impl Default for AcknowledgeError_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::AcknowledgeError_Request::default())
  }
}

impl rosidl_runtime_rs::Message for AcknowledgeError_Request {
  type RmwMsg = super::srv::rmw::AcknowledgeError_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        code: msg.code.as_str().into(),
        operator_name: msg.operator_name.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        code: msg.code.as_str().into(),
        operator_name: msg.operator_name.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      code: msg.code.to_string(),
      operator_name: msg.operator_name.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__srv__AcknowledgeError_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct AcknowledgeError_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: std::string::String,

}



impl Default for AcknowledgeError_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::AcknowledgeError_Response::default())
  }
}

impl rosidl_runtime_rs::Message for AcknowledgeError_Response {
  type RmwMsg = super::srv::rmw::AcknowledgeError_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        reason: msg.reason.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        reason: msg.reason.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      reason: msg.reason.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__srv__SoftEstop_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SoftEstop_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub engage: bool,

    /// "operator:<name>" | "engineer:<name>" | "local:<button>"
    pub requested_by: std::string::String,

}



impl Default for SoftEstop_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SoftEstop_Request::default())
  }
}

impl rosidl_runtime_rs::Message for SoftEstop_Request {
  type RmwMsg = super::srv::rmw::SoftEstop_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        engage: msg.engage,
        requested_by: msg.requested_by.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      engage: msg.engage,
        requested_by: msg.requested_by.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      engage: msg.engage,
      requested_by: msg.requested_by.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__srv__SoftEstop_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct SoftEstop_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: std::string::String,

}



impl Default for SoftEstop_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::SoftEstop_Response::default())
  }
}

impl rosidl_runtime_rs::Message for SoftEstop_Response {
  type RmwMsg = super::srv::rmw::SoftEstop_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        reason: msg.reason.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        reason: msg.reason.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      reason: msg.reason.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__srv__TransferCommand_Request

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TransferCommand_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub order_id: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub station_id: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub action: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pallet_id: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub timeout_s: f32,

}



impl Default for TransferCommand_Request {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::TransferCommand_Request::default())
  }
}

impl rosidl_runtime_rs::Message for TransferCommand_Request {
  type RmwMsg = super::srv::rmw::TransferCommand_Request;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        order_id: msg.order_id.as_str().into(),
        station_id: msg.station_id.as_str().into(),
        action: msg.action.as_str().into(),
        pallet_id: msg.pallet_id.as_str().into(),
        timeout_s: msg.timeout_s,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        order_id: msg.order_id.as_str().into(),
        station_id: msg.station_id.as_str().into(),
        action: msg.action.as_str().into(),
        pallet_id: msg.pallet_id.as_str().into(),
      timeout_s: msg.timeout_s,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      order_id: msg.order_id.to_string(),
      station_id: msg.station_id.to_string(),
      action: msg.action.to_string(),
      pallet_id: msg.pallet_id.to_string(),
      timeout_s: msg.timeout_s,
    }
  }
}


// Corresponds to agv_interfaces__srv__TransferCommand_Response

// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TransferCommand_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: std::string::String,

}



impl Default for TransferCommand_Response {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::srv::rmw::TransferCommand_Response::default())
  }
}

impl rosidl_runtime_rs::Message for TransferCommand_Response {
  type RmwMsg = super::srv::rmw::TransferCommand_Response;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        accepted: msg.accepted,
        reason: msg.reason.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      accepted: msg.accepted,
        reason: msg.reason.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      accepted: msg.accepted,
      reason: msg.reason.to_string(),
    }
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


