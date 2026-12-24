#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to agv_interfaces__msg__ConfigInfo
/// Which configuration is this robot running?  Published once by agv_config/config_info_node
/// (QoS: reliable + transient_local, depth 1) so any node, the gateway and the ACS can read it late.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ConfigInfo {

    // This member is not documented.
    #[allow(missing_docs)]
    pub loaded_at: builtin_interfaces::msg::Time,

    /// layout of agv_config.yaml, e.g. "1"
    pub schema_version: std::string::String,

    /// product line, e.g. BUSAN_AMR
    pub model: std::string::String,

    /// e.g. BUSAN_AMR_01
    pub robot_name: std::string::String,

    /// semver written in the config, e.g. 0.1.0
    pub config_version: std::string::String,

    /// sha256 (hex) of the resolved configuration: same hash = same behaviour
    pub config_hash: std::string::String,

    /// false when the files on disk no longer match the generated outputs
    pub sources_verified: bool,

    /// non-fatal findings of the validator
    pub warnings: Vec<std::string::String>,

}



impl Default for ConfigInfo {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ConfigInfo::default())
  }
}

impl rosidl_runtime_rs::Message for ConfigInfo {
  type RmwMsg = super::msg::rmw::ConfigInfo;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        loaded_at: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.loaded_at)).into_owned(),
        schema_version: msg.schema_version.as_str().into(),
        model: msg.model.as_str().into(),
        robot_name: msg.robot_name.as_str().into(),
        config_version: msg.config_version.as_str().into(),
        config_hash: msg.config_hash.as_str().into(),
        sources_verified: msg.sources_verified,
        warnings: msg.warnings
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        loaded_at: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.loaded_at)).into_owned(),
        schema_version: msg.schema_version.as_str().into(),
        model: msg.model.as_str().into(),
        robot_name: msg.robot_name.as_str().into(),
        config_version: msg.config_version.as_str().into(),
        config_hash: msg.config_hash.as_str().into(),
      sources_verified: msg.sources_verified,
        warnings: msg.warnings
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      loaded_at: builtin_interfaces::msg::Time::from_rmw_message(msg.loaded_at),
      schema_version: msg.schema_version.to_string(),
      model: msg.model.to_string(),
      robot_name: msg.robot_name.to_string(),
      config_version: msg.config_version.to_string(),
      config_hash: msg.config_hash.to_string(),
      sources_verified: msg.sources_verified,
      warnings: msg.warnings
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
    }
  }
}


// Corresponds to agv_interfaces__msg__ErrorEvent
/// One change of one error (raised / cleared / acknowledged). The catalog (error_catalog.yaml) gives
/// the text, cause and fix for every code; the message only carries the code and the context.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ErrorEvent {

    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,

    /// E001 ...
    pub code: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub error_class: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub state: u8,

    /// BLOCKS_* bit mask, effective now (an escalated warning blocks more)
    pub blocks: u8,

    /// node or adapter that detected it
    pub source: std::string::String,

    /// free text for the log, not translated
    pub detail: std::string::String,

    /// mission / order the robot was working on, "" if none
    pub trace_id: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub config_hash: std::string::String,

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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ErrorEvent::default())
  }
}

impl rosidl_runtime_rs::Message for ErrorEvent {
  type RmwMsg = super::msg::rmw::ErrorEvent;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
        code: msg.code.as_str().into(),
        error_class: msg.error_class,
        state: msg.state,
        blocks: msg.blocks,
        source: msg.source.as_str().into(),
        detail: msg.detail.as_str().into(),
        trace_id: msg.trace_id.as_str().into(),
        config_hash: msg.config_hash.as_str().into(),
        occurrences: msg.occurrences,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
        code: msg.code.as_str().into(),
      error_class: msg.error_class,
      state: msg.state,
      blocks: msg.blocks,
        source: msg.source.as_str().into(),
        detail: msg.detail.as_str().into(),
        trace_id: msg.trace_id.as_str().into(),
        config_hash: msg.config_hash.as_str().into(),
      occurrences: msg.occurrences,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
      code: msg.code.to_string(),
      error_class: msg.error_class,
      state: msg.state,
      blocks: msg.blocks,
      source: msg.source.to_string(),
      detail: msg.detail.to_string(),
      trace_id: msg.trace_id.to_string(),
      config_hash: msg.config_hash.to_string(),
      occurrences: msg.occurrences,
    }
  }
}


// Corresponds to agv_interfaces__msg__ActiveErrors
/// Everything that is switched on right now. Latched topic /agv/errors/active.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ActiveErrors {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub errors: Vec<super::msg::ErrorEvent>,

}



impl Default for ActiveErrors {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ActiveErrors::default())
  }
}

impl rosidl_runtime_rs::Message for ActiveErrors {
  type RmwMsg = super::msg::rmw::ActiveErrors;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        errors: msg.errors
          .into_iter()
          .map(|elem| super::msg::ErrorEvent::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        errors: msg.errors
          .iter()
          .map(|elem| super::msg::ErrorEvent::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      errors: msg.errors
          .into_iter()
          .map(super::msg::ErrorEvent::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to agv_interfaces__msg__CommLink
/// Health of ONE communication link (one CAN bus, one OPC UA station, the MQTT broker, the gateway ...).

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CommLink {
    /// can0, mqtt, opcua:ST_A, gateway
    pub name: std::string::String,

    /// can | mqtt | opcua | http
    pub protocol: std::string::String,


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
    pub last_error_code: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub detail: std::string::String,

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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::CommLink::default())
  }
}

impl rosidl_runtime_rs::Message for CommLink {
  type RmwMsg = super::msg::rmw::CommLink;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        name: msg.name.as_str().into(),
        protocol: msg.protocol.as_str().into(),
        state: msg.state,
        last_rx_age_s: msg.last_rx_age_s,
        rx_count: msg.rx_count,
        tx_count: msg.tx_count,
        error_count: msg.error_count,
        latency_ms: msg.latency_ms,
        last_error_code: msg.last_error_code.as_str().into(),
        detail: msg.detail.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        name: msg.name.as_str().into(),
        protocol: msg.protocol.as_str().into(),
      state: msg.state,
      last_rx_age_s: msg.last_rx_age_s,
      rx_count: msg.rx_count,
      tx_count: msg.tx_count,
      error_count: msg.error_count,
      latency_ms: msg.latency_ms,
        last_error_code: msg.last_error_code.as_str().into(),
        detail: msg.detail.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      name: msg.name.to_string(),
      protocol: msg.protocol.to_string(),
      state: msg.state,
      last_rx_age_s: msg.last_rx_age_s,
      rx_count: msg.rx_count,
      tx_count: msg.tx_count,
      error_count: msg.error_count,
      latency_ms: msg.latency_ms,
      last_error_code: msg.last_error_code.to_string(),
      detail: msg.detail.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__msg__CommHealth
/// All links of the robot. Topic /agv/comm/health, about 1 Hz, reliable + transient_local.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct CommHealth {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub links: Vec<super::msg::CommLink>,

}



impl Default for CommHealth {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::CommHealth::default())
  }
}

impl rosidl_runtime_rs::Message for CommHealth {
  type RmwMsg = super::msg::rmw::CommHealth;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        links: msg.links
          .into_iter()
          .map(|elem| super::msg::CommLink::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        links: msg.links
          .iter()
          .map(|elem| super::msg::CommLink::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      links: msg.links
          .into_iter()
          .map(super::msg::CommLink::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to agv_interfaces__msg__WheelCommand
/// Wheel speed request from agv_control/velocity_controller to the motor adapter (agv_comm_can ...).
/// The adapter knows nothing about cmd_vel or kinematics.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WheelCommand {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::WheelCommand::default())
  }
}

impl rosidl_runtime_rs::Message for WheelCommand {
  type RmwMsg = super::msg::rmw::WheelCommand;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        left_rad_s: msg.left_rad_s,
        right_rad_s: msg.right_rad_s,
        enable: msg.enable,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      left_rad_s: msg.left_rad_s,
      right_rad_s: msg.right_rad_s,
      enable: msg.enable,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      left_rad_s: msg.left_rad_s,
      right_rad_s: msg.right_rad_s,
      enable: msg.enable,
    }
  }
}


// Corresponds to agv_interfaces__msg__WheelState
/// Feedback of both drive wheels from the motor adapter.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct WheelState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::WheelState::default())
  }
}

impl rosidl_runtime_rs::Message for WheelState {
  type RmwMsg = super::msg::rmw::WheelState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        left_position_rad: msg.left_position_rad,
        right_position_rad: msg.right_position_rad,
        left_velocity_rad_s: msg.left_velocity_rad_s,
        right_velocity_rad_s: msg.right_velocity_rad_s,
        left_current_a: msg.left_current_a,
        right_current_a: msg.right_current_a,
        left_temperature_c: msg.left_temperature_c,
        right_temperature_c: msg.right_temperature_c,
        left_fault_code: msg.left_fault_code,
        right_fault_code: msg.right_fault_code,
        enabled: msg.enabled,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      left_position_rad: msg.left_position_rad,
      right_position_rad: msg.right_position_rad,
      left_velocity_rad_s: msg.left_velocity_rad_s,
      right_velocity_rad_s: msg.right_velocity_rad_s,
      left_current_a: msg.left_current_a,
      right_current_a: msg.right_current_a,
      left_temperature_c: msg.left_temperature_c,
      right_temperature_c: msg.right_temperature_c,
      left_fault_code: msg.left_fault_code,
      right_fault_code: msg.right_fault_code,
      enabled: msg.enabled,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      left_position_rad: msg.left_position_rad,
      right_position_rad: msg.right_position_rad,
      left_velocity_rad_s: msg.left_velocity_rad_s,
      right_velocity_rad_s: msg.right_velocity_rad_s,
      left_current_a: msg.left_current_a,
      right_current_a: msg.right_current_a,
      left_temperature_c: msg.left_temperature_c,
      right_temperature_c: msg.right_temperature_c,
      left_fault_code: msg.left_fault_code,
      right_fault_code: msg.right_fault_code,
      enabled: msg.enabled,
    }
  }
}


// Corresponds to agv_interfaces__msg__ModeState
/// Operating mode & dispatch authority of the robot (owned by mode_manager). Topic /agv/mode, latched.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ModeState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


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
    pub reason: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub blocking_errors: Vec<std::string::String>,


    // This member is not documented.
    #[allow(missing_docs)]
    pub dispatch_authority: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub authority_owner: std::string::String,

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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ModeState::default())
  }
}

impl rosidl_runtime_rs::Message for ModeState {
  type RmwMsg = super::msg::rmw::ModeState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        mode: msg.mode,
        requested_mode: msg.requested_mode,
        transition_allowed: msg.transition_allowed,
        reason: msg.reason.as_str().into(),
        blocking_errors: msg.blocking_errors
          .into_iter()
          .map(|elem| elem.as_str().into())
          .collect(),
        dispatch_authority: msg.dispatch_authority,
        authority_owner: msg.authority_owner.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      mode: msg.mode,
      requested_mode: msg.requested_mode,
      transition_allowed: msg.transition_allowed,
        reason: msg.reason.as_str().into(),
        blocking_errors: msg.blocking_errors
          .iter()
          .map(|elem| elem.as_str().into())
          .collect(),
      dispatch_authority: msg.dispatch_authority,
        authority_owner: msg.authority_owner.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      mode: msg.mode,
      requested_mode: msg.requested_mode,
      transition_allowed: msg.transition_allowed,
      reason: msg.reason.to_string(),
      blocking_errors: msg.blocking_errors
          .into_iter()
          .map(|elem| elem.to_string())
          .collect(),
      dispatch_authority: msg.dispatch_authority,
      authority_owner: msg.authority_owner.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__msg__Heartbeat
/// Liveness of a critical node. Topic /agv/heartbeat/<node>, best effort, 1-2 Hz.
/// A watchdog (agv_diagnostics) raises E019 when it stops.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Heartbeat {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub node: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub state: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub detail: std::string::String,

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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::Heartbeat::default())
  }
}

impl rosidl_runtime_rs::Message for Heartbeat {
  type RmwMsg = super::msg::rmw::Heartbeat;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        node: msg.node.as_str().into(),
        state: msg.state,
        detail: msg.detail.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        node: msg.node.as_str().into(),
      state: msg.state,
        detail: msg.detail.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      node: msg.node.to_string(),
      state: msg.state,
      detail: msg.detail.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__msg__MissionState

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct MissionState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub order_id: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub order_type: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub source: std::string::String,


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
    pub current_station: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub progress_pct: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub error_code: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub detail: std::string::String,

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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::MissionState::default())
  }
}

impl rosidl_runtime_rs::Message for MissionState {
  type RmwMsg = super::msg::rmw::MissionState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        order_id: msg.order_id.as_str().into(),
        order_type: msg.order_type.as_str().into(),
        source: msg.source.as_str().into(),
        state: msg.state,
        current_step_index: msg.current_step_index,
        total_steps: msg.total_steps,
        current_station: msg.current_station.as_str().into(),
        progress_pct: msg.progress_pct,
        error_code: msg.error_code.as_str().into(),
        detail: msg.detail.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        order_id: msg.order_id.as_str().into(),
        order_type: msg.order_type.as_str().into(),
        source: msg.source.as_str().into(),
      state: msg.state,
      current_step_index: msg.current_step_index,
      total_steps: msg.total_steps,
        current_station: msg.current_station.as_str().into(),
      progress_pct: msg.progress_pct,
        error_code: msg.error_code.as_str().into(),
        detail: msg.detail.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      order_id: msg.order_id.to_string(),
      order_type: msg.order_type.to_string(),
      source: msg.source.to_string(),
      state: msg.state,
      current_step_index: msg.current_step_index,
      total_steps: msg.total_steps,
      current_station: msg.current_station.to_string(),
      progress_pct: msg.progress_pct,
      error_code: msg.error_code.to_string(),
      detail: msg.detail.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__msg__PioState

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PioState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub station_id: std::string::String,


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
    pub detail: std::string::String,

}



impl Default for PioState {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::PioState::default())
  }
}

impl rosidl_runtime_rs::Message for PioState {
  type RmwMsg = super::msg::rmw::PioState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        station_id: msg.station_id.as_str().into(),
        valid: msg.valid,
        es_ok: msg.es_ok,
        ho_avbl: msg.ho_avbl,
        l_req: msg.l_req,
        u_req: msg.u_req,
        ready: msg.ready,
        tr_req: msg.tr_req,
        busy: msg.busy,
        compt: msg.compt,
        detail: msg.detail.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        station_id: msg.station_id.as_str().into(),
      valid: msg.valid,
      es_ok: msg.es_ok,
      ho_avbl: msg.ho_avbl,
      l_req: msg.l_req,
      u_req: msg.u_req,
      ready: msg.ready,
      tr_req: msg.tr_req,
      busy: msg.busy,
      compt: msg.compt,
        detail: msg.detail.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      station_id: msg.station_id.to_string(),
      valid: msg.valid,
      es_ok: msg.es_ok,
      ho_avbl: msg.ho_avbl,
      l_req: msg.l_req,
      u_req: msg.u_req,
      ready: msg.ready,
      tr_req: msg.tr_req,
      busy: msg.busy,
      compt: msg.compt,
      detail: msg.detail.to_string(),
    }
  }
}


// Corresponds to agv_interfaces__msg__PlcIoState

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PlcIoState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::PlcIoState::default())
  }
}

impl rosidl_runtime_rs::Message for PlcIoState {
  type RmwMsg = super::msg::rmw::PlcIoState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        online: msg.online,
        estop_hw: msg.estop_hw,
        start_button: msg.start_button,
        stop_button: msg.stop_button,
        bumper_left: msg.bumper_left,
        bumper_right: msg.bumper_right,
        cargo_present: msg.cargo_present,
        tower_light_mask: msg.tower_light_mask,
        sensor_mask: msg.sensor_mask,
        pio_in_mask: msg.pio_in_mask,
        pio_out_mask: msg.pio_out_mask,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      online: msg.online,
      estop_hw: msg.estop_hw,
      start_button: msg.start_button,
      stop_button: msg.stop_button,
      bumper_left: msg.bumper_left,
      bumper_right: msg.bumper_right,
      cargo_present: msg.cargo_present,
      tower_light_mask: msg.tower_light_mask,
      sensor_mask: msg.sensor_mask,
      pio_in_mask: msg.pio_in_mask,
      pio_out_mask: msg.pio_out_mask,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      online: msg.online,
      estop_hw: msg.estop_hw,
      start_button: msg.start_button,
      stop_button: msg.stop_button,
      bumper_left: msg.bumper_left,
      bumper_right: msg.bumper_right,
      cargo_present: msg.cargo_present,
      tower_light_mask: msg.tower_light_mask,
      sensor_mask: msg.sensor_mask,
      pio_in_mask: msg.pio_in_mask,
      pio_out_mask: msg.pio_out_mask,
    }
  }
}


// Corresponds to agv_interfaces__msg__PlcState
/// 4.29.0 - trạng thái đầy đủ của PLC IO Mega2560, một nguồn duy nhất. Phát sau mỗi POLL (20 Hz), 5 Hz khi mất kết nối.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PlcState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,

    /// có dữ liệu trong 1 s gần nhất
    pub online: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub port: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub firmware: std::string::String,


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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::PlcState::default())
  }
}

impl rosidl_runtime_rs::Message for PlcState {
  type RmwMsg = super::msg::rmw::PlcState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        online: msg.online,
        port: msg.port.as_str().into(),
        firmware: msg.firmware.as_str().into(),
        uptime_ms: msg.uptime_ms,
        age_s: msg.age_s,
        rtt_ms: msg.rtt_ms,
        rx_count: msg.rx_count,
        tx_count: msg.tx_count,
        crc_errors_host: msg.crc_errors_host,
        crc_errors_plc: msg.crc_errors_plc,
        nack_count: msg.nack_count,
        retry_count: msg.retry_count,
        dropped_count: msg.dropped_count,
        estop: msg.estop,
        stop_button: msg.stop_button,
        start_button: msg.start_button,
        bumper_left: msg.bumper_left,
        bumper_right: msg.bumper_right,
        charge_contact: msg.charge_contact,
        relay_fault: msg.relay_fault,
        horn: msg.horn,
        sensor_mask: msg.sensor_mask,
        cargo_mask: msg.cargo_mask,
        running_mask: msg.running_mask,
        fault_mask: msg.fault_mask,
        conveyor_mode: msg.conveyor_mode,
        tower_light_mask: msg.tower_light_mask,
        raw_valid: msg.raw_valid,
        x_mask: msg.x_mask,
        y_mask: msg.y_mask,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      online: msg.online,
        port: msg.port.as_str().into(),
        firmware: msg.firmware.as_str().into(),
      uptime_ms: msg.uptime_ms,
      age_s: msg.age_s,
      rtt_ms: msg.rtt_ms,
      rx_count: msg.rx_count,
      tx_count: msg.tx_count,
      crc_errors_host: msg.crc_errors_host,
      crc_errors_plc: msg.crc_errors_plc,
      nack_count: msg.nack_count,
      retry_count: msg.retry_count,
      dropped_count: msg.dropped_count,
      estop: msg.estop,
      stop_button: msg.stop_button,
      start_button: msg.start_button,
      bumper_left: msg.bumper_left,
      bumper_right: msg.bumper_right,
      charge_contact: msg.charge_contact,
      relay_fault: msg.relay_fault,
      horn: msg.horn,
      sensor_mask: msg.sensor_mask,
      cargo_mask: msg.cargo_mask,
      running_mask: msg.running_mask,
      fault_mask: msg.fault_mask,
        conveyor_mode: msg.conveyor_mode,
      tower_light_mask: msg.tower_light_mask,
      raw_valid: msg.raw_valid,
      x_mask: msg.x_mask,
      y_mask: msg.y_mask,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      online: msg.online,
      port: msg.port.to_string(),
      firmware: msg.firmware.to_string(),
      uptime_ms: msg.uptime_ms,
      age_s: msg.age_s,
      rtt_ms: msg.rtt_ms,
      rx_count: msg.rx_count,
      tx_count: msg.tx_count,
      crc_errors_host: msg.crc_errors_host,
      crc_errors_plc: msg.crc_errors_plc,
      nack_count: msg.nack_count,
      retry_count: msg.retry_count,
      dropped_count: msg.dropped_count,
      estop: msg.estop,
      stop_button: msg.stop_button,
      start_button: msg.start_button,
      bumper_left: msg.bumper_left,
      bumper_right: msg.bumper_right,
      charge_contact: msg.charge_contact,
      relay_fault: msg.relay_fault,
      horn: msg.horn,
      sensor_mask: msg.sensor_mask,
      cargo_mask: msg.cargo_mask,
      running_mask: msg.running_mask,
      fault_mask: msg.fault_mask,
      conveyor_mode: msg.conveyor_mode,
      tower_light_mask: msg.tower_light_mask,
      raw_valid: msg.raw_valid,
      x_mask: msg.x_mask,
      y_mask: msg.y_mask,
    }
  }
}


// Corresponds to agv_interfaces__msg__PlcCmdResult
/// 4.29.0 - kết quả từng lệnh gửi PLC

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PlcCmdResult {

    // This member is not documented.
    #[allow(missing_docs)]
    pub stamp: builtin_interfaces::msg::Time,

    /// CV | LED | HORN | AUX | FORK | STOPALL
    pub command: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub description: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub ok: bool,

    /// rỗng nếu ok; SAFETY_ACTIVE, DESTINATION_OCCUPIED, LINK_LOST, EXPIRED, NO_REPLY...
    pub reason: std::string::String,

    /// từ lúc nhận lệnh tới lúc có kết quả
    pub latency_ms: f32,

}



impl Default for PlcCmdResult {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::PlcCmdResult::default())
  }
}

impl rosidl_runtime_rs::Message for PlcCmdResult {
  type RmwMsg = super::msg::rmw::PlcCmdResult;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.stamp)).into_owned(),
        command: msg.command.as_str().into(),
        description: msg.description.as_str().into(),
        ok: msg.ok,
        reason: msg.reason.as_str().into(),
        latency_ms: msg.latency_ms,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        stamp: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.stamp)).into_owned(),
        command: msg.command.as_str().into(),
        description: msg.description.as_str().into(),
      ok: msg.ok,
        reason: msg.reason.as_str().into(),
      latency_ms: msg.latency_ms,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      stamp: builtin_interfaces::msg::Time::from_rmw_message(msg.stamp),
      command: msg.command.to_string(),
      description: msg.description.to_string(),
      ok: msg.ok,
      reason: msg.reason.to_string(),
      latency_ms: msg.latency_ms,
    }
  }
}


// Corresponds to agv_interfaces__msg__BmsState
/// 4.30.0 - số liệu đầy đủ của pin (BMU). Số chưa biết: float = NaN, int = -1, chuỗi rỗng.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct BmsState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,

    /// có điện áp, dòng, SOC mới trong rx_timeout_s
    pub online: bool,

    /// can | serial | sim
    pub transport: std::string::String,

    /// lý do khi mất liên lạc (tiếng Việt, cho kỹ sư)
    pub detail: std::string::String,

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
    pub part_number: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub cells: i16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fw_version: i16,

}



impl Default for BmsState {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::BmsState::default())
  }
}

impl rosidl_runtime_rs::Message for BmsState {
  type RmwMsg = super::msg::rmw::BmsState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        online: msg.online,
        transport: msg.transport.as_str().into(),
        detail: msg.detail.as_str().into(),
        age_s: msg.age_s,
        rx_count: msg.rx_count,
        tx_count: msg.tx_count,
        error_count: msg.error_count,
        voltage_v: msg.voltage_v,
        current_a: msg.current_a,
        temperature_c: msg.temperature_c,
        soc_pct: msg.soc_pct,
        soh_pct: msg.soh_pct,
        remaining_ah: msg.remaining_ah,
        remaining_wh: msg.remaining_wh,
        time_to_full_min: msg.time_to_full_min,
        time_to_empty_min: msg.time_to_empty_min,
        cycles: msg.cycles,
        charging: msg.charging,
        status_bits: msg.status_bits,
        part_number: msg.part_number.as_str().into(),
        cells: msg.cells,
        fw_version: msg.fw_version,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      online: msg.online,
        transport: msg.transport.as_str().into(),
        detail: msg.detail.as_str().into(),
      age_s: msg.age_s,
      rx_count: msg.rx_count,
      tx_count: msg.tx_count,
      error_count: msg.error_count,
      voltage_v: msg.voltage_v,
      current_a: msg.current_a,
      temperature_c: msg.temperature_c,
      soc_pct: msg.soc_pct,
      soh_pct: msg.soh_pct,
      remaining_ah: msg.remaining_ah,
      remaining_wh: msg.remaining_wh,
      time_to_full_min: msg.time_to_full_min,
      time_to_empty_min: msg.time_to_empty_min,
      cycles: msg.cycles,
      charging: msg.charging,
      status_bits: msg.status_bits,
        part_number: msg.part_number.as_str().into(),
      cells: msg.cells,
      fw_version: msg.fw_version,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      online: msg.online,
      transport: msg.transport.to_string(),
      detail: msg.detail.to_string(),
      age_s: msg.age_s,
      rx_count: msg.rx_count,
      tx_count: msg.tx_count,
      error_count: msg.error_count,
      voltage_v: msg.voltage_v,
      current_a: msg.current_a,
      temperature_c: msg.temperature_c,
      soc_pct: msg.soc_pct,
      soh_pct: msg.soh_pct,
      remaining_ah: msg.remaining_ah,
      remaining_wh: msg.remaining_wh,
      time_to_full_min: msg.time_to_full_min,
      time_to_empty_min: msg.time_to_empty_min,
      cycles: msg.cycles,
      charging: msg.charging,
      status_bits: msg.status_bits,
      part_number: msg.part_number.to_string(),
      cells: msg.cells,
      fw_version: msg.fw_version,
    }
  }
}


