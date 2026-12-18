# Which configuration is this robot running?  Published once by agv_config/config_info_node
# (QoS: reliable + transient_local, depth 1) so any node, the gateway and the ACS can read it late.
builtin_interfaces/Time loaded_at
string schema_version      # layout of agv_config.yaml, e.g. "1"
string model               # product line, e.g. BUSAN_AMR
string robot_name          # e.g. BUSAN_AMR_01
string config_version      # semver written in the config, e.g. 0.1.0
string config_hash         # sha256 (hex) of the resolved configuration: same hash = same behaviour
bool   sources_verified    # false when the files on disk no longer match the generated outputs
string[] warnings          # non-fatal findings of the validator
