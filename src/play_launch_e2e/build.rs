//! What differs between the ROS distributions in the C layouts this crate
//! reads. The library is built for one distribution, so each is taken from
//! that distribution's headers (#132):
//!
//! - the size of a publisher GID in `rmw_message_info_t`: 24 bytes on Humble,
//!   16 from Jazzy on;
//! - `cfg(rosidl_keys)`: the introspection structs carry `is_key_` and
//!   `has_any_key_member_`, from Jazzy on. Read without them, the pointer to
//!   a type's members is that flag, and a protected node crashes at start.

use std::{env, fs, path::Path};

const RMW: &str = "include/rmw/rmw/types.h";
const INTROSPECTION: &str = "include/rosidl_typesupport_introspection_c/\
                             rosidl_typesupport_introspection_c/message_introspection.h";
const GID: &str = "#define RMW_GID_STORAGE_SIZE";

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=AMENT_PREFIX_PATH");
    println!("cargo:rerun-if-env-changed=ROS_DISTRO");
    println!("cargo:rustc-check-cfg=cfg(rosidl_keys)");
    let sourced = env::var("AMENT_PREFIX_PATH").unwrap_or_default();
    let prefixes: Vec<String> = sourced
        .split(':')
        .map(str::to_string)
        .chain(env::var("ROS_DISTRO").map(|d| format!("/opt/ros/{d}")))
        .filter(|p| !p.is_empty())
        .collect();
    let header = |file: &str| {
        let path = prefixes
            .iter()
            .map(|p| Path::new(p).join(file))
            .find(|p| p.is_file())?;
        println!("cargo:rerun-if-changed={}", path.display());
        Some(fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display())))
    };
    let (gid_size, keys) = match (header(RMW), header(INTROSPECTION)) {
        (Some(rmw), Some(introspection)) => {
            let size: usize = rmw
                .lines()
                .find_map(|l| l.trim().strip_prefix(GID))
                .and_then(|v| v.trim().trim_end_matches(['u', 'U']).parse().ok())
                .unwrap_or_else(|| panic!("{RMW}: no `{GID} <n>`"));
            (size, introspection.contains("has_any_key_member_"))
        }
        (None, None) => {
            // Where no ROS is installed only the unit tests run.
            println!("cargo:warning=no ROS found: built for Humble's layouts");
            (24, false)
        }
        (rmw, _) => panic!(
            "ROS is only partly installed: no {} under {prefixes:?}",
            if rmw.is_none() { RMW } else { INTROSPECTION }
        ),
    };
    if keys {
        println!("cargo:rustc-cfg=rosidl_keys");
    }
    let out = Path::new(&env::var("OUT_DIR").expect("OUT_DIR")).join("gid_size.rs");
    fs::write(out, format!("{gid_size}\n")).expect("write gid_size.rs");
}
