//! A message type's CDR shape ([`crate::cdr::Type`]) from its rosidl
//! introspection data, for the normalizer. Called once per protected
//! endpoint.

use std::ffi::{c_char, c_void};

use crate::cdr::{Elem, Field, Shape, Type};

/// `rosidl_message_type_support_t`.
#[repr(C)]
pub struct TypeSupport {
    pub typesupport_identifier: *const c_char,
    pub data: *const c_void,
    pub func: Option<unsafe extern "C" fn(*const TypeSupport, *const c_char) -> *const TypeSupport>,
}

/// `rosidl_typesupport_introspection_c__MessageMembers` (the C++ flavour
/// has the same layout). Jazzy added the key flags; `build.rs` says whether
/// this distribution has them.
#[repr(C)]
struct MessageMembers {
    message_namespace: *const c_char,
    message_name: *const c_char,
    member_count: u32,
    size_of: usize,
    #[cfg(rosidl_keys)]
    has_any_key_member: bool,
    members: *const MessageMember,
    init_function: *const c_void,
    fini_function: *const c_void,
}

/// `rosidl_typesupport_introspection_c__MessageMember` (same layout in C++).
#[repr(C)]
struct MessageMember {
    name: *const c_char,
    type_id: u8,
    string_upper_bound: usize,
    members: *const TypeSupport,
    #[cfg(rosidl_keys)]
    is_key: bool,
    is_array: bool,
    array_size: usize,
    is_upper_bound: bool,
    offset: u32,
    default_value: *const c_void,
    size_function: *const c_void,
    get_const_function: *const c_void,
    get_function: *const c_void,
    fetch_function: *const c_void,
    assign_function: *const c_void,
    resize_function: *const c_void,
}

const MESSAGE: u8 = 18;
/// Nesting deeper than this is refused rather than recursed into.
const MAX_DEPTH: usize = 32;

/// The introspection members behind `ts`, C flavour first, then C++.
///
/// # Safety
/// `ts` must be a valid type support handle.
unsafe fn members_of(ts: *const TypeSupport) -> Option<*const MessageMembers> {
    if ts.is_null() {
        return None;
    }
    for id in [
        c"rosidl_typesupport_introspection_c",
        c"rosidl_typesupport_introspection_cpp",
    ] {
        let t = unsafe { &*ts };
        // Already an introspection handle (a nested member's is).
        if !t.typesupport_identifier.is_null()
            && unsafe { std::ffi::CStr::from_ptr(t.typesupport_identifier) } == id
        {
            return (!t.data.is_null()).then_some(t.data.cast());
        }
        if let Some(func) = t.func {
            let h = unsafe { func(ts, id.as_ptr()) };
            if !h.is_null() && !unsafe { (*h).data }.is_null() {
                return Some(unsafe { (*h).data }.cast());
            }
        }
    }
    None
}

unsafe fn fields(m: *const MessageMembers, depth: usize) -> Option<Type> {
    if depth > MAX_DEPTH {
        return None;
    }
    let m = unsafe { &*m };
    let mut out = Vec::with_capacity(m.member_count as usize);
    for i in 0..m.member_count as usize {
        let mm = unsafe { &*m.members.add(i) };
        let elem = if mm.type_id == MESSAGE {
            let inner = unsafe { members_of(mm.members) }?;
            Elem::Message(unsafe { fields(inner, depth + 1) }?)
        } else {
            crate::cdr::elem_of_type_id(mm.type_id)?
        };
        let shape = if !mm.is_array {
            Shape::Single
        } else if mm.array_size > 0 && !mm.is_upper_bound {
            Shape::Array(mm.array_size)
        } else {
            Shape::Sequence
        };
        out.push(Field { elem, shape });
    }
    Some(out)
}

/// The CDR shape of the messages `ts` describes; `None` when its
/// introspection cannot be reached.
///
/// # Safety
/// `ts` must be a valid type support handle, or null.
pub unsafe fn type_of(ts: *const c_void) -> Option<Type> {
    let m = unsafe { members_of(ts.cast()) }?;
    unsafe { fields(m, 0) }
}
