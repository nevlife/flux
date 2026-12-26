//! The optional ROS-message bridge for one schema: `msg_to_frame` / `frame_to_msg`.
//!
//! Kept in its own header and module because it is the one part of a generated adapter that has
//! to include the rosidl-generated message type. Both directions copy every field: this is for
//! code that already holds a ROS message object.

use std::collections::HashMap;
use std::fmt::Write;

use crate::dtypes::DType;
use crate::emit_cpp::{at, guard, namespace};
use crate::flatten::{DYNAMIC_COUNT, LeafKind, PathPart};
use crate::inline::has_gpu_data;
use crate::layout::{Block, DESC_ALIGN, DESC_SIZE, Layout, Placed, walk};
use crate::text::{cpp_ident, py_ident, py_module, snake};

/// `array.array` typecodes `rosidl_generator_py` uses for a primitive sequence. Bool sequences
/// are plain lists there.
fn array_typecode(dtype: DType) -> Option<char> {
    Some(match dtype {
        DType::U8 => 'B',
        DType::I8 => 'b',
        DType::U16 => 'H',
        DType::I16 => 'h',
        DType::U32 => 'I',
        DType::I32 => 'i',
        DType::U64 => 'Q',
        DType::I64 => 'q',
        DType::F32 => 'f',
        DType::F64 => 'd',
        DType::Bool => return None,
    })
}

/// Whether `frame_to_msg` stores a fresh numeric array of its own in the field's slot rather than
/// through rosidl's setter, which copies it again unless `ROS_PYTHON_CHECK_FIELDS` is set and
/// otherwise stores it as it is. Bytes and bools are lists there, which the setter stores as they
/// are.
fn stored(p: &Placed) -> bool {
    let array = match p.kind() {
        LeafKind::Column => true,
        LeafKind::Fixed => p.leaf.count != 1,
        _ => false,
    };
    array && !p.leaf.ros_byte && p.leaf.dtype.is_some_and(|d| d != DType::Bool)
}

/// The field a leaf is, and the message object holding it under `base`.
fn holder(base: &str, path: &[PathPart]) -> (String, String) {
    let (last, outer) = path.split_last().expect("a leaf has a path");
    let PathPart::Name(field) = last else {
        unreachable!("a leaf's path ends in its field name")
    };
    (access(base, outer), field.clone())
}

/// The variable `frame_to_msg` stores the field of a message type through.
fn store_var(alias: &str, field: &str) -> String {
    format!("{alias}__{field}")
}

fn split_type(type_name: &str) -> (&str, &str) {
    type_name.split_once('/').expect("a ROS type is pkg/Name")
}

fn access(base: &str, path: &[PathPart]) -> String {
    let mut out = base.to_owned();
    for part in path {
        match part {
            PathPart::Index(i) => write!(out, "[{i}]").expect("writing to a String"),
            PathPart::Name(n) => {
                out.push('.');
                out.push_str(n);
            }
        }
    }
    out
}

fn label(path: &[PathPart]) -> String {
    access("", path).trim_start_matches('.').to_owned()
}

/// Every nested ROS type the bridge has to name, after the message itself.
fn element_types(layout: &Layout) -> Vec<String> {
    let mut order = vec![layout.type_name()];
    for path in walk(&layout.root) {
        if let Some(et) = &path[path.len() - 1].leaf.elem_type
            && !order.contains(et)
        {
            order.push(et.clone());
        }
    }
    order
}

fn cpp_to_frame(block: &Block, out: &mut Vec<String>, ind: &str, msg: &str, bld: &str, d: usize) {
    for p in &block.placed {
        let n = cpp_ident(&p.name());
        let src = access(msg, &p.leaf.path);
        let count = if p.is_dynamic() {
            format!("{src}.size()")
        } else {
            String::new()
        };
        match p.kind() {
            LeafKind::Fixed if p.leaf.count == 1 => {
                out.push(format!("{ind}{bld}.set__{n}({src});"));
            }
            LeafKind::Fixed => out.push(format!(
                "{ind}{{ auto s = {bld}.{n}(); std::copy_n({src}.begin(), s.size(), s.begin()); }}"
            )),
            LeafKind::Column => out.push(format!(
                "{ind}{{ auto s = {bld}.alloc__{n}({src}.size()); \
                 std::copy_n({src}.begin(), s.size(), s.begin()); }}"
            )),
            LeafKind::String => out.push(format!("{ind}{bld}.set__{n}({src});")),
            LeafKind::StringArray => {
                let i = format!("i{d}");
                out.push(format!("{ind}{bld}.alloc__{n}({count});"));
                out.push(format!(
                    "{ind}for (std::size_t {i} = 0; {i} < {src}.size(); ++{i}) {{"
                ));
                out.push(format!("{ind}  {bld}.set__{n}({i}, {src}[{i}]);"));
                out.push(format!("{ind}}}"));
            }
            LeafKind::Stamp => out.push(format!(
                "{ind}{bld}.set__{n}__stamp({src}.sec, {src}.nanosec);"
            )),
            LeafKind::Header => {
                out.push(format!(
                    "{ind}{bld}.set__{n}__stamp({src}.stamp.sec, {src}.stamp.nanosec);"
                ));
                out.push(format!("{ind}{bld}.set__{n}__frame_id({src}.frame_id);"));
            }
            LeafKind::RecordColumn | LeafKind::Jagged => {
                let (i, arr, elem) = (format!("i{d}"), format!("a{d}"), format!("e{d}"));
                out.push(format!("{ind}{{"));
                out.push(format!("{ind}  auto {arr} = {bld}.alloc__{n}({count});"));
                out.push(format!(
                    "{ind}  for (std::size_t {i} = 0; {i} < {src}.size(); ++{i}) {{"
                ));
                out.push(format!("{ind}    auto {elem} = {arr}[{i}];"));
                let inner = format!("{ind}    ");
                cpp_to_frame(p.elem(), out, &inner, &format!("{src}[{i}]"), &elem, d + 1);
                out.push(format!("{ind}  }}"));
                out.push(format!("{ind}}}"));
            }
        }
    }
}

/// The bytes a writer lays out for one element: its stride, and the slots of every fixed array in
/// it. Building elements builds those arrays before any byte of them is read, so the copy checks
/// this first. Saturates.
fn min_bytes(block: &Block) -> u64 {
    block.placed.iter().fold(block.stride as u64, |sum, p| {
        let n = p.leaf.count as u64;
        let extra = match p.kind() {
            _ if p.is_dynamic() => 0,
            LeafKind::StringArray => n.saturating_mul(DESC_SIZE as u64),
            LeafKind::RecordColumn | LeafKind::Jagged => n.saturating_mul(min_bytes(p.elem())),
            _ => 0,
        };
        sum.saturating_add(extra)
    })
}

/// `min_bytes` of an element block when it is more than its stride, which the copy spends anyway.
fn fixed_arrays_need(elem: &Block) -> Option<u64> {
    let need = min_bytes(elem);
    (need > elem.stride as u64).then_some(need)
}

struct ToMsg<'a> {
    out: &'a mut Vec<String>,
    type_name: &'a str,
    /// Whether any copy spends the read budget, which is then declared.
    spends: bool,
    /// Whether any element copy checks the bytes its fixed arrays need, which is then declared.
    requires: bool,
}

impl ToMsg<'_> {
    fn spend(&mut self, ind: &str, bytes: &str) {
        self.out.push(format!("{ind}spend({bytes});"));
        self.spends = true;
    }

    fn string(&mut self, ind: &str, dst: &str, src: &str) {
        self.out.push(format!("{ind}{{"));
        self.out
            .push(format!("{ind}  const std::string_view s = {src};"));
        self.spend(&format!("{ind}  "), "s.size()");
        self.out.push(format!(
            "{ind}  {dst} = std::string(flux::wire::until_nul(s));"
        ));
        self.out.push(format!("{ind}}}"));
    }

    fn cpp(&mut self, block: &Block, ind: &str, msg: &str, view: &str, depth: usize) {
        for p in &block.placed {
            let n = cpp_ident(&p.name());
            let dst = access(msg, &p.leaf.path);
            match p.kind() {
                LeafKind::Fixed if p.leaf.count == 1 => {
                    self.out.push(format!("{ind}{dst} = {view}.{n}();"));
                }
                // A frame byte is a bool only through as_bool: it may hold any value.
                LeafKind::Fixed if p.leaf.dtype == Some(DType::Bool) => self.out.push(format!(
                    "{ind}{{ auto s = {view}.{n}(); \
                     std::transform(s.begin(), s.end(), {dst}.begin(), flux::wire::as_bool); }}"
                )),
                LeafKind::Fixed => self.out.push(format!(
                    "{ind}{{ auto s = {view}.{n}(); std::copy(s.begin(), s.end(), {dst}.begin()); }}"
                )),
                LeafKind::Column => {
                    let size = p.leaf.dtype.expect("columns have a dtype").size();
                    self.out.push(format!("{ind}{{"));
                    self.out.push(format!("{ind}  auto s = {view}.{n}();"));
                    let bytes = match size {
                        1 => "s.size()".to_owned(),
                        _ => format!("s.size() * {size}"),
                    };
                    self.spend(&format!("{ind}  "), &bytes);
                    self.out.push(format!("{ind}  {dst}.assign(s.begin(), s.end());"));
                    self.out.push(format!("{ind}}}"));
                }
                LeafKind::String => self.string(ind, &dst, &format!("{view}.{n}()")),
                LeafKind::Stamp => {
                    self.out.push(format!("{ind}{dst}.sec = {view}.{n}__sec();"));
                    self.out.push(format!("{ind}{dst}.nanosec = {view}.{n}__nanosec();"));
                }
                LeafKind::Header => {
                    self.out.push(format!("{ind}{dst}.stamp.sec = {view}.{n}__sec();"));
                    self.out.push(format!("{ind}{dst}.stamp.nanosec = {view}.{n}__nanosec();"));
                    let (dst, src) = (format!("{dst}.frame_id"), format!("{view}.{n}__frame_id()"));
                    self.string(ind, &dst, &src);
                }
                LeafKind::StringArray | LeafKind::RecordColumn | LeafKind::Jagged => {
                    let (i, cnt) = (format!("i{depth}"), format!("n{depth}"));
                    let inner = format!("{ind}  ");
                    self.out.push(format!("{ind}{{"));
                    self.out.push(format!("{ind}  const std::size_t {cnt} = {view}.{n}__size();"));
                    let stride = match p.kind() {
                        LeafKind::StringArray => DESC_SIZE,
                        _ => p.elem().stride,
                    };
                    if p.kind() != LeafKind::StringArray
                        && let Some(need) = fixed_arrays_need(p.elem())
                    {
                        self.out.push(format!("{inner}require({cnt}, {need}U);"));
                        self.requires = true;
                    }
                    self.spend(&inner, &format!("{cnt} * {stride}"));
                    if p.is_dynamic() {
                        self.out.push(format!("{ind}  {dst}.resize({cnt});"));
                    } else {
                        // A std::array has no resize, and a clamped copy is a silently wrong
                        // message: refuse a frame whose length disagrees with the schema's N.
                        let (count, tn, lbl) = (p.leaf.count, self.type_name, label(&p.leaf.path));
                        self.out.push(format!("{ind}  if ({cnt} != {count}) {{"));
                        self.out.push(format!(
                            "{ind}    throw std::length_error(\"flux: {tn}.{lbl}: frame holds \" \
                             + std::to_string({cnt}) + \" elements, schema fixes {count}\");"
                        ));
                        self.out.push(format!("{ind}  }}"));
                    }
                    self.out.push(format!(
                        "{ind}  for (std::size_t {i} = 0; {i} < {cnt}; ++{i}) {{"
                    ));
                    let body = format!("{ind}    ");
                    if p.kind() == LeafKind::StringArray {
                        self.string(&body, &format!("{dst}[{i}]"), &format!("{view}.{n}({i})"));
                    } else {
                        let elem = format!("e{depth}");
                        self.out.push(format!("{body}auto {elem} = {view}.{n}({i});"));
                        self.cpp(p.elem(), &body, &format!("{dst}[{i}]"), &elem, depth + 1);
                    }
                    self.out.push(format!("{ind}  }}"));
                    self.out.push(format!("{ind}}}"));
                }
            }
        }
    }
}

/// The root block without its `data` byte array, for the bridge pair that leaves it to the caller
/// (a GPU memory channel's payload, or bytes written in place); `None` without one.
fn without_data(layout: &Layout) -> Option<Block> {
    if !has_gpu_data(layout) {
        return None;
    }
    let mut root = layout.root.clone();
    root.placed
        .retain(|p| !(p.kind() == LeafKind::Column && p.name() == "data"));
    Some(root)
}

/// The two C++ copies over `block`: into a Builder, and out of a View into a message.
fn cpp_bodies(block: &Block, type_name: &str) -> (String, String) {
    let mut to_frame = Vec::new();
    cpp_to_frame(block, &mut to_frame, "  ", "m", "b", 0);
    let mut to_msg = Vec::new();
    let mut emitter = ToMsg {
        out: &mut to_msg,
        type_name,
        spends: false,
        requires: false,
    };
    emitter.cpp(block, "  ", "m", "v", 0);
    let require = if emitter.requires {
        format!(
            r#"  const auto require = [&unread](std::size_t n, std::size_t each) {{
    if (n > unread / each) {{
      throw std::runtime_error("flux: {type_name}: the frame is too short for its elements");
    }}
  }};
"#
        )
    } else {
        String::new()
    };
    let budget = if emitter.spends {
        format!(
            r#"  // A writer never points two descriptors at the same bytes, so a frame whose copy
  // would read more than it holds is built to multiply the copy: refuse it first.
  std::size_t unread = v.budget__();
  const auto spend = [&unread](std::size_t n) {{
    if (n > unread) {{
      throw std::runtime_error("flux: {type_name}: the frame reads the same bytes twice");
    }}
    unread -= n;
  }};
{require}"#
        )
    } else {
        String::new()
    };
    // A message of `data` alone leaves the pair without data nothing to copy.
    if to_frame.is_empty() {
        to_frame.push("  (void)m;\n  (void)b;".to_owned());
    }
    if to_msg.is_empty() {
        to_msg.push("  (void)m;".to_owned());
    }
    (
        to_frame.join("\n"),
        format!("{budget}{}", to_msg.join("\n")),
    )
}

pub fn emit_cpp(layout: &Layout, source: &str) -> String {
    let ns = namespace(layout);
    let snake_name = snake(&layout.name);
    let guard = guard(layout, "_ROS");
    let type_name = layout.type_name();
    let (pkg, name) = split_type(&type_name);
    let ros = format!("{pkg}::msg::{name}");
    let includes = element_types(layout)
        .iter()
        .fold(String::new(), |mut s, t| {
            let (p, n) = split_type(t);
            writeln!(s, "#include \"{p}/msg/{}.hpp\"", snake(n)).expect("writing to a String");
            s
        });
    let (to_frame, to_msg) = cpp_bodies(&layout.root, &type_name);
    let name = &layout.name;
    let pair = without_data(layout).map_or_else(String::new, |root| {
        let (to_frame, to_msg) = cpp_bodies(&root, &type_name);
        format!(
            r#"
// As msg_to_frame and frame_to_msg, but for `data`: the caller writes or reads it in place, or it
// travels apart (a GPU memory channel's payload). frame_to_msg_without_data leaves m.data as it is.
inline void msg_to_frame_without_data(const {ros} & m, {name}::Builder & b)
{{
{to_frame}
}}

inline void frame_to_msg_without_data(const {name}::View & v, {ros} & m)
{{
{to_msg}
  if (!v.ok__()) {{
    throw std::runtime_error("flux: {type_name}: the frame does not match its schema");
  }}
}}

inline {ros} frame_to_msg_without_data(const {name}::View & v)
{{
  {ros} m;
  frame_to_msg_without_data(v, m);
  return m;
}}
"#
        )
    });
    format!(
        r#"// generated by flux_gen from {source} -- do not edit.
#ifndef {guard}
#define {guard}

#include "{ns}/flux/{snake_name}.hpp"
{includes}
#include "flux/ros_adapter.hpp"

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace {ns}::flux_msg
{{

// Copy every field of a {type_name} into a loaned slot. This is the 1-copy path: the
// message owns its own buffers, so nothing can be aliased. Prefer writing into {name}::Builder
// directly when the data has not been built as a ROS message yet.
inline void msg_to_frame(const {ros} & m, {name}::Builder & b)
{{
{to_frame}
}}

// Copy a received frame back out into a ROS message. One copy per subscriber, which is the cost
// flux exists to avoid -- use {name}::View directly unless an existing signature needs
// the message object. A string stops at its first NUL, as rclpy's would.
inline void frame_to_msg(const {name}::View & v, {ros} & m)
{{
{to_msg}
  if (!v.ok__()) {{
    throw std::runtime_error("flux: {type_name}: the frame does not match its schema");
  }}
}}

inline {ros} frame_to_msg(const {name}::View & v)
{{
  {ros} m;
  frame_to_msg(v, m);
  return m;
}}
{pair}
}}  // namespace {ns}::flux_msg

namespace flux
{{
template <>
struct RosAdapter<::{ros}>
{{
  using type = ::{ns}::flux_msg::{name};
}};
}}  // namespace flux

#endif  // {guard}
"#
    )
}

fn py_to_frame(block: &Block, out: &mut Vec<String>, ind: &str, msg: &str, bld: &str, d: usize) {
    for p in &block.placed {
        let n = py_ident(&p.name());
        let src = access(msg, &p.leaf.path);
        // rclpy holds a byte as a one-byte bytes object.
        let byte = p.leaf.ros_byte;
        match p.kind() {
            LeafKind::Fixed if p.leaf.count == 1 && byte => {
                out.push(format!("{ind}{bld}.{n} = {src}[0]"));
            }
            LeafKind::Fixed if p.leaf.count == 1 => out.push(format!("{ind}{bld}.{n} = {src}")),
            LeafKind::Fixed if byte => {
                out.push(format!("{ind}{bld}.{n}[:] = memoryview(b\"\".join({src}))"));
            }
            LeafKind::Fixed => out.push(format!("{ind}{bld}.{n}[:] = {src}")),
            LeafKind::Column if byte => out.push(format!(
                "{ind}{bld}.alloc__{n}(len({src}))[:] = memoryview(b\"\".join({src}))"
            )),
            LeafKind::Column => out.push(format!("{ind}{bld}.alloc__{n}(len({src}))[:] = {src}")),
            LeafKind::String | LeafKind::StringArray => {
                out.push(format!("{ind}{bld}.{n} = {src}"));
            }
            LeafKind::Stamp => out.push(format!(
                "{ind}{bld}.set__{n}__stamp({src}.sec, {src}.nanosec)"
            )),
            LeafKind::Header => {
                out.push(format!(
                    "{ind}{bld}.set__{n}__stamp({src}.stamp.sec, {src}.stamp.nanosec)"
                ));
                out.push(format!("{ind}{bld}.{n}__frame_id = {src}.frame_id"));
            }
            LeafKind::RecordColumn | LeafKind::Jagged => {
                let (src_v, arr, i, elem) = (
                    format!("_s{d}"),
                    format!("_a{d}"),
                    format!("_i{d}"),
                    format!("_e{d}"),
                );
                out.push(format!("{ind}{src_v} = {src}"));
                let count = if p.leaf.count == DYNAMIC_COUNT {
                    format!("len({src_v})")
                } else {
                    String::new()
                };
                out.push(format!("{ind}{arr} = {bld}.alloc__{n}({count})"));
                out.push(format!("{ind}for {i}, {elem} in enumerate({arr}):"));
                let inner = format!("{ind}    ");
                py_to_frame(
                    p.elem(),
                    out,
                    &inner,
                    &format!("{src_v}[{i}]"),
                    &elem,
                    d + 1,
                );
            }
        }
    }
}

struct PyToMsg<'a> {
    out: &'a mut Vec<String>,
    alias: &'a HashMap<String, String>,
    type_name: &'a str,
    /// Whether any copy spends the read budget, which is then declared.
    spends: bool,
    /// Whether any element copy checks the bytes its fixed arrays need, which is then declared.
    requires: bool,
}

impl PyToMsg<'_> {
    /// The variable a `stored` field of `p` is written through.
    fn store(&self, p: &Placed, field: &str) -> String {
        let owner = p.leaf.owner.as_ref().expect("a leaf has an owner");
        store_var(&self.alias[owner], field)
    }

    /// Spends what the copy that follows reads. `Reader.elems` checks the region and copies
    /// nothing, so the budget is spent before the bytes are.
    fn spend(&mut self, ind: &str, bytes: &str) {
        self.out.push(format!("{ind}spend({bytes})"));
        self.spends = true;
    }

    /// Bytes of the region the descriptor at `off` names, in elements of `size` bytes.
    fn region(&mut self, ind: &str, off: &str, size: usize) {
        let n = format!("r.elems({off}, {size}, {size})[1]");
        let bytes = if size == 1 {
            n
        } else {
            format!("{size} * {n}")
        };
        self.spend(ind, &bytes);
    }

    fn string_array(&mut self, ind: &str, off: &str, d: usize) {
        let desc = format!("_d{d}");
        self.out.push(format!(
            "{ind}{desc} = r.elems({off}, {DESC_SIZE}, {DESC_ALIGN})"
        ));
        self.spend(ind, &format!("{DESC_SIZE} * {desc}[1]"));
        self.spend(
            ind,
            &format!(
                "sum(r.elems({desc}[0] + {DESC_SIZE} * i, 1, 1)[1] for i in range({desc}[1]))"
            ),
        );
    }

    fn length_check(&mut self, ind: &str, seq: &str, count: usize, path: &[PathPart]) {
        let (tn, l) = (self.type_name, label(path));
        self.out.push(format!("{ind}if len({seq}) != {count}:"));
        self.out.push(format!(
            "{ind}    raise ValueError(f\"flux: {tn}.{l}: frame holds {{len({seq})}} elements, \
             schema fixes {count}\")"
        ));
    }

    /// `base` reaches the block from the frame start: "" for the root, `_e0._at + ` in an element.
    fn emit(&mut self, block: &Block, ind: &str, msg: &str, view: &str, base: &str, d: usize) {
        for p in &block.placed {
            let n = py_ident(&p.name());
            let dst = access(msg, &p.leaf.path);
            let off = at(base, p.offset);
            // rclpy's C converter asserts on a byte that is not a one-byte bytes object, and on
            // a bool[N] item that is not a Python bool.
            let byte = p.leaf.ros_byte;
            let bytes_of = |raw: &str| format!("[bytes((x,)) for x in {raw}]");
            match p.kind() {
                // Same rule as the C++ side: a fixed-size array cannot hold a disagreeing frame
                // length, and rclpy's own assertion would fire too late and say too little.
                LeafKind::StringArray if !p.is_dynamic() => {
                    let tmp = format!("_t{d}");
                    self.string_array(ind, &off, d);
                    self.out.push(format!("{ind}{tmp} = {view}.{n}"));
                    self.length_check(ind, &tmp, p.leaf.count, &p.leaf.path);
                    self.out.push(format!("{ind}{dst} = {tmp}"));
                }
                LeafKind::Fixed if p.leaf.count == 1 && byte => {
                    self.out.push(format!("{ind}{dst} = bytes(({view}.{n},))"));
                }
                // A View's scalar is already a Python int or float, as rosidl's converter wants.
                LeafKind::Fixed if p.leaf.count == 1 => {
                    self.out.push(format!("{ind}{dst} = {view}.{n}"));
                }
                LeafKind::Column if byte => {
                    self.region(ind, &off, 1);
                    let raw = format!("{view}.{n}.tobytes()");
                    self.out.push(format!("{ind}{dst} = {}", bytes_of(&raw)));
                }
                LeafKind::Fixed if byte => {
                    let raw = format!("{view}.{n}.tobytes()");
                    self.out.push(format!("{ind}{dst} = {}", bytes_of(&raw)));
                }
                LeafKind::Fixed if p.leaf.dtype == Some(DType::Bool) => {
                    self.out.push(format!("{ind}{dst} = {view}.{n}.tolist()"));
                }
                // One copy out of the frame, in the container rclpy holds the field in.
                LeafKind::Column => {
                    let dt = p.leaf.dtype.expect("columns have a dtype");
                    self.region(ind, &off, dt.size());
                    let tc = array_typecode(dt).expect("bool columns are rejected");
                    let (obj, field) = holder(msg, &p.leaf.path);
                    let var = self.store(p, &field);
                    self.out
                        .push(format!("{ind}{var}({obj}, _array(\"{tc}\", {view}.{n}))"));
                }
                // A view would pin the slot for as long as the message lives.
                LeafKind::Fixed => {
                    let (obj, field) = holder(msg, &p.leaf.path);
                    let var = self.store(p, &field);
                    self.out
                        .push(format!("{ind}{var}({obj}, {view}.{n}.copy())"));
                }
                LeafKind::String => {
                    self.region(ind, &off, 1);
                    self.out.push(format!("{ind}{dst} = {view}.{n}"));
                }
                LeafKind::StringArray => {
                    self.string_array(ind, &off, d);
                    self.out.push(format!("{ind}{dst} = {view}.{n}"));
                }
                LeafKind::Stamp => self
                    .out
                    .push(format!("{ind}{dst}.sec, {dst}.nanosec = {view}.{n}__stamp")),
                LeafKind::Header => {
                    self.out.push(format!(
                        "{ind}{dst}.stamp.sec, {dst}.stamp.nanosec = {view}.{n}__stamp"
                    ));
                    self.region(ind, &at(base, p.frame_id_offset()), 1);
                    self.out
                        .push(format!("{ind}{dst}.frame_id = {view}.{n}__frame_id"));
                }
                LeafKind::RecordColumn | LeafKind::Jagged => {
                    let (seq, lst, i, elem) = (
                        format!("_q{d}"),
                        format!("_l{d}"),
                        format!("_i{d}"),
                        format!("_e{d}"),
                    );
                    let et = p.leaf.elem_type.as_ref().expect("elements have a type");
                    let cls = &self.alias[et];
                    self.out.push(format!("{ind}{seq} = {view}.{n}"));
                    if let Some(need) = fixed_arrays_need(p.elem()) {
                        self.out.push(format!("{ind}require(len({seq}), {need})"));
                        self.requires = true;
                    }
                    self.spend(ind, &format!("len({seq}) * {}", p.elem().stride));
                    if !p.is_dynamic() {
                        self.length_check(ind, &seq, p.leaf.count, &p.leaf.path);
                    }
                    self.out
                        .push(format!("{ind}{lst} = [{cls}() for _ in range(len({seq}))]"));
                    self.out
                        .push(format!("{ind}for {i}, {elem} in enumerate({seq}):"));
                    let inner = format!("{ind}    ");
                    let (item, base) = (format!("{lst}[{i}]"), format!("{elem}._at + "));
                    self.emit(p.elem(), &inner, &item, &elem, &base, d + 1);
                    self.out.push(format!("{ind}{dst} = {lst}"));
                }
            }
        }
    }
}

/// The two Python copies over `block`, and whether the reading one raises `WireError`.
fn py_bodies(
    block: &Block,
    alias: &HashMap<String, String>,
    type_name: &str,
) -> (String, String, bool) {
    let mut to_frame = Vec::new();
    py_to_frame(block, &mut to_frame, "    ", "m", "b", 0);
    let mut to_msg = Vec::new();
    let mut emitter = PyToMsg {
        out: &mut to_msg,
        alias,
        type_name,
        spends: false,
        requires: false,
    };
    emitter.emit(block, "    ", "m", "v", "", 0);
    let require = if emitter.requires {
        format!(
            r#"
    def require(n, each):
        if n * each > unread:
            raise WireError("flux: {type_name}: the frame is too short for its elements")
"#
        )
    } else {
        String::new()
    };
    let spends = emitter.spends;
    let budget = if spends {
        format!(
            r#"    # A writer never points two descriptors at the same bytes, so a frame whose copy
    # would read more than it holds is built to multiply the copy: refuse it first.
    r, unread = v._r, v._r.budget()

    def spend(n):
        nonlocal unread
        if n > unread:
            raise WireError("flux: {type_name}: the frame reads the same bytes twice")
        unread -= n
{require}
"#
        )
    } else {
        String::new()
    };
    (
        to_frame.join("\n"),
        format!("{budget}{}", to_msg.join("\n")),
        spends,
    )
}

/// Every `stored` field as (its message type, its name), once each, and whether one is a column.
fn stored_fields(layout: &Layout) -> (Vec<(String, String)>, bool) {
    let (mut out, mut column) = (Vec::new(), false);
    for path in walk(&layout.root) {
        let p = path[path.len() - 1];
        if !stored(p) {
            continue;
        }
        column |= p.kind() == LeafKind::Column;
        let owner = p.leaf.owner.clone().expect("a leaf has an owner");
        let field = holder("", &p.leaf.path).1;
        if !out.contains(&(owner.clone(), field.clone())) {
            out.push((owner, field));
        }
    }
    (out, column)
}

/// The module-level helpers and variables the `stored` fields are written through.
fn py_stores(fields: &[(String, String)], column: bool, alias: &HashMap<String, String>) -> String {
    if fields.is_empty() {
        return String::new();
    }
    let vars = fields
        .iter()
        .map(|(owner, field)| {
            let a = &alias[owner];
            format!("{} = _slot({a}, \"{field}\")", store_var(a, field))
        })
        .collect::<Vec<_>>()
        .join("\n");
    let array = if column {
        r#"

def _array(typecode, view):
    """A copy of `view` in an array.array, as rosidl holds a primitive sequence."""
    a = array.array(typecode)
    a.frombytes(memoryview(view).cast("B"))
    return a
"#
    } else {
        ""
    };
    format!(
        r#"

def _slot(cls, name):
    """How frame_to_msg stores a fresh array of its own in field `name` of a `cls`.

    rosidl keeps the field in the slot `_<name>`. Its setter stores such an array as it is when
    ROS_PYTHON_CHECK_FIELDS=1 and copies it again otherwise, so the slot holds the same either way.
    A class without that slot gets the setter.
    """
    slot = "_" + name
    if slot in getattr(cls, "__slots__", ()):
        return getattr(cls, slot).__set__
    return lambda m, value: setattr(m, name, value)
{array}

{vars}
"#
    )
}

pub fn emit_py(layout: &Layout, source: &str) -> String {
    let (fields, column) = stored_fields(layout);
    let mut types = element_types(layout);
    for (owner, _) in &fields {
        if !types.contains(owner) {
            types.push(owner.clone());
        }
    }
    let alias: HashMap<String, String> = types
        .iter()
        .enumerate()
        .map(|(i, t)| (t.clone(), format!("_Ros{i}")))
        .collect();
    let imports = types
        .iter()
        .map(|t| {
            let (pkg, name) = split_type(t);
            format!("from {pkg}.msg import {name} as {}", alias[t])
        })
        .collect::<Vec<_>>()
        .join("\n");
    let type_name = layout.type_name();
    let root = &alias[&type_name];
    let (to_frame, to_msg, mut raises) = py_bodies(&layout.root, &alias, &type_name);
    let pair = without_data(layout).map_or_else(String::new, |block| {
        let (to_frame, to_msg, spends) = py_bodies(&block, &alias, &type_name);
        raises |= spends;
        // A message of `data` alone leaves the pair nothing to copy.
        let to_frame = if to_frame.is_empty() {
            "    pass".to_owned()
        } else {
            to_frame
        };
        format!(
            r#"

def msg_to_frame_without_data(m, b):
    """As msg_to_frame, but for `data`: the caller writes it in place, or it travels apart (a GPU
    memory channel's payload)."""
{to_frame}


def frame_to_msg_without_data(v, m=None):
    """As frame_to_msg, but for `data`, which it leaves as it is in m."""
    if m is None:
        m = {root}()
{to_msg}
    return m
"#
        )
    });
    let wire_error = if raises {
        "\nfrom flux.wire import WireError\n"
    } else {
        ""
    };
    let module = py_module(&layout.name);
    let stores = py_stores(&fields, column, &alias);
    format!(
        r#""""ROS message bridge for {type_name}.

generated by flux_gen from {source} -- do not edit.

Importing this module pulls in the rclpy message type; the base adapter does not, so code that
never converts a ROS message object needs neither this module nor rclpy.
"""

import array
{wire_error}
{imports}

from .{module} import Builder, View  # noqa: F401

MESSAGE = {root}
{stores}

def msg_to_frame(m, b):
    """Copy every field of a {type_name} into a Builder over a loaned slot.

    The 1-copy path: the message owns its own buffers, so nothing can be aliased. Write into the
    Builder directly when the data has not been built as a ROS message yet.
    """
{to_frame}


def frame_to_msg(v, m=None):
    """Copy a received frame back out into a ROS message.

    One copy per subscriber, which is the cost flux exists to avoid -- read the View directly
    unless an existing signature needs the message object.
    """
    if m is None:
        m = {root}()
{to_msg}
    return m
{pair}"#
    )
}
