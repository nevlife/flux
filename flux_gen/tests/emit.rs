//! Generator logic behind the emitted adapters. The generated-code round trips live in Python.

mod common;

use common::{one_element, test_registry};
use flux_gen::emit_cpp::guard;
use flux_gen::emit_ros::{emit_cpp, emit_py};
use flux_gen::fingerprint::fingerprint;
use flux_gen::flatten::flatten_message;
use flux_gen::layout::build_layout;
use flux_gen::parse::parse_msg;
use flux_gen::text::{cpp_ident, py_ident, py_module};

#[test]
fn ros_bridge_refuses_a_fixed_length_mismatch() {
    // The frame's length is data; the schema's T[N] is not. The generated bridge must refuse a
    // frame that disagrees instead of clamping or half-copying. One throw/raise per
    // length-carrying fixed leaf: names and pair.
    let reg = test_registry();
    let flat = flatten_message(reg.get("FixedNames").unwrap(), &reg).unwrap();
    let layout = build_layout(&flat).unwrap();
    let cpp = emit_cpp(&layout, "test/msg/FixedNames.msg");
    assert!(!cpp.contains("std::min"));
    assert_eq!(cpp.matches("throw std::length_error").count(), 2);
    assert!(cpp.contains("#include <stdexcept>"));
    let py = emit_py(&layout, "test/msg/FixedNames.msg");
    assert_eq!(py.matches("raise ValueError").count(), 2);
}

#[test]
fn ros_bridge_checks_the_bytes_of_fixed_arrays_before_it_builds_elements() {
    // An element's string[2] and Tensor[2] are one descriptor each in the frame but two strings
    // and two tensors once built, so a stride-only budget lets a short frame build far more than
    // it holds. Elements without fixed arrays need no such check.
    let reg = test_registry();
    let emitted = |text: &str| {
        let msg = parse_msg(text, "Outer", None, Some("test")).unwrap();
        let layout = build_layout(&flatten_message(&msg, &reg).unwrap()).unwrap();
        (
            emit_cpp(&layout, "Outer.msg"),
            emit_py(&layout, "Outer.msg"),
        )
    };
    let (cpp, py) = emitted("FixedNames[] rosters\n");
    assert_eq!(cpp.matches("require(n").count(), 1);
    assert!(cpp.contains("const auto require"));
    assert_eq!(py.matches("require(len(").count(), 1);
    assert!(py.contains("def require"));
    let (cpp, py) = emitted("Tensor[] tensors\n");
    assert!(!cpp.contains("require"));
    assert!(!py.contains("require"));
}

#[test]
fn infinite_and_nan_constants_are_spelled_so_they_compile() {
    // rosidl reads `inf` and `nan`; Python's repr() spells them as names neither language has.
    let msg = parse_msg(
        "float64 UP=inf\nfloat32 DOWN=-inf\nfloat64 NONE=nan\nuint8 x\n",
        "Limits",
        None,
        Some("test"),
    )
    .unwrap();
    let layout = build_layout(&flatten_message(&msg, &test_registry()).unwrap()).unwrap();
    let cpp = flux_gen::emit_cpp::emit(&layout, "Limits.msg");
    assert!(cpp.contains("UP = std::numeric_limits<double>::infinity();"));
    assert!(cpp.contains("DOWN = -std::numeric_limits<float>::infinity();"));
    assert!(cpp.contains("NONE = std::numeric_limits<double>::quiet_NaN();"));
    assert!(cpp.contains("#include <limits>"));
    let py = flux_gen::emit_py::emit(&layout, "Limits.msg");
    assert!(py.contains("UP = float('inf')"));
    assert!(py.contains("DOWN = -float('inf')"));
    assert!(py.contains("NONE = float('nan')"));
}

#[test]
fn constants_stay_out_of_the_fingerprint() {
    // Adding a constant must not move the fingerprint: it is not wire data, so a peer built
    // before it was added still reads the same bytes and must still meet this one.
    let reg = test_registry();
    let body = "uint16 code\nfloat64[] values\n";
    let with_extra = format!("uint16 EXTRA = 9\n{body}");
    let flat_of = |text: &str| {
        let msg = parse_msg(text, "Status", None, Some("test")).unwrap();
        flatten_message(&msg, &reg).unwrap()
    };
    let (bare, withc) = (flat_of(body), flat_of(&with_extra));
    assert!(!withc.constants.is_empty() && bare.constants.is_empty());
    assert_eq!(bare.leaves, withc.leaves);
    assert_eq!(
        fingerprint(&bare.leaves, &bare.type_name()),
        fingerprint(&withc.leaves, &withc.type_name())
    );
}

#[test]
fn header_guards_keep_package_and_message_apart() {
    // Upper-casing the snake name gave a/FluxPose and a_flux/Pose one guard, so including both
    // silently dropped the second header.
    let layout = |text: &str, name: &str, pkg: &str| {
        let msg = parse_msg(text, name, None, Some(pkg)).unwrap();
        build_layout(&flatten_message(&msg, &test_registry()).unwrap()).unwrap()
    };
    let (a, b) = (
        layout("uint8 x\n", "FluxPose", "a"),
        layout("uint8 x\n", "Pose", "a_flux"),
    );
    assert_ne!(guard(&a, ""), guard(&b, ""));
    let (foo, foo_ros) = (
        layout("uint8 x\n", "Foo", "p"),
        layout("uint8 x\n", "FooRos", "p"),
    );
    assert_ne!(guard(&foo, "_ROS"), guard(&foo_ros, ""));
}

#[test]
fn names_are_escaped_where_the_language_needs_it_and_nowhere_else() {
    for kw in [
        "static_cast",
        "thread_local",
        "and_eq",
        "co_await",
        "requires",
        "linux",
        "errno",
    ] {
        assert_eq!(cpp_ident(kw), format!("{kw}_"));
    }
    assert_eq!(cpp_ident("data"), "data");
    // A field np or self needs no escape in Python: renaming it there alone made the Python
    // attribute differ from the C++ accessor and the ROS field.
    assert_eq!(py_ident("np"), "np");
    assert_eq!(py_ident("self"), "self");
    assert_eq!(py_ident("lambda"), "lambda_");
    assert_eq!(py_module("Global"), "global_");
    assert_eq!(py_module("PointCloud2"), "point_cloud2");
}

#[test]
fn a_tensor_message_is_matched_by_its_fields_alone() {
    // DLPack's fields in any order and under any package get the tensor accessors; one field
    // off in name, type or nesting, or one field more, and the message is an ordinary one.
    const BODY: &str = "uint8 dtype_code\nuint8 dtype_bits\nuint16 dtype_lanes\nint64[] shape\n\
                        int64[] strides\nuint64 byte_offset\nuint8[] data\n";
    let mut reg = test_registry();
    let dtype = parse_msg("uint8 code\n", "Dtype", None, Some("mine")).unwrap();
    reg.add(dtype, false).unwrap();
    let layout = |text: &str| {
        let msg = parse_msg(text, "T", None, Some("mine")).unwrap();
        build_layout(&flatten_message(&msg, &reg).unwrap()).unwrap()
    };
    let fixture = build_layout(&flatten_message(reg.get("DlTensor").unwrap(), &reg).unwrap());
    assert_eq!(fixture.unwrap().tensor_at(), layout(BODY).tensor_at());
    let mut reordered: Vec<&str> = BODY.lines().collect();
    reordered.reverse();
    let at = layout(&reordered.join("\n")).tensor_at().unwrap();
    assert_eq!(at.len(), 7);
    for off in [
        BODY.replace("uint8[] data", "byte[] data"),
        BODY.replace("uint16 dtype_lanes", "uint32 dtype_lanes"),
        BODY.replace("int64[] strides", "int64[2] strides"),
        BODY.replace("uint64 byte_offset", "uint64 offset"),
        format!("{BODY}uint32 extra\n"),
        BODY.replace("uint8 dtype_code\n", "Dtype dtype\n"),
        BODY.replace("uint8 dtype_code", "uint8[1] dtype_code"),
    ] {
        assert_eq!(layout(&off).tensor_at(), None, "{off}");
    }
    let (py, cpp) = (
        flux_gen::emit_py::emit(&layout(BODY), "T.msg"),
        flux_gen::emit_cpp::emit(&layout(BODY), "T.msg"),
    );
    assert!(
        py.contains("TENSOR_AT__ = (") && py.contains("def alloc_tensor__(self, dtype, shape)")
    );
    assert!(cpp.contains("kTensorAt{") && cpp.contains("as_tensor__() const noexcept"));
    let plain = layout("int64[] shape\nuint8[] data\n");
    assert!(!flux_gen::emit_py::emit(&plain, "T.msg").contains("tensor"));
    assert!(!flux_gen::emit_cpp::emit(&plain, "T.msg").contains("Tensor"));
}

#[test]
fn only_a_root_data_of_bytes_gets_the_bridge_without_data_and_the_gpu_flag() {
    // The pair leaves the root `data` to the caller (written in place, or a GPU memory channel's
    // payload); a `data` nested deeper or of wider elements is an ordinary field.
    let emitted = |text: &str| {
        let msg = parse_msg(text, "Carried", None, Some("p")).unwrap();
        let layout = build_layout(&flatten_message(&msg, &test_registry()).unwrap()).unwrap();
        (
            flux_gen::emit_cpp::emit(&layout, "p/msg/Carried.msg"),
            flux_gen::emit_py::emit(&layout, "p/msg/Carried.msg"),
            emit_cpp(&layout, "p/msg/Carried.msg"),
            emit_py(&layout, "p/msg/Carried.msg"),
        )
    };
    let without = |ros: &str, tail: &str| {
        let at = ros.find(tail).expect("the pair is emitted");
        ros[at..].to_owned()
    };
    for data in ["uint8[] data\n", "byte[] data\n", "int8[] data\n"] {
        let (cpp, py, cpp_ros, py_ros) = emitted(&format!("uint32 seq\nstring name\n{data}"));
        assert!(
            cpp.contains("static constexpr bool kGpuData = true;"),
            "{data}"
        );
        assert!(py.contains("GPU_DATA__ = True"), "{data}");
        let cpp_pair = without(&cpp_ros, "inline void msg_to_frame_without_data(");
        assert!(
            cpp_pair.contains("set__name") && !cpp_pair.contains("m.data"),
            "{data}"
        );
        assert!(cpp_pair.contains("inline p::msg::Carried frame_to_msg_without_data("));
        let py_pair = without(&py_ros, "def msg_to_frame_without_data(");
        assert!(
            py_pair.contains("b.name = m.name") && !py_pair.contains("m.data"),
            "{data}"
        );
        assert!(py_pair.contains("def frame_to_msg_without_data(v, m=None):"));
    }
    for text in ["float32[] data\n", "uint8[4] data\n", "Vec3 data\n"] {
        let (cpp, py, cpp_ros, py_ros) = emitted(text);
        assert!(
            cpp.contains("static constexpr bool kGpuData = false;"),
            "{text}"
        );
        assert!(py.contains("GPU_DATA__ = False"), "{text}");
        assert!(!cpp_ros.contains("without_data") && !py_ros.contains("without_data"));
    }
    // A message of data alone still compiles warning-free: its pair names what it does not use.
    let (_, _, cpp_ros, py_ros) = emitted("uint8[] data\n");
    assert!(cpp_ros.contains("(void)m;\n  (void)b;"));
    assert!(without(&py_ros, "def msg_to_frame_without_data(").contains("    pass\n"));
}

#[test]
fn the_cpp_bridge_names_the_adapter_of_its_ros_type() {
    let msg = parse_msg("uint8 x\n", "Carried", None, Some("p")).unwrap();
    let layout = build_layout(&flatten_message(&msg, &test_registry()).unwrap()).unwrap();
    let cpp = emit_cpp(&layout, "p/msg/Carried.msg");
    assert!(cpp.contains("#include \"flux/ros_adapter.hpp\""));
    assert!(cpp.contains(
        "struct RosAdapter<::p::msg::Carried>\n{\n  using type = ::p::flux_msg::Carried;\n};"
    ));
}

#[test]
fn the_py_bridge_stores_a_fresh_numeric_array_in_its_slot() {
    // rosidl's setter copies an array.array or an ndarray once more unless ROS_PYTHON_CHECK_FIELDS
    // is set, so frame_to_msg writes the one copy it made to the field's slot, through the type
    // that holds the field. A byte or bool field is a list, which the setter stores as it is.
    let mut reg = test_registry();
    let inner = parse_msg("float64[2] v\nuint16[] w\n", "Inner", None, Some("q")).unwrap();
    reg.add(inner, false).unwrap();
    let text = "uint8[] data\nfloat32[] ranges\nfloat64[3] block\nbyte[] raw\nbyte[2] pair\n\
                bool[2] flags\nuint8 one\nq/Inner inner\nq/Inner[] many\n";
    let msg = parse_msg(text, "Carrier", None, Some("p")).unwrap();
    let layout = build_layout(&flatten_message(&msg, &reg).unwrap()).unwrap();
    let py = emit_py(&layout, "p/msg/Carrier.msg");
    for line in [
        "from q.msg import Inner as _Ros1\n",
        "_Ros0__data = _slot(_Ros0, \"data\")\n",
        "_Ros1__v = _slot(_Ros1, \"v\")\n",
        "    _Ros0__data(m, _array(\"B\", v.data))\n",
        "    _Ros0__ranges(m, _array(\"f\", v.ranges))\n",
        "    _Ros0__block(m, v.block.copy())\n",
        "    _Ros1__v(m.inner, v.inner__v.copy())\n",
        "    _Ros1__w(m.inner, _array(\"H\", v.inner__w))\n",
        "        _Ros1__v(_l0[_i0], _e0.v.copy())\n",
        "    m.raw = [bytes((x,)) for x in v.raw.tobytes()]\n",
        "    m.pair = [bytes((x,)) for x in v.pair.tobytes()]\n",
        "    m.flags = v.flags.tolist()\n",
        "    m.one = v.one\n",
    ] {
        assert!(py.contains(line), "{line}");
    }
    // Once per field of a type, however many places reach it.
    assert_eq!(py.matches(" = _slot(").count(), 5);
    assert!(!py.contains("array.array(\"") && !py.contains(".tobytes())"));

    let fixed = parse_msg("float64[9] k\nuint8 x\n", "Fixed", None, Some("p")).unwrap();
    let py = emit_py(
        &build_layout(&flatten_message(&fixed, &reg).unwrap()).unwrap(),
        "F.msg",
    );
    assert!(py.contains("def _slot(") && !py.contains("def _array("));
    let scalar = parse_msg("uint8 x\nbool[2] b\n", "Scalar", None, Some("p")).unwrap();
    let py = emit_py(
        &build_layout(&flatten_message(&scalar, &reg).unwrap()).unwrap(),
        "S.msg",
    );
    assert!(!py.contains("_slot") && !py.contains("_array"));
}

#[test]
fn a_one_element_array_gets_the_accessors_of_an_array() {
    // As a T[N]: a span in C++, an array in Python, at the root and in nested messages and
    // elements. Its ROS field is an array of one, which the bridges copy as one.
    let reg = one_element("[1]");
    let layout = build_layout(&flatten_message(reg.get("t/One").unwrap(), &reg).unwrap()).unwrap();
    let cpp = flux_gen::emit_cpp::emit(&layout, "One.msg");
    let py = flux_gen::emit_py::emit(&layout, "One.msg");
    let (cpp_ros, py_ros) = (emit_cpp(&layout, "One.msg"), emit_py(&layout, "One.msg"));
    for line in [
        "float s() const noexcept { return r_.get<float>(0); }",
        "void set__s(float v) noexcept { w_.put<float>(0, v); }",
        "flux::wire::Span<const float> one() const noexcept { return r_.block<float>(4, 1); }",
        "flux::wire::Span<float> one() noexcept { return w_.block<float>(4, 1); }",
        "flux::wire::Span<const bool> flag() const noexcept { return r_.block<bool>(16, 1); }",
        "flux::wire::Span<std::uint8_t> raw() noexcept { return w_.block<std::uint8_t>(17, 1); }",
        "flux::wire::Span<const double> part__v() const noexcept { return r_.block<double>(",
        "flux::wire::Span<double> part_one__0__v() noexcept { return w_.block<double>(",
        "flux::wire::Span<const double> v() const noexcept { return r_->block<double>(at_ + 0, 1); }",
        "flux::wire::Span<std::uint16_t> code() noexcept { return w_->block<std::uint16_t>(at_ + 12, 1); }",
    ] {
        assert!(cpp.contains(line), "{line}");
    }
    for name in [
        "one",
        "flag",
        "raw",
        "letter",
        "part__v",
        "part_one__0__v",
        "v",
        "code",
    ] {
        assert!(!cpp.contains(&format!("set__{name}(")), "{name}");
        assert!(!py.contains(&format!("_set__{name}(")), "{name}");
    }
    for line in [
        "        return self._r.get(0, np.float32)\n",
        "        return self._r.block(4, np.float32, 1)\n",
        "        return self._w.block_view(4, np.float32, 1)\n",
        "        return self._r.block(self._at + 0, np.float64, 1)\n",
        "        return self._w.block_view(self._at + 12, np.uint16, 1)\n",
    ] {
        assert!(py.contains(line), "{line}");
    }
    for line in [
        "  b.set__s(m.s);\n",
        "  { auto s = b.one(); std::copy_n(m.one.begin(), s.size(), s.begin()); }\n",
        "  { auto s = v.one(); std::copy(s.begin(), s.end(), m.one.begin()); }\n",
        "  { auto s = v.flag(); std::transform(s.begin(), s.end(), m.flag.begin(), flux::wire::as_bool); }\n",
        "  { auto s = b.part_one__0__v(); std::copy_n(m.part_one[0].v.begin(), s.size(), s.begin()); }\n",
        "      { auto s = e0.code(); std::copy(s.begin(), s.end(), m.items[i0].code.begin()); }\n",
    ] {
        assert!(cpp_ros.contains(line), "{line}");
    }
    for line in [
        "    b.s = m.s\n",
        "    b.one[:] = m.one\n",
        "    b.raw[:] = memoryview(b\"\".join(m.raw))\n",
        "    _Ros0__one(m, v.one.copy())\n",
        "    m.flag = v.flag.tolist()\n",
        "    m.raw = [bytes((x,)) for x in v.raw.tobytes()]\n",
        "    m.s = v.s\n",
    ] {
        assert!(py_ros.contains(line), "{line}");
    }
}
