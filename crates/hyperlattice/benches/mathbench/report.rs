/// One curated report row, identifying estimates without proving workload equivalence.
///
/// The renderer combines a group and operation with one backend label per
/// column. Fixed tables borrow literals. Generated rows own their text.
#[derive(Clone, Copy)]
struct BenchRow<S = &'static str> {
    /// Display label inserted verbatim in a Markdown code span, without escaping.
    title: S,
    /// Criterion group prefix used for estimate lookup, not a validated suite name.
    group: &'static str,
    /// Backend-independent operation suffix in the Criterion registration.
    id: S,
    /// Columns with a matching Criterion registration.
    columns: Columns,
}

/// Backends that actually run a reported operation. Consult this before
/// opening files so obsolete estimates cannot supply or invalidate cells.
#[derive(Clone, Copy)]
enum Columns {
    /// Both native models and all three comparison adapters.
    All,
    /// Binary and authored Hyperreal models only.
    Native,
    /// Numerica, direct MPFR and Atom implementations only.
    Adapters,
    /// Both native models and both floating adapters export binary64.
    WithFloatExport,
}

impl Columns {
    /// Match one of the five driver labels to this row's measurement set.
    fn includes(self, variant: &str) -> bool {
        match variant {
            "hyperreal" | "hyperreal-rational" => !matches!(self, Self::Adapters),
            "numerica128" | "gmp_mpfr128" => !matches!(self, Self::Native),
            "symbolica" => matches!(self, Self::All | Self::Adapters),
            _ => false,
        }
    }
}

/// Builds thirty-six trig/inverse report rows from the shared case names, in order.
///
/// Expands six trig cases into sin/cos, four unit cases into asin/acos/atanh,
/// four real cases into atan/asinh, and four acosh cases into acosh. Titles use
/// operation then case; lookup IDs use case/operation. Case values are not checked
/// or evaluated here.
fn scalar_trig_rows() -> Vec<BenchRow<String>> {
    let mut rows = Vec::new();
    for case in trig_cases() {
        for op in ["sin", "cos"] {
            rows.push(BenchRow {
                columns: Columns::All,
                title: format!("{op} {}", case.name),
                group: "scalar_trig",
                id: format!("{}/{}", case.name, op),
            });
        }
    }
    for case in inverse_unit_cases() {
        for op in ["asin", "acos", "atanh"] {
            rows.push(BenchRow {
                columns: Columns::All,
                title: format!("{op} {}", case.name),
                group: "scalar_trig",
                id: format!("{}/{}", case.name, op),
            });
        }
    }
    for case in inverse_real_cases() {
        for op in ["atan", "asinh"] {
            rows.push(BenchRow {
                columns: Columns::All,
                title: format!("{op} {}", case.name),
                group: "scalar_trig",
                id: format!("{}/{}", case.name, op),
            });
        }
    }
    for case in inverse_acosh_cases() {
        rows.push(BenchRow {
            columns: Columns::All,
            title: format!("acosh {}", case.name),
            group: "scalar_trig",
            id: format!("{}/acosh", case.name),
        });
    }
    rows
}

/// Builds twelve operation/case rows for the supplied group without validating it.
///
/// Orders half, negative_tiny, positive_20 and negative_20, each with sinh/cosh/tanh.
/// The renderer uses this for both construction and explicit-f64 groups; identical
/// IDs do not imply identical output contracts.
fn scalar_hyperbolic_case_rows(group: &'static str) -> Vec<BenchRow<String>> {
    let mut rows = Vec::new();
    for case in ["half", "negative_tiny", "positive_20", "negative_20"] {
        for operation in ["sinh", "cosh", "tanh"] {
            rows.push(BenchRow {
                columns: if group == "scalar_hyperbolic_f64_cases" {
                    Columns::WithFloatExport
                } else {
                    Columns::All
                },
                title: format!("{operation} {case}"),
                group,
                id: format!("{operation}/{case}"),
            });
        }
    }
    rows
}

/// Build the union of the 68 borrowed-operation rows in presentation order.
///
/// The scalar section lists the five native modes and two adapter clone
/// modes per operation. Only the two-borrow mode without an explicit clone
/// is shared. The other forty rows cover vectors, matrices and complex values.
fn borrowed_op_rows() -> Vec<BenchRow<String>> {
    let mut rows = Vec::new();
    for op in ["add", "sub", "mul", "div"] {
        for (mode, columns) in [
            ("owned_ref", Columns::Native),
            ("ref_owned", Columns::Native),
            ("refs", Columns::All),
            ("owned_ref_with_clone", Columns::Native),
            ("ref_owned_with_clone", Columns::Native),
            ("refs_clone_lhs", Columns::Adapters),
            ("refs_clone_rhs", Columns::Adapters),
        ] {
            rows.push(BenchRow {
                columns,
                title: format!("scalar {op} {mode}"),
                group: "borrowed_ops",
                id: format!("scalar {op} {mode}"),
            });
        }
    }
    for dim in ["vec3", "vec4"] {
        for op in ["add refs", "sub refs", "neg ref"] {
            rows.push(BenchRow {
                columns: Columns::All,
                title: format!("{dim} {op}"),
                group: "borrowed_ops",
                id: format!("{dim} {op}"),
            });
        }
        for op in [
            "add_scalar_ref",
            "sub_scalar_ref",
            "mul_scalar_ref",
            "div_scalar_ref",
        ] {
            rows.push(BenchRow {
                columns: Columns::All,
                title: format!("{dim} {op}"),
                group: "borrowed_ops",
                id: format!("{dim} {op}"),
            });
        }
    }
    for dim in ["mat3", "mat4"] {
        for op in ["add refs", "sub refs", "mul refs", "div refs", "neg ref"] {
            rows.push(BenchRow {
                columns: Columns::All,
                title: format!("{dim} {op}"),
                group: "borrowed_ops",
                id: format!("{dim} {op}"),
            });
        }
        for op in [
            "add_scalar_ref",
            "sub_scalar_ref",
            "mul_scalar_ref",
            "div_scalar_ref",
        ] {
            rows.push(BenchRow {
                columns: Columns::All,
                title: format!("{dim} {op}"),
                group: "borrowed_ops",
                id: format!("{dim} {op}"),
            });
        }
    }
    for op in [
        "mat3 transform_vec refs",
        "mat4 transform_vec refs",
        "complex add refs",
        "complex sub refs",
        "complex mul refs",
        "complex div refs",
        "complex neg ref",
        "complex div_real_ref",
    ] {
        rows.push(BenchRow {
            columns: Columns::All,
            title: op.to_owned(),
            group: "borrowed_ops",
            id: op.to_owned(),
        });
    }
    rows
}

/// Use the registration suffix as the lookup key. Expand underscores
/// only in the displayed operation name. Keep backend membership explicit
/// even when two methods differ by a single suffix.
fn operation_rows(group: &'static str, operations: &[(&str, Columns)]) -> Vec<BenchRow<String>> {
    operations
        .iter()
        .map(|&(id, columns)| BenchRow {
            title: id.replace('_', " "),
            group,
            id: id.to_owned(),
            columns,
        })
        .collect()
}

/// The 40 native operations and the adapters’ separate Boolean zero query.
const SCALAR_OP_ROWS: &[(&str, Columns)] = &[
    ("zero", Columns::All),
    ("one", Columns::All),
    ("e", Columns::All),
    ("pi", Columns::All),
    ("tau", Columns::All),
    ("add", Columns::All),
    ("sub", Columns::All),
    ("neg", Columns::All),
    ("mul", Columns::All),
    ("div", Columns::All),
    ("reciprocal", Columns::All),
    ("reciprocal_checked", Columns::Native),
    ("reciprocal_checked_abort", Columns::Native),
    ("pow", Columns::All),
    ("powi", Columns::All),
    ("powi_negative_one", Columns::Native),
    ("exp", Columns::All),
    ("ln", Columns::All),
    ("log10", Columns::All),
    ("log10_abort", Columns::Native),
    ("sqrt", Columns::All),
    ("sin", Columns::All),
    ("cos", Columns::All),
    ("tan", Columns::All),
    ("sinh", Columns::All),
    ("cosh", Columns::All),
    ("tanh", Columns::All),
    ("asin", Columns::All),
    ("asin_abort", Columns::Native),
    ("acos", Columns::All),
    ("acos_abort", Columns::Native),
    ("atan", Columns::All),
    ("atan_abort", Columns::Native),
    ("asinh", Columns::All),
    ("asinh_abort", Columns::Native),
    ("acosh", Columns::All),
    ("acosh_abort", Columns::Native),
    ("atanh", Columns::All),
    ("atanh_abort", Columns::Native),
    ("zero_status", Columns::Native),
    ("is_zero", Columns::Adapters),
];

/// All 20 complex operations. Only native methods have checked variants.
const COMPLEX_OP_ROWS: &[(&str, Columns)] = &[
    ("zero", Columns::All),
    ("one", Columns::All),
    ("i", Columns::All),
    ("conjugate", Columns::All),
    ("norm_squared", Columns::All),
    ("reciprocal", Columns::All),
    ("reciprocal_checked", Columns::Native),
    ("powi", Columns::All),
    ("powi_negative_one", Columns::All),
    ("powi_checked", Columns::Native),
    ("powi_checked_negative_one", Columns::Native),
    ("div_checked", Columns::Native),
    ("div_real_checked", Columns::Native),
    ("from_scalar", Columns::All),
    ("add", Columns::All),
    ("sub", Columns::All),
    ("neg", Columns::All),
    ("mul", Columns::All),
    ("div", Columns::All),
    ("div_real", Columns::All),
];

/// Single varying-input complex multiplication row; the label is not a cold-cache proof.
const COMPLEX_MUL_COLD_ROWS: &[BenchRow] = &[BenchRow {
    columns: Columns::All,
    title: "varying inputs",
    group: "complex_mul_cold",
    id: "varying",
}];

/// Three baseline Vec3 comparison rows from the separate vectors group.
const VECTOR_COMPARISON_ROWS: &[BenchRow] = &[
    BenchRow {
        columns: Columns::All,
        title: "vec3 dot",
        group: "vectors",
        id: "vec3 dot",
    },
    BenchRow {
        columns: Columns::All,
        title: "vec3 magnitude",
        group: "vectors",
        id: "vec3 magnitude",
    },
    BenchRow {
        columns: Columns::All,
        title: "vec3 normalize",
        group: "vectors",
        id: "vec3 normalize",
    },
];

/// All 31 native vector operations and three unguarded Vec3 adapter rows.
const VECTOR_OP_ROWS: &[(&str, Columns)] = &[
    ("vec3 new", Columns::All),
    ("vec3 zero", Columns::All),
    ("vec3 dot_dense", Columns::Adapters),
    ("vec3 magnitude_dense", Columns::Adapters),
    ("vec3 normalize", Columns::Adapters),
    ("vec3 dot_abort", Columns::Native),
    ("vec3 dot_sparse", Columns::Native),
    ("vec3 dot_abort_sparse", Columns::Native),
    ("vec3 dot_abort_dense", Columns::Native),
    ("vec3 magnitude_abort", Columns::Native),
    ("vec3 normalize_checked", Columns::Native),
    ("vec3 normalize_checked_abort", Columns::Native),
    ("vec3 div_scalar_checked", Columns::Native),
    ("vec3 div_scalar_checked_abort", Columns::Native),
    ("vec3 add", Columns::All),
    ("vec3 add_scalar", Columns::All),
    ("vec3 sub", Columns::All),
    ("vec3 sub_scalar", Columns::All),
    ("vec3 neg", Columns::All),
    ("vec3 mul_scalar", Columns::All),
    ("vec3 div_scalar", Columns::All),
    ("vec4 dot_dense", Columns::All),
    ("vec4 dot_sparse", Columns::Native),
    ("vec4 dot_abort_sparse", Columns::Native),
    ("vec4 dot_abort_dense", Columns::Native),
    ("vec4 magnitude_dense", Columns::All),
    ("vec4 normalize", Columns::All),
    ("vec4 add", Columns::All),
    ("vec4 add_scalar", Columns::All),
    ("vec4 sub", Columns::All),
    ("vec4 sub_scalar", Columns::All),
    ("vec4 neg", Columns::All),
    ("vec4 mul_scalar", Columns::All),
    ("vec4 div_scalar", Columns::All),
];

/// Eight baseline matrix comparisons: determinant, inverse, product and transform per size.
///
/// Looks in matrix3/matrix4; specialized transform/fact and targeted-form rows are
/// not inferred from this catalog or from matching backend labels.
const MATRIX_COMPARISON_ROWS: &[BenchRow] = &[
    BenchRow {
        columns: Columns::All,
        title: "mat3 determinant",
        group: "matrix3",
        id: "mat3 determinant",
    },
    BenchRow {
        columns: Columns::All,
        title: "mat3 inverse",
        group: "matrix3",
        id: "mat3 inverse",
    },
    BenchRow {
        columns: Columns::All,
        title: "mat3 mul mat3",
        group: "matrix3",
        id: "mat3 mul mat3",
    },
    BenchRow {
        columns: Columns::All,
        title: "mat3 transform vec3",
        group: "matrix3",
        id: "mat3 transform vec3",
    },
    BenchRow {
        columns: Columns::All,
        title: "mat4 determinant",
        group: "matrix4",
        id: "mat4 determinant",
    },
    BenchRow {
        columns: Columns::All,
        title: "mat4 inverse",
        group: "matrix4",
        id: "mat4 inverse",
    },
    BenchRow {
        columns: Columns::All,
        title: "mat4 mul mat4",
        group: "matrix4",
        id: "mat4 mul mat4",
    },
    BenchRow {
        columns: Columns::All,
        title: "mat4 transform vec4",
        group: "matrix4",
        id: "mat4 transform vec4",
    },
];

/// All 119 native matrix operations. Adapters cover 27 of these rows.
const MATRIX_OP_ROWS: &[(&str, Columns)] = &[
    ("mat3 new", Columns::All),
    ("mat3 zero", Columns::All),
    ("mat3 identity", Columns::All),
    ("mat3 transpose", Columns::All),
    ("mat3 inverse", Columns::All),
    ("mat3 uniform_scale_inverse", Columns::Native),
    ("mat3 known_uniform_scale_inverse", Columns::Native),
    ("mat3 known_diagonal_inverse", Columns::Native),
    ("mat3 known_upper_triangular_inverse", Columns::Native),
    ("mat3 known_lower_triangular_inverse", Columns::Native),
    (
        "mat3 known_upper_triangular_inverse_checked",
        Columns::Native,
    ),
    (
        "mat3 known_lower_triangular_inverse_checked",
        Columns::Native,
    ),
    ("mat3 known_diagonal_div_matrix", Columns::Native),
    ("mat3 known_upper_triangular_div_matrix", Columns::Native),
    ("mat3 known_lower_triangular_div_matrix", Columns::Native),
    ("mat3 known_diagonal_div_vector", Columns::Native),
    ("mat3 known_uniform_diagonal_div_vector", Columns::Native),
    ("mat3 inverse_checked", Columns::Native),
    ("mat3 inverse_checked_abort", Columns::Native),
    ("mat3 powi", Columns::All),
    ("mat3 powi_checked", Columns::Native),
    ("mat3 powi_checked_abort", Columns::Native),
    ("mat3 powi_negative", Columns::Native),
    ("mat3 powi_negative_one", Columns::Native),
    ("mat3 powi_checked_negative", Columns::Native),
    ("mat3 div_scalar_checked", Columns::Native),
    ("mat3 div_scalar_checked_abort", Columns::Native),
    ("mat3 div_matrix_checked", Columns::Native),
    ("mat3 div_matrix_checked_abort", Columns::Native),
    ("mat3 direct_div_matrix_checked", Columns::Native),
    ("mat3 direct_div_matrix_checked_abort", Columns::Native),
    ("mat3 affine_div_matrix_translation", Columns::Native),
    ("mat3 affine_div_matrix", Columns::Native),
    ("mat3 affine_inverse_checked", Columns::Native),
    ("mat3 add", Columns::All),
    ("mat3 add_scalar", Columns::All),
    ("mat3 sub", Columns::All),
    ("mat3 sub_scalar", Columns::All),
    ("mat3 neg", Columns::All),
    ("mat3 mul_scalar", Columns::All),
    ("mat3 div_scalar", Columns::All),
    ("mat3 div_matrix", Columns::All),
    ("mat3 bitxor", Columns::Native),
    ("mat4 zero", Columns::All),
    ("mat4 identity", Columns::All),
    ("mat4 transpose", Columns::All),
    ("mat4 inverse", Columns::All),
    ("mat4 diagonal_inverse", Columns::Native),
    ("mat4 known_translation_inverse", Columns::Native),
    ("mat4 known_translation_div_matrix", Columns::Native),
    ("mat4 known_orthonormal_inverse", Columns::Native),
    ("mat4 known_orthonormal_div_matrix", Columns::Native),
    ("mat4 known_signed_permutation_inverse", Columns::Native),
    ("mat4 known_signed_permutation_div_matrix", Columns::Native),
    ("mat4 known_signed_permutation_transform", Columns::Native),
    ("mat4 known_signed_permutation_batch", Columns::Native),
    ("mat4 uniform_scale_inverse", Columns::Native),
    ("mat4 known_uniform_scale_inverse", Columns::Native),
    ("mat4 known_diagonal_inverse", Columns::Native),
    ("mat4 known_upper_triangular_inverse", Columns::Native),
    ("mat4 known_lower_triangular_inverse", Columns::Native),
    (
        "mat4 known_upper_triangular_inverse_checked",
        Columns::Native,
    ),
    (
        "mat4 known_lower_triangular_inverse_checked",
        Columns::Native,
    ),
    ("mat4 known_diagonal_div_matrix", Columns::Native),
    ("mat4 known_upper_triangular_div_matrix", Columns::Native),
    ("mat4 known_lower_triangular_div_matrix", Columns::Native),
    ("mat4 known_diagonal_div_vector", Columns::Native),
    ("mat4 known_uniform_diagonal_div_vector", Columns::Native),
    ("mat4 known_diagonal_div_vector_direction", Columns::Native),
    (
        "mat4 known_uniform_diagonal_div_vector_direction",
        Columns::Native,
    ),
    (
        "mat4 known_diagonal_div_vector_direction_only",
        Columns::Native,
    ),
    ("mat4 known_diagonal_div_vector_point", Columns::Native),
    (
        "mat4 known_uniform_diagonal_div_vector_point",
        Columns::Native,
    ),
    ("mat4 inverse_checked", Columns::Native),
    ("mat4 inverse_checked_abort", Columns::Native),
    ("mat4 powi", Columns::All),
    ("mat4 powi_checked", Columns::Native),
    ("mat4 powi_checked_abort", Columns::Native),
    ("mat4 powi_negative", Columns::Native),
    ("mat4 powi_negative_one", Columns::Native),
    ("mat4 powi_checked_negative", Columns::Native),
    ("mat4 div_scalar_checked", Columns::Native),
    ("mat4 div_scalar_checked_abort", Columns::Native),
    ("mat4 add", Columns::All),
    ("mat4 add_scalar", Columns::All),
    ("mat4 sub", Columns::All),
    ("mat4 sub_scalar", Columns::All),
    ("mat4 neg", Columns::All),
    ("mat4 mul_scalar", Columns::All),
    ("mat4 div_scalar", Columns::All),
    ("mat4 div_matrix", Columns::All),
    ("mat4 affine_div_matrix_translation", Columns::Native),
    ("mat4 affine_div_matrix_checked", Columns::Native),
    ("mat4 affine_div_matrix_checked_abort", Columns::Native),
    (
        "mat4 affine_div_matrix_translation_checked",
        Columns::Native,
    ),
    (
        "mat4 affine_div_matrix_translation_checked_abort",
        Columns::Native,
    ),
    ("mat4 div_matrix_checked", Columns::Native),
    ("mat4 div_matrix_checked_abort", Columns::Native),
    ("mat4 direct_div_matrix_checked", Columns::Native),
    ("mat4 direct_div_matrix_checked_abort", Columns::Native),
    ("mat4 direct_inverse", Columns::Native),
    ("mat4 direct_inverse_checked", Columns::Native),
    ("mat4 direct_inverse_checked_abort", Columns::Native),
    ("mat4 direct_powi_negative", Columns::Native),
    ("mat4 direct_powi_negative_one", Columns::Native),
    (
        "mat4 translated_diagonal_direction_transform",
        Columns::Native,
    ),
    ("mat4 translated_diagonal_direction_batch", Columns::Native),
    (
        "mat4 translated_diagonal_direction_batch_assumed",
        Columns::Native,
    ),
    ("mat4 identity_direction_transform", Columns::Native),
    ("mat4 identity_point_transform", Columns::Native),
    ("mat4 identity_direction_transform_generic", Columns::Native),
    ("mat4 identity_point_transform_generic", Columns::Native),
    (
        "mat4 translated_diagonal_direction_transform_generic",
        Columns::Native,
    ),
    (
        "mat4 translated_diagonal_point_transform_generic",
        Columns::Native,
    ),
    ("mat4 translated_diagonal_point_batch", Columns::Native),
    (
        "mat4 translated_diagonal_point_batch_assumed",
        Columns::Native,
    ),
    ("mat4 identity_direction_batch_assumed", Columns::Native),
    ("mat4 identity_point_batch_assumed", Columns::Native),
    ("mat4 bitxor", Columns::Native),
];

/// Read an optional Criterion record. Only a missing file is absent.
/// Preserve the failing path for both filesystem and JSON errors.
fn criterion_record(path: &Path) -> io::Result<Option<serde_json::Value>> {
    let file = match fs::File::open(path) {
        Ok(file) => file,
        Err(error) if error.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(error) => {
            return Err(io::Error::new(
                error.kind(),
                format!("{}: {error}", path.display()),
            ));
        }
    };
    serde_json::from_reader(io::BufReader::new(file))
        .map(Some)
        .map_err(|error| {
            io::Error::new(
                error.io_error_kind().unwrap_or(io::ErrorKind::InvalidData),
                format!("{}: {error}", path.display()),
            )
        })
}

/// Read a finite nonnegative median for a registered group, backend and operation.
///
/// Curated function names use ASCII and only slash needs escaping. Criterion
/// replaces it with an underscore and caps each directory component at 64
/// bytes. The selected names have distinct prefixes at that length. At the
/// cap a stored full ID is required to disambiguate a possible truncation.
/// For shorter paths an estimates file alone suffices, but any accompanying
/// metadata must agree. Missing estimates leave a blank. Invalid records
/// stop publication with the offending path.
fn estimate_value(root: &Path, group: &str, variant: &str, id: &str) -> io::Result<Option<f64>> {
    /// Maximum directory component length in the locked Criterion release.
    const DIRECTORY_LIMIT: usize = 64;
    let function = format!("{variant}/{id}");
    let mut directory = function.replace('/', "_");
    directory.truncate(DIRECTORY_LIMIT);
    let sample = root.join(group).join(directory).join("new");
    let path = sample.join("estimates.json");
    let Some(value) = criterion_record(&path)? else {
        return Ok(None);
    };
    let metadata = sample.join("benchmark.json");
    let record = criterion_record(&metadata)?;
    if record.is_some() || function.len() >= DIRECTORY_LIMIT {
        let expected = format!("{group}/{function}");
        if record.as_ref().and_then(|data| data["full_id"].as_str()) != Some(expected.as_str()) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("expected benchmark {expected} in {}", metadata.display()),
            ));
        }
    }
    let median = value["median"]["point_estimate"]
        .as_f64()
        .filter(|ns| ns.is_finite() && *ns >= 0.0)
        .ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("invalid median in {}", path.display()),
            )
        })?;
    // The validated median can still be −0.0. Elapsed time has no signed zero.
    Ok(Some(median.abs()))
}

/// Chooses the stored-estimate root from environment, executable ancestry or cwd.
///
/// CRITERION_HOME wins verbatim, even if empty or nonexistent. Otherwise
/// CARGO_TARGET_DIR is joined with criterion without existence checks. With neither
/// set, uses the nearest executable ancestor containing a criterion directory;
/// inability to obtain the executable or find such an ancestor falls back to
/// relative target/criterion. Relative environment paths use the process cwd in
/// later I/O. No canonicalization, crate-root anchoring or directory creation occurs.
fn criterion_dir() -> std::path::PathBuf {
    if let Some(home) = std::env::var_os("CRITERION_HOME") {
        return std::path::PathBuf::from(home);
    }
    match std::env::var_os("CARGO_TARGET_DIR") {
        Some(path) => std::path::PathBuf::from(path).join("criterion"),
        None => std::env::current_exe()
            .ok()
            .and_then(|exe| {
                exe.ancestors()
                    .find(|dir| dir.join("criterion").is_dir())
                    .map(Path::to_path_buf)
            })
            .unwrap_or_else(|| std::path::PathBuf::from("target"))
            .join("criterion"),
    }
}

/// Format a validated median in ns, us or ms, choosing units before rounding.
/// A missing estimate yields a dash. Mark positive sub-resolution times
/// with an upper bound so they remain distinct from a measured zero.
fn format_duration(ns: Option<f64>) -> String {
    let Some(ns) = ns else {
        return "-".to_string();
    };
    if ns > 0.0 && ns < 0.005 {
        "<0.01 ns".to_owned()
    } else if ns < 1_000.0 {
        format!("{ns:.2} ns")
    } else if ns < 1_000_000.0 {
        format!("{:.2} us", ns / 1_000.0)
    } else {
        format!("{:.2} ms", ns / 1_000_000.0)
    }
}

/// Divide two nonnegative median times. Above one means the numerator took longer.
///
/// A missing operand, zero denominator or overflow yields a dash. A positive
/// quotient below the display resolution gets an upper bound even if division
/// underflows. Only a measured zero numerator can produce `0.00x`.
fn format_ratio(numerator: Option<f64>, denominator: Option<f64>) -> String {
    let (Some(numerator), Some(denominator)) = (numerator, denominator) else {
        return "-".to_owned();
    };
    if denominator == 0.0 {
        return "-".to_owned();
    }
    let ratio = numerator / denominator;
    if !ratio.is_finite() {
        "-".to_owned()
    } else if numerator > 0.0 && ratio < 0.005 {
        "<0.01x".to_owned()
    } else {
        format!("{ratio:.2}x")
    }
}

/// Renders rows in supplied order into a five-backend Markdown timing table.
///
/// Native columns read only hyperreal and hyperreal-rational estimates.
/// External columns use numerica128, gmp_mpfr128 and symbolica. Leave
/// unregistered cells empty even if the result directory contains old estimates.
/// The last three columns divide the first median by each external median. Ratios above
/// one indicate a larger native estimate. Missing values display as dashes and values use
/// the duration/ratio formatters without statistical or workload validation.
/// Set `measured` when at least one listed estimate is present. Propagate
/// read and validation errors before any Markdown is published.
fn render_table<S: AsRef<str>>(
    root: &Path,
    rows: &[BenchRow<S>],
    measured: &mut bool,
) -> io::Result<String> {
    let mut out = String::new();
    out.push_str("| Benchmark | Hyperreal (binary inputs) | Hyperreal (authored inputs) | numerica128 | GMP/MPFR 128 | symbolica | Exact dyadic / numerica128 | Exact dyadic / GMP | Exact dyadic / symbolica |\n");
    out.push_str("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n");
    for row in rows {
        let lookup = |variant| {
            if row.columns.includes(variant) {
                estimate_value(root, row.group, variant, row.id.as_ref())
            } else {
                Ok(None)
            }
        };
        let hyperreal = lookup("hyperreal")?;
        let rational = lookup("hyperreal-rational")?;
        let numerica = lookup("numerica128")?;
        let gmp = lookup("gmp_mpfr128")?;
        let symbolica = lookup("symbolica")?;
        *measured |= [hyperreal, rational, numerica, gmp, symbolica]
            .iter()
            .any(Option::is_some);
        out.push_str(&format!(
            "| `{}` | {} | {} | {} | {} | {} | {} | {} | {} |\n",
            row.title.as_ref(),
            format_duration(hyperreal),
            format_duration(rational),
            format_duration(numerica),
            format_duration(gmp),
            format_duration(symbolica),
            format_ratio(hyperreal, numerica),
            format_ratio(hyperreal, gmp),
            format_ratio(hyperreal, symbolica),
        ));
    }
    Ok(out)
}

/// Build the eleven curated median tables from the configured Criterion directory.
/// Return None when all listed estimates are absent. The files supply durations
/// only. They may span runs and contain no evidence of a common measurement host.
fn render_benchmarks_md(root: &Path) -> io::Result<Option<String>> {
    let mut measured = false;
    let mut out = String::from(
        "## Benchmark Results\n\nStored Criterion median estimates. A dash marks a missing measurement, an unregistered operation or an unavailable ratio.\n\n\
         Binary inputs retain the exact binary64 value. Authored inputs include displayed decimals, exact ratios and symbolic constants. The two native columns can represent different values. The 128 in floating adapter names specifies import precision. Symbolica builds expressions. Ratios compare recorded times without establishing equal work. Only native measurements exercise checked and signal-aware methods. The adapter Boolean zero test and the native three-way zero query are shown separately.\n\n",
    );
    out.push_str("### Real Operations\n\n#### Real Trigonometric And Inverse Comparisons\n\n");
    out.push_str(&render_table(root, &scalar_trig_rows(), &mut measured)?);
    out.push_str("\n#### Forward Hyperbolic Construction Cases\n\n");
    out.push_str(&render_table(
        root,
        &scalar_hyperbolic_case_rows("scalar_hyperbolic_cases"),
        &mut measured,
    )?);
    out.push_str("\n#### Forward Hyperbolic Explicit f64 Output Cases\n\n");
    out.push_str(&render_table(
        root,
        &scalar_hyperbolic_case_rows("scalar_hyperbolic_f64_cases"),
        &mut measured,
    )?);
    out.push_str("\n#### Real API Operations\n\n");
    let mut scalars = operation_rows("scalar_ops", SCALAR_OP_ROWS);
    scalars.push(BenchRow {
        columns: Columns::All,
        title: "exp 128".to_owned(),
        group: "scalar_large_integer_exp",
        id: "exp_128".to_owned(),
    });
    out.push_str(&render_table(root, &scalars, &mut measured)?);
    out.push_str("\n### Complex Operations\n\n");
    out.push_str(&render_table(
        root,
        &operation_rows("complex_ops", COMPLEX_OP_ROWS),
        &mut measured,
    )?);
    out.push_str("\n#### Complex Multiplication With Fresh Inputs\n\n");
    out.push_str(&render_table(root, COMPLEX_MUL_COLD_ROWS, &mut measured)?);
    out.push_str("\n### Vector Operations\n\n#### Vector Comparisons\n\n");
    out.push_str(&render_table(root, VECTOR_COMPARISON_ROWS, &mut measured)?);
    out.push_str("\n#### Vector API Operations\n\n");
    out.push_str(&render_table(
        root,
        &operation_rows("vector_ops", VECTOR_OP_ROWS),
        &mut measured,
    )?);
    out.push_str("\n### Matrix Operations\n\n#### Matrix Comparisons\n\n");
    out.push_str(&render_table(root, MATRIX_COMPARISON_ROWS, &mut measured)?);
    out.push_str("\n#### Matrix API Operations\n\n");
    out.push_str(&render_table(
        root,
        &operation_rows("matrix_ops", MATRIX_OP_ROWS),
        &mut measured,
    )?);
    out.push_str("\n### Borrowed API Operations\n\nNative mixed-ownership rows prepare the owned argument outside timing unless the name ends in `with_clone`. Adapter `refs_clone_lhs` and `refs_clone_rhs` rows time a clone and then borrow it.\n\n");
    out.push_str(&render_table(root, &borrowed_op_rows(), &mut measured)?);
    Ok(measured.then_some(out))
}

/// Refresh the mathbench section of cwd/benchmarks.md from stored medians.
/// HYPERLATTICE_SKIP_BENCHMARK_REPORTS or a test/list/help argument suppresses this writer.
/// An empty selection preserves the document. Report read and publication
/// errors to the caller. The complete catalog has its own destination and gate.
fn update_benchmarks_doc() -> io::Result<()> {
    if env::var_os("HYPERLATTICE_SKIP_BENCHMARK_REPORTS").is_some()
        || env::args_os()
            .skip(1)
            .any(|arg| arg == "--test" || arg == "--list" || arg == "--help")
    {
        return Ok(());
    }
    if let Some(body) = render_benchmarks_md(&criterion_dir())? {
        perf_atlas::benchmark_report::write_binary_section(
            Path::new("benchmarks.md"),
            "Hyperlattice",
            "mathbench",
            &body,
        )?;
    }
    Ok(())
}
