//! Sample an OBJ triangle surface on a voxel grid and save its VTM model.

use std::{ffi::OsString, fs::File, io::BufReader, path::Path};

use voxelis::{
    MaxDepth,
    io::{
        Obj,
        export::{ByteSize, write_vtm},
    },
};
use voxelis_voxelize::Voxelizer;

/// Read the decimal grid depth supplied on the command line.
fn parse_depth(value: &str) -> Result<MaxDepth, &'static str> {
    let depth = value.parse::<u8>().map_err(|_| "invalid decimal depth")?;
    MaxDepth::try_from(depth)
}

/// Read a positive, finite binary32 edge length in world meters.
fn parse_chunk_size(value: &str) -> Result<f32, &'static str> {
    value
        .parse::<f32>()
        .ok()
        .filter(|n| n.is_finite() && *n > 0.0)
        .ok_or("chunk size must be positive and finite")
}

/// Convert one position-only triangle file to a compressed VTM surface model.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    #[cfg(feature = "tracy")]
    tracy_client::Client::start();

    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("vtm-voxelize");

    run(&std::env::args_os().skip(1).collect::<Vec<_>>())
}

/// Validate the four operands before loading the triangle records. Only the
/// numeric arguments and embedded model name need UTF-8. File and OBJ syntax
/// errors propagate. Unrepresentable chunk indices or pool exhaustion can
/// still panic inside the sampler.
fn run(args: &[OsString]) -> Result<(), Box<dyn std::error::Error>> {
    let [depth, size, input, output] = args else {
        return Err(
            "Usage: vtm-voxelize <max_depth> <chunk_size_in_m> <input.obj> <output.vtm>".into(),
        );
    };
    let max_depth = parse_depth(depth.to_str().ok_or("invalid decimal depth")?)?;
    let chunk_size = parse_chunk_size(size.to_str().ok_or("invalid chunk size")?)?;
    let input = Path::new(input);
    let output = Path::new(output);
    let name = output
        .file_stem()
        .and_then(|s| s.to_str())
        .ok_or("output path needs a UTF-8 file stem")?;
    if name.len() > u8::MAX as usize {
        return Err("VTM names must fit in 255 bytes".into());
    }

    let memory_budget = usize::try_from(16_u64 << 30)
        .map_err(|_| "the 16 GiB interner budget exceeds the host address width")?;

    println!("Max octree depth: {max_depth}");
    println!("Voxels per axis: {}", 1 << max_depth.max());
    println!("Chunk size: {chunk_size}m");
    println!("Memory budget: {memory_budget} bytes");

    println!("Parsing obj file: {}", input.display());
    let obj = Obj::read(BufReader::new(File::open(input)?))?;
    println!("Parsed obj file: {}", input.display());
    println!("Vertices: {}", obj.vertices.len());
    println!("Faces: {}", obj.faces.len());
    println!("Size: {:?}", obj.size);
    println!("AABB: {:?}, {:?}", obj.aabb.0, obj.aabb.1);

    let mut voxelizer = Voxelizer::empty(max_depth, chunk_size, obj, memory_budget);
    voxelizer.voxelize();

    let bytes = write_vtm(name, output, &voxelizer.model)?;
    println!(
        "Exported VTM model to {} ({})",
        output.display(),
        ByteSize(usize::try_from(bytes)?)
    );
    Ok(())
}

/// Check the command line before a mesh or node pool is allocated.
#[cfg(test)]
mod tests {
    use super::{parse_chunk_size, parse_depth, run};

    /// Invalid syntax and unencodable model names take precedence over input I/O.
    #[test]
    fn validate_operands_before_file_access() {
        let mut args = ["1", "1", "Cargo.toml/mesh.obj", "out.vtm"]
            .map(std::ffi::OsString::from)
            .to_vec();
        assert!(
            run(&args[..3])
                .unwrap_err()
                .to_string()
                .starts_with("Usage:")
        );
        args.push("extra".into());
        assert!(run(&args).unwrap_err().to_string().starts_with("Usage:"));
        args.pop();
        assert!(run(&args).unwrap_err().is::<std::io::Error>());
        args[3] = ".".into();
        assert!(run(&args).unwrap_err().to_string().contains("file stem"));
        args[3] = "é".repeat(128).into();
        assert!(run(&args).unwrap_err().to_string().contains("255 bytes"));
    }

    /// An invalid vertex is an input error before any destination access.
    #[test]
    fn malformed_obj_preserves_parser_error() {
        use std::io::Write;
        let path = std::env::temp_dir().join(format!("vtm-bad-{}.obj", std::process::id()));
        let mut file = std::fs::File::create_new(&path).unwrap();
        writeln!(file, "v bad 0 0").unwrap();
        drop(file);
        let result = run(&[
            "1".into(),
            "1".into(),
            path.clone().into_os_string(),
            "Cargo.toml/out.vtm".into(),
        ]);
        std::fs::remove_file(path).unwrap();
        let error = result.unwrap_err().downcast::<std::io::Error>().unwrap();
        assert_eq!(error.kind(), std::io::ErrorKind::InvalidData);
        assert!(error.to_string().contains("line 1"));
    }

    /// Invalid native bytes are allowed in paths but cannot supply a model name or a number.
    #[cfg(unix)]
    #[test]
    fn native_operands_are_checked_without_unicode_panics() {
        use std::{ffi::OsString, os::unix::ffi::OsStringExt};
        for position in 0..4 {
            let mut args = ["1", "1", "Cargo.toml/input", "out.vtm"].map(OsString::from);
            args[position] = OsString::from_vec(b"Cargo.toml/\xff".to_vec());
            assert_eq!(
                run(&args).unwrap_err().is::<std::io::Error>(),
                position == 2
            );
        }
    }

    /// The first excluded byte and whole-byte wraparounds cannot select depth zero.
    #[test]
    fn checked_decimal_depth() {
        assert_eq!(parse_depth("0").unwrap().max(), 0);
        assert_eq!(parse_depth("6").unwrap().max(), 6);
        for invalid in ["7", "255", "256", "262", "-1", "depth"] {
            assert!(parse_depth(invalid).is_err(), "{invalid}");
        }
    }

    /// Reject invalid physical scales before loading or voxelizing the mesh.
    #[test]
    fn chunk_size_has_a_positive_finite_scale() {
        assert_eq!(parse_chunk_size("0.125"), Ok(0.125));
        for invalid in ["-1", "0", "-0.0", "inf", "NaN", "meters"] {
            assert!(parse_chunk_size(invalid).is_err(), "{invalid}");
        }
    }
}
