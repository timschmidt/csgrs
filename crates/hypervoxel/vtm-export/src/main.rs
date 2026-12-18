//! Extract a triangle display mesh from a VTM model at the finest stored resolution.

use std::{ffi::OsString, fs::File, io::BufReader, path::Path};

use voxelis::{
    Lod,
    io::{export::write_obj, import::read_vtm},
    world::VoxModel,
};

/// Load the input with a 1 GiB interner and use the output file stem as the OBJ object name.
/// Report input errors before opening the destination and propagate output failures.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    #[cfg(feature = "tracy")]
    tracy_client::Client::start();

    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("vtm-export");

    run(&std::env::args_os().skip(1).collect::<Vec<_>>())
}

/// Require two paths and a single-line UTF-8 object name before reading the VTM file.
fn run(args: &[OsString]) -> Result<(), Box<dyn std::error::Error>> {
    let [input, output] = args else {
        return Err("Usage: vtm-export <input.vtm> <output.obj>".into());
    };
    let output = Path::new(output);
    let name = output
        .file_stem()
        .and_then(|stem| stem.to_str())
        .ok_or("output path needs a UTF-8 file stem")?;
    if name.contains(['\r', '\n']) {
        return Err("OBJ object name must fit on one line".into());
    }
    let reader = BufReader::new(File::open(input)?);
    let model: VoxModel<i32> = read_vtm(reader, 1024 * 1024 * 1024, Default::default())?;
    write_obj(name, output, &model, Lod::new(0))?;
    Ok(())
}

/// Reject malformed arguments before an absent input can mask a usage error.
#[test]
fn validate_operands_before_file_access() {
    let mut args = ["Cargo.toml/missing.vtm", "mesh.obj", "extra"].map(OsString::from);
    for slice in [&args[..1], &args[..]] {
        assert!(run(slice).unwrap_err().to_string().starts_with("Usage:"));
    }
    assert!(run(&args[..2]).unwrap_err().is::<std::io::Error>());
    for name in ["x\nv 0 0 0.obj", "x\rf 1 2 3.obj"] {
        args[1] = name.into();
        assert!(
            run(&args[..2])
                .unwrap_err()
                .to_string()
                .contains("one line")
        );
    }
}
