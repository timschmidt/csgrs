//! Extract a triangle display mesh from a VTM model at the finest stored resolution.

use std::{fs::File, io::BufReader, path::PathBuf};

use voxelis::{
    Lod,
    io::{export::export_model_to_obj, import::read_vtm},
    world::VoxModel,
};

/// Load the input with a 1 GiB interner and use the output file stem as the OBJ object name.
/// Report input errors before opening the destination. OBJ write errors still panic.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    #[cfg(feature = "tracy")]
    tracy_client::Client::start();

    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("vtm-export");

    let mut args = std::env::args_os().skip(1);
    let (Some(input), Some(output)) = (args.next(), args.next()) else {
        return Err("Usage: vtm-export <input.vtm> <output.obj>".into());
    };
    let output = PathBuf::from(output);
    let name = output
        .file_stem()
        .and_then(|stem| stem.to_str())
        .ok_or("output path needs a UTF-8 file stem")?;
    let reader = BufReader::new(File::open(input)?);
    let model: VoxModel<i32> = read_vtm(reader, 1024 * 1024 * 1024, Default::default())?;
    export_model_to_obj(name.to_owned(), &output, &model, Lod::new(0));
    Ok(())
}
