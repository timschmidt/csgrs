//! Sample an OBJ triangle surface on a voxel grid and save its VTM model.

use std::path::Path;

use voxelis::{
    MaxDepth,
    io::{Obj, export::export_model_to_vtm},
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

    if std::env::args().len() < 5 {
        eprintln!(
            "Usage: {} <max_depth> <chunk_size_in_m> <input.obj> <output.vtm>",
            std::env::args().next().unwrap()
        );
        std::process::exit(1);
    }

    let max_depth = std::env::args().nth(1).unwrap();
    let chunk_size = std::env::args().nth(2).unwrap();
    let input = std::env::args().nth(3).unwrap();
    let output = std::env::args().nth(4).unwrap();

    let max_depth = parse_depth(&max_depth)?;
    let chunk_size = parse_chunk_size(&chunk_size)?;

    let memory_budget = usize::try_from(16_u64 << 30)
        .map_err(|_| "the 16 GiB interner budget exceeds the host address width")?;

    println!("Max octree depth: {max_depth}");
    println!("Voxels per axis: {}", 1 << max_depth.max());
    println!("Chunk size: {chunk_size}m");
    println!("Memory budget: {memory_budget} bytes");

    let input = Path::new(&input);
    let output = Path::new(&output);

    let name = output.file_stem().unwrap().to_str().unwrap().to_string();

    let obj = Obj::parse(&input);

    let mut voxelizer = Voxelizer::empty(max_depth, chunk_size, obj, memory_budget);
    voxelizer.voxelize();

    export_model_to_vtm(name, &output, &voxelizer.model);
    Ok(())
}

/// CLI depth values must have the same domain as tree depths even when the
/// supplied decimal integer is wider than a byte.
#[cfg(test)]
mod tests {
    use super::{parse_chunk_size, parse_depth};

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
