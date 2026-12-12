//! Complete public normalized-region extrusion and STEP consumer.
#[path = "../tests/support/region_extrusion.rs"]
mod extrusion;

use hypercurve::OffsetCap;
use std::error::Error;

/// Run each cap and path direction through exact exchange and save both the STEP text and the revalidated native archive.
fn main() -> Result<(), Box<dyn Error>> {
    let directory = std::env::args_os().nth(1).ok_or("output directory")?;
    let directory = std::path::Path::new(&directory);
    std::fs::create_dir_all(directory)?;
    for cap in [OffsetCap::Butt, OffsetCap::Round] {
        for reverse in [false, true] {
            let name = format!("{cap:?}-reverse-{reverse}");
            let (step, native) = extrusion::round_trip(cap, reverse)?;
            std::fs::write(directory.join(format!("{name}.step")), &step)?;
            std::fs::write(directory.join(format!("{name}.json")), &native)?;
            println!(
                "case={name} outcome=certified step_bytes={} native_bytes={}",
                step.len(),
                native.len()
            );
        }
    }
    Ok(())
}
