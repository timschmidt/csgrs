//! Write triangle display meshes and VTM model files to filesystem paths.

use std::{io::Write, path::Path};

use byteorder::{BigEndian, WriteBytesExt};
use md5::{Digest, Md5};

use crate::{
    Lod, VoxelTrait,
    spatial::{VoxOpsConfig, VoxOpsMesh, VoxOpsSpatial3D, VoxOpsState},
    utils::mesh::MeshData,
    world::VoxModel,
};

use super::{
    Flags,
    consts::{RESERVED_1, RESERVED_2, VTM_MAGIC, VTM_VERSION},
};

/// Create or truncate an OBJ file and append each occupied chunk's greedy surface
/// at the requested LOD. Each chunk sees empty exterior neighbors, so shared
/// chunk interfaces may appear. Positions and normals are binary32 values printed
/// as decimal records. Faces reference positions with positive one-based indices.
/// The caller supplies the object name as OBJ record text. File I/O failures panic.
pub fn export_model_to_obj<T: VoxelTrait, P: AsRef<Path>>(
    name: String,
    path: &P,
    model: &VoxModel<T>,
    lod: Lod,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("export_model_to_obj");

    let mut mesh_data = MeshData::default();

    let interner = model.get_interner();
    let interner = interner.read();

    for chunk in model.chunks.values() {
        if chunk.is_empty() {
            continue;
        }

        chunk.generate_greedy_mesh_arrays(
            &interner,
            &mut mesh_data,
            chunk.world_position_3d(),
            lod,
        );
    }

    let obj_file = std::fs::File::create(path).unwrap();
    let mut writer = std::io::BufWriter::new(obj_file);

    writer.write_all(format!("o {name}\n").as_bytes()).unwrap();

    for vertex in mesh_data.vertices.iter() {
        writer
            .write_fmt(format_args!("v {} {} {}\n", vertex.x, vertex.y, vertex.z))
            .unwrap();
    }

    for normal in mesh_data.normals.iter() {
        writer
            .write_fmt(format_args!("vn {} {} {}\n", normal.x, normal.y, normal.z))
            .unwrap();
    }

    for index in mesh_data.indices.chunks(3) {
        writer
            .write_fmt(format_args!(
                "f {} {} {}\n",
                obj_index(index[0]),
                obj_index(index[1]),
                obj_index(index[2])
            ))
            .unwrap();
    }
    writer.flush().unwrap();
}

/// Convert an entire zero-based mesh index into the OBJ one-based namespace.
fn obj_index(index: u32) -> u64 {
    u64::from(index) + 1
}

/// Format a native byte count for progress output with binary scale factors.
pub struct ByteSize(
    /// Number of bytes before scaling for display.
    pub usize,
);

impl std::fmt::Display for ByteSize {
    /// Print raw bytes below 1024, then three fractional digits in KB, MB or GB.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.0 < 1024 {
            write!(f, "{} B", self.0)
        } else if self.0 < 1024 * 1024 {
            write!(f, "{:.3} KB", self.0 as f64 / 1024.0)
        } else if self.0 < 1024 * 1024 * 1024 {
            write!(f, "{:.3} MB", self.0 as f64 / (1024.0 * 1024.0))
        } else {
            write!(f, "{:.3} GB", self.0 as f64 / (1024.0 * 1024.0 * 1024.0))
        }
    }
}

/// Write a version 1.0 VTM model with big-endian header fields, a UTF-8 name,
/// an MD5 digest of the uncompressed payload and level-seven Zstandard compression.
/// The name must fit in 255 bytes and the stored payload length must fit in u32.
/// The chunk edge must be positive and finite and local dimensions nonnegative.
/// Header validation and encoding failures panic before opening the destination.
/// I/O failures panic and can leave a partial file after writing begins.
pub fn export_model_to_vtm<T: VoxelTrait, P: AsRef<Path>>(
    name: String,
    path: &P,
    model: &VoxModel<T>,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("export_model_to_vtm");

    print!("Exporting VTM model to {}", path.as_ref().display(),);

    super::validate_placement(model.chunk_world_size, model.world_bounds).unwrap();
    let name_len = u8::try_from(name.len()).expect("VTM names must fit in 255 bytes");
    let flags = Flags::DEFAULT;
    let mut data = Vec::new();
    model.serialize(&mut data);

    let mut md5_hasher = Md5::new();
    md5_hasher.update(&data);
    let md5_hash = md5_hasher.finalize();

    let data = if flags.contains(Flags::COMPRESSED) {
        let mut encoder = zstd::stream::Encoder::new(Vec::new(), 7).unwrap();
        std::io::copy(&mut data.as_slice(), &mut encoder).unwrap();
        encoder.finish().unwrap()
    } else {
        data
    };

    let stored_len = u32::try_from(data.len()).expect("VTM stored payload exceeds u32");
    let mut vox_file = std::fs::File::create(path).unwrap();
    let mut writer = std::io::BufWriter::new(&mut vox_file);

    let max_depth = model.max_depth(Lod::new(0));

    writer.write_all(&VTM_MAGIC).unwrap();
    writer.write_u16::<BigEndian>(VTM_VERSION).unwrap();
    writer.write_u16::<BigEndian>(flags.bits()).unwrap();
    writer.write_u8(max_depth.max()).unwrap();
    writer
        .write_f32::<BigEndian>(model.chunk_world_size)
        .unwrap();
    writer.write_u32::<BigEndian>(RESERVED_1).unwrap();
    writer.write_u32::<BigEndian>(RESERVED_2).unwrap();

    let world_bounds = model.world_bounds;
    writer.write_i32::<BigEndian>(world_bounds.x).unwrap();
    writer.write_i32::<BigEndian>(world_bounds.y).unwrap();
    writer.write_i32::<BigEndian>(world_bounds.z).unwrap();

    writer.write_u8(name_len).unwrap();
    writer.write_all(name.as_bytes()).unwrap();

    writer.write_all(&md5_hash).unwrap();
    writer.write_u32::<BigEndian>(stored_len).unwrap();
    writer.write_all(&data).unwrap();
    writer.flush().unwrap();

    let file_len = writer.get_ref().metadata().unwrap().len();
    match usize::try_from(file_len) {
        Ok(size) => println!(" ({})", ByteSize(size)),
        Err(_) => println!(" ({file_len} B)"),
    }
}

/// Output format boundaries independent of mesh allocation size.
#[cfg(test)]
mod tests {
    use super::obj_index;

    /// The first and last binary mesh indices both have positive OBJ spellings.
    #[test]
    fn obj_positions_cover_full_mesh_index_range() {
        assert_eq!(obj_index(0), 1);
        assert_eq!(obj_index(u32::MAX), 4_294_967_296);
    }
}
