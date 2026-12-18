//! Write triangle display meshes and VTM model files to filesystem paths.

use std::{
    io::{self, Write},
    path::Path,
};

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
/// The object name must fit on one line. Invalid names and I/O failures panic.
/// Use [`write_obj`] to handle these errors.
pub fn export_model_to_obj<T: VoxelTrait, P: AsRef<Path>>(
    name: String,
    path: &P,
    model: &VoxModel<T>,
    lod: Lod,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("export_model_to_obj");

    write_obj(&name, path, model, lod).unwrap();
}

/// Save a greedy display mesh at the requested level to a new or truncated OBJ file.
/// Faces index binary32 positions. Normals are separate records. Adjacent chunks may each contribute
/// their shared interface. The complete mesh is materialized before opening the file.
///
/// Returns [`io::ErrorKind::InvalidInput`] for a name containing CR or LF, which
/// would introduce another OBJ record. Other object-name text is emitted verbatim.
/// Creation, write and flush errors propagate. A failed write may leave partial
/// output. Mesh generation still requires a valid model and level.
pub fn write_obj<T: VoxelTrait>(
    name: &str,
    path: impl AsRef<Path>,
    model: &VoxModel<T>,
    lod: Lod,
) -> io::Result<()> {
    if name.contains(['\r', '\n']) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "OBJ object name must fit on one line",
        ));
    }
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

    let obj_file = std::fs::File::create(path)?;
    let mut writer = std::io::BufWriter::new(obj_file);

    writer.write_all(format!("o {name}\n").as_bytes())?;

    for vertex in mesh_data.vertices.iter() {
        writer.write_fmt(format_args!("v {} {} {}\n", vertex.x, vertex.y, vertex.z))?;
    }

    for normal in mesh_data.normals.iter() {
        writer.write_fmt(format_args!("vn {} {} {}\n", normal.x, normal.y, normal.z))?;
    }

    for index in mesh_data.indices.chunks(3) {
        writer.write_fmt(format_args!(
            "f {} {} {}\n",
            obj_index(index[0]),
            obj_index(index[1]),
            obj_index(index[2])
        ))?;
    }
    writer.flush()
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
/// Use [`write_vtm`] to handle header, compression and file errors.
pub fn export_model_to_vtm<T: VoxelTrait, P: AsRef<Path>>(
    name: String,
    path: &P,
    model: &VoxModel<T>,
) {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("export_model_to_vtm");

    print!("Exporting VTM model to {}", path.as_ref().display(),);

    let file_len = write_vtm(&name, path, model).unwrap();
    match usize::try_from(file_len) {
        Ok(size) => println!(" ({})", ByteSize(size)),
        Err(_) => println!(" ({file_len} B)"),
    }
}

/// Save a compressed VTM 1.0 file and return its length in bytes after flushing.
/// The UTF-8 name must fit in 255 bytes. Invalid placement, name or stored
/// payload length and compression errors are reported before opening the file.
/// File creation, write, flush and metadata errors propagate. Once opened,
/// the destination can be truncated or partially written on failure.
///
/// Compression holds both payloads in memory outside the interner budget.
/// [`VoxModel::serialize`] can still panic for invalid graph data or counts
/// outside the payload format. Custom voxel encoders can also panic.
pub fn write_vtm<T: VoxelTrait>(
    name: &str,
    path: impl AsRef<Path>,
    model: &VoxModel<T>,
) -> io::Result<u64> {
    super::validate_placement(model.chunk_world_size, model.world_bounds)?;
    let name_len = u8::try_from(name.len()).map_err(|_| {
        io::Error::new(
            io::ErrorKind::InvalidInput,
            "VTM names must fit in 255 bytes",
        )
    })?;
    let flags = Flags::DEFAULT;
    let mut data = Vec::new();
    model.serialize(&mut data);

    let mut md5_hasher = Md5::new();
    md5_hasher.update(&data);
    let md5_hash = md5_hasher.finalize();

    let data = if flags.contains(Flags::COMPRESSED) {
        let mut encoder = zstd::stream::Encoder::new(Vec::new(), 7)?;
        std::io::copy(&mut data.as_slice(), &mut encoder)?;
        encoder.finish()?
    } else {
        data
    };

    let stored_len = u32::try_from(data.len()).map_err(|_| {
        io::Error::new(
            io::ErrorKind::FileTooLarge,
            "VTM stored payload exceeds u32",
        )
    })?;
    let mut vox_file = std::fs::File::create(path)?;
    let mut writer = std::io::BufWriter::new(&mut vox_file);

    let max_depth = model.max_depth(Lod::new(0));

    writer.write_all(&VTM_MAGIC)?;
    writer.write_u16::<BigEndian>(VTM_VERSION)?;
    writer.write_u16::<BigEndian>(flags.bits())?;
    writer.write_u8(max_depth.max())?;
    writer.write_f32::<BigEndian>(model.chunk_world_size)?;
    writer.write_u32::<BigEndian>(RESERVED_1)?;
    writer.write_u32::<BigEndian>(RESERVED_2)?;

    let world_bounds = model.world_bounds;
    writer.write_i32::<BigEndian>(world_bounds.x)?;
    writer.write_i32::<BigEndian>(world_bounds.y)?;
    writer.write_i32::<BigEndian>(world_bounds.z)?;

    writer.write_u8(name_len)?;
    writer.write_all(name.as_bytes())?;

    writer.write_all(&md5_hash)?;
    writer.write_u32::<BigEndian>(stored_len)?;
    writer.write_all(&data)?;
    writer.flush()?;

    Ok(writer.get_ref().metadata()?.len())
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
