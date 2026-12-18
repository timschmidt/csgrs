//! Read VTM file headers and materialize their voxel model payloads.

use std::{
    io::{self, BufReader, Read},
    path::Path,
};

use byteorder::{BigEndian, ReadBytesExt};
use glam::IVec3;
use md5::{Digest, Md5};

use crate::{MaxDepth, VoxInterner, VoxelTrait, world::VoxModel};

use super::{
    Flags,
    consts::{VTM_MAGIC, VTM_VERSION},
    invalid,
};

/// Placement and buffering choices for [`read_vtm`]. By default the
/// stored scale applies and there is no separate decoded size limit.
#[derive(Clone, Copy, Default)]
pub struct VtmReadOptions {
    /// Override the chunk edge in world units. Both the stored and
    /// replacement lengths must be finite and strictly positive.
    pub target_chunk_world_size: Option<f32>,
    /// Inclusive limit on the uncompressed payload, excluding the header.
    /// The decoder may read one extra byte to detect an overrun. This
    /// limits neither decoder workspace nor the installed model.
    pub max_payload_bytes: Option<usize>,
}

/// Buffer bytes as they arrive. A declared length alone must never cause
/// a model-sized reservation. Probe one byte past a configured limit.
fn decoded_bytes(mut reader: impl Read, limit: Option<usize>) -> io::Result<Vec<u8>> {
    let mut bytes = Vec::new();
    if let Some(limit) = limit {
        reader
            .take((limit as u64).saturating_add(1))
            .read_to_end(&mut bytes)?;
        if bytes.len() > limit {
            return Err(io::Error::new(
                io::ErrorKind::FileTooLarge,
                "VTM payload exceeds decoded byte limit",
            ));
        }
    } else {
        reader.read_to_end(&mut bytes)?;
    }
    Ok(bytes)
}

/// Read one VTM 1.0 record with plain or Zstandard-compressed data.
/// Choose `T` to match the writer's material encoding. The header does
/// not identify it. The two reserved words and UTF-8 name are discarded.
/// MD5 checks the uncompressed payload only and provides no authentication.
///
/// On success a borrowed reader is positioned immediately after the stored
/// bytes. On failure the reader may be partway through the record.
/// The node budget includes the empty slot. Decoded bytes, Zstandard state,
/// parsing tables, maps and scratch storage consume additional memory.
/// Host allocation failure and panics in custom voxel code remain possible.
///
/// # Errors
///
/// Invalid options or an unrepresentable pool budget give `InvalidInput`.
/// Invalid header fields or a digest mismatch give `InvalidData`. Exceeding
/// the decoded byte limit gives `FileTooLarge`. I/O, decompression and
/// [`VoxModel::read_payload`] errors propagate, including `OutOfMemory`
/// when the requested node pool cannot hold the reachable model.
pub fn read_vtm<T: VoxelTrait>(
    mut reader: impl Read,
    memory_budget: usize,
    options: VtmReadOptions,
) -> io::Result<VoxModel<T>> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("read_vtm");

    VoxInterner::<T>::node_capacity(memory_budget)
        .map_err(|reason| io::Error::new(io::ErrorKind::InvalidInput, reason))?;
    if options
        .target_chunk_world_size
        .is_some_and(|size| !size.is_finite() || size <= 0.0)
    {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "invalid target chunk size",
        ));
    }

    let mut magic = [0; VTM_MAGIC.len()];
    reader.read_exact(&mut magic)?;
    if magic != VTM_MAGIC {
        return Err(invalid("invalid VTM marker"));
    }
    if reader.read_u16::<BigEndian>()? != VTM_VERSION {
        return Err(invalid("unsupported VTM version"));
    }
    let flags = Flags::from_bits(reader.read_u16::<BigEndian>()?)
        .ok_or_else(|| invalid("unknown VTM flags"))?;
    let max_depth = MaxDepth::try_from(reader.read_u8()?).map_err(invalid)?;
    let stored_size = reader.read_f32::<BigEndian>()?;
    let _reserved_1 = reader.read_u32::<BigEndian>()?;
    let _reserved_2 = reader.read_u32::<BigEndian>()?;
    let world_bounds = IVec3::new(
        reader.read_i32::<BigEndian>()?,
        reader.read_i32::<BigEndian>()?,
        reader.read_i32::<BigEndian>()?,
    );
    super::validate_placement(stored_size, world_bounds)?;
    let mut name = [0; u8::MAX as usize];
    let name = &mut name[..usize::from(reader.read_u8()?)];
    reader.read_exact(name)?;
    std::str::from_utf8(name).map_err(|err| io::Error::new(io::ErrorKind::InvalidData, err))?;

    let mut digest = [0; 16];
    reader.read_exact(&mut digest)?;
    let stored_bytes = reader.read_u32::<BigEndian>()?;
    let mut stored = reader.take(u64::from(stored_bytes));
    let data = if flags.contains(Flags::COMPRESSED) {
        decoded_bytes(
            zstd::stream::Decoder::new(&mut stored)?,
            options.max_payload_bytes,
        )?
    } else {
        decoded_bytes(&mut stored, options.max_payload_bytes)?
    };
    if stored.limit() != 0 {
        return Err(io::Error::new(
            io::ErrorKind::UnexpectedEof,
            "short VTM payload",
        ));
    }
    if digest != Md5::digest(&data).as_slice() {
        return Err(invalid("VTM payload checksum mismatch"));
    }

    let size = options.target_chunk_world_size.unwrap_or(stored_size);
    let mut model = VoxModel::empty(max_depth, size, memory_budget);
    model.world_bounds = world_bounds;
    model.read_payload(&data)?;
    Ok(model)
}

/// Open a file and load its first VTM 1.0 record without a decoded size cap.
/// The node budget excludes decompression and parsing storage.
///
/// # Panics
///
/// Panics on file or model errors. Use [`read_vtm`] with a buffered file
/// to handle failures or set a decoded byte limit.
pub fn import_model_from_vtm<T: VoxelTrait, P: AsRef<Path>>(
    path: &P,
    memory_budget: usize,
    target_chunk_world_size: Option<f32>,
) -> VoxModel<T> {
    #[cfg(feature = "tracy")]
    let _span = tracy_client::span!("import_model_from_vtm");

    let reader = BufReader::new(std::fs::File::open(path).unwrap());
    read_vtm(
        reader,
        memory_budget,
        VtmReadOptions {
            target_chunk_world_size,
            ..Default::default()
        },
    )
    .unwrap()
}
