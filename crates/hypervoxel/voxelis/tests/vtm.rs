//! Public VTM integer framing and model interchange contracts.
#![cfg(feature = "vtm")]

use std::io::{BufReader, Read};
use voxelis::io::varint::{
    decode_varint, decode_varint_u32, decode_varint_u32_from_reader, encode_varint,
    encode_varint_u32,
};

/// VTM 1.0 admits exactly the two low-bit words. Raw retention,
/// truncation, complementation and subtraction have distinct domains.
#[test]
fn vtm_flags_preserve_the_header_word_and_reject_reserved_bits() {
    use voxelis::io::Flags;

    assert_eq!(Flags::NONE.bits().to_be_bytes(), [0, 0]);
    assert_eq!(Flags::DEFAULT.bits().to_be_bytes(), [0, 1]);
    assert_eq!(Flags::DEFAULT, Flags::COMPRESSED);
    for word in 0..=u16::MAX {
        let flags = Flags::from_bits_retain(word);
        assert_eq!(flags.bits(), word);
        assert_eq!(Flags::from_bits(word), (word <= 1).then_some(flags));
        assert_eq!(Flags::from_bits_truncate(word).bits(), word & 1);
        assert_eq!(
            Flags::from_bits(word),
            <Flags as bitflags::Flags>::from_bits(word)
        );
        assert_eq!(<Flags as bitflags::Flags>::bits(&flags), word);
        assert!(flags.contains(Flags::NONE));
        assert_eq!(flags == Flags::NONE, word == 0);
        assert_eq!(flags | Flags::NONE, flags);
        assert_eq!(flags.contains(Flags::COMPRESSED), word & 1 != 0);
        assert_eq!((flags - Flags::COMPRESSED).bits(), word & !1);
        assert_eq!(
            (flags - Flags::from_bits_retain(0xa000)).bits(),
            word & !0xa000
        );
        assert_eq!((!flags).bits(), !word & 1);
        assert_eq!((flags ^ Flags::COMPRESSED).bits(), word ^ 1);
        assert_eq!((flags | Flags::COMPRESSED).bits(), word | 1);
        assert_eq!((flags & Flags::COMPRESSED).bits(), word & 1);
        assert_eq!(flags.into_iter().collect::<Flags>(), flags);
    }
}

/// The encoding alias has a name but does not produce a second
/// iteration item. An unknown high bit survives numeric formatting.
#[test]
fn vtm_flags_distinguish_declared_names_and_iteration() {
    use bitflags::Flags as _;
    use voxelis::io::Flags;

    let names = <Flags as bitflags::Flags>::FLAGS
        .iter()
        .map(|flag| (flag.name(), flag.value().bits()))
        .collect::<Vec<_>>();
    assert_eq!(names, [("NONE", 0), ("COMPRESSED", 1), ("DEFAULT", 1)]);
    assert_eq!(Flags::from_name("DEFAULT"), Some(Flags::COMPRESSED));
    assert_eq!(Flags::NONE.into_iter().next(), None);
    let flags = <Flags as bitflags::Flags>::from_bits_retain(0xa001);
    assert_eq!(<Flags as bitflags::Flags>::bits(&flags), 0xa001);
    assert_eq!(
        flags.iter_names().collect::<Vec<_>>(),
        [("COMPRESSED", Flags::COMPRESSED)]
    );
    assert_eq!(
        flags
            .into_iter()
            .map(|item| item.bits())
            .collect::<Vec<_>>(),
        [1, 0xa000]
    );
    assert_eq!(format!("{flags:b}"), "1010000000000001");
    assert_eq!(format!("{flags:o}"), "120001");
    assert_eq!(format!("{flags:x}"), "a001");
    assert_eq!(format!("{flags:X}"), "A001");
    let raw = Flags::from_bits_retain(0x000f);
    assert_eq!(format!("{raw:b} {raw:o} {raw:x} {raw:X}"), "1111 17 f F");
}

/// Compound operations work on the complete diagnostic word. In particular,
/// subtraction must clear matching reserved bits without truncating the others.
#[test]
fn vtm_flag_assignments_preserve_unrelated_bits() {
    use voxelis::io::Flags;

    for word in 0..=u16::MAX {
        let flags = Flags::from_bits_retain(word);
        let mask = word.rotate_left(7) ^ 0xa001;
        let other = Flags::from_bits_retain(mask);
        let mut combined = flags;
        combined |= other;
        assert_eq!(combined.bits(), word | mask);
        assert_eq!(combined, flags | other);
        let mut common = flags;
        common &= other;
        assert_eq!(common.bits(), word & mask);
        assert_eq!(common, flags & other);
        let mut unique = flags;
        unique ^= other;
        assert_eq!(unique.bits(), word ^ mask);
        assert_eq!(unique, flags ^ other);
        let mut remaining = flags;
        remaining -= other;
        assert_eq!(remaining.bits(), word & !mask);
        assert_eq!(remaining, flags - other);
        let mut extended = flags;
        extended.extend([other, Flags::NONE]);
        assert_eq!(extended, combined);
        assert_eq!([flags, other].into_iter().collect::<Flags>(), combined);
    }
}

/// Debug output distinguishes the empty word from a reserved bit and names
/// the compression bit only once. Numeric formatting preserves width and prefix.
#[test]
fn vtm_flag_diagnostics_distinguish_empty_named_and_reserved_bits() {
    use voxelis::io::Flags;

    assert_eq!(format!("{:?}", Flags::NONE), "Flags(0x0)");
    assert_eq!(format!("{:?}", Flags::DEFAULT), "Flags(COMPRESSED)");
    let reserved = Flags::from_bits_retain(0xa000);
    assert_eq!(format!("{reserved:?}"), "Flags(0xa000)");
    let mixed = reserved | Flags::COMPRESSED;
    assert_eq!(format!("{mixed:?}"), "Flags(COMPRESSED | 0xa000)");
    assert_eq!(format!("{mixed:#?}"), "Flags(\n    COMPRESSED | 0xa000,\n)");
    assert_eq!(format!("{mixed:#08X}"), "0x00A001");
    assert_eq!(format!("{mixed:#020b}"), "0b001010000000000001");
}

/// Reject each reserved flag at the 16-byte header boundary, even when
/// compression is set. Only the two valid words can advance to the depth.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn vtm_encoding_is_validated_before_reading_depth() {
    use std::io::ErrorKind::InvalidData;
    use voxelis::io::import::read_vtm;

    let mut frame = *b"VoxTreeModel\x01\x00\x00\x00\xff";
    for word in 0..=u16::MAX {
        frame[14..16].copy_from_slice(&word.to_be_bytes());
        let mut reader = &frame[..];
        let error = read_vtm::<u8>(&mut reader, 4096, Default::default())
            .err()
            .unwrap();
        assert_eq!(error.kind(), InvalidData, "word {word:#06x}");
        // The depth byte is deliberately invalid, so both paths fail.
        assert_eq!(reader.len(), usize::from(word > 1), "word {word:#06x}");
    }
}

/// Both u32 input adapters must consume exactly the current field, including
/// its first impossible group. A one-byte reader buffer exercises refills.
#[test]
fn u32_terminal_group_preserves_width_and_cursor() {
    for last in 0..=u8::MAX {
        let bytes = [0x81, 0x80, 0x80, 0x80, last, 42];
        let expected = (last < 16).then(|| 1 | (u32::from(last) << 28));
        let mut iter = bytes.iter();
        assert_eq!(decode_varint_u32(&mut iter), expected, "terminal {last}");
        assert_eq!(iter.as_slice(), &[42]);
        let mut reader = BufReader::with_capacity(1, bytes.as_slice());
        assert_eq!(
            decode_varint_u32_from_reader(&mut reader),
            expected,
            "terminal {last}"
        );
        let mut next = [0];
        reader.read_exact(&mut next).unwrap();
        assert_eq!(next, [42]);
    }
}

/// Check the partial final group at the actual machine width. A continuation
/// in that group cannot consume the next framed integer.
#[test]
fn native_terminal_group_stops_at_word_width() {
    let groups = usize::BITS.div_ceil(7) as usize;
    let shift = 7 * (groups - 1);
    let last_max = (usize::MAX >> shift) as u8;
    for last in 0..=u8::MAX {
        let mut bytes = vec![0xff; groups - 1];
        bytes.extend([last, 42]);
        let expected =
            (last <= last_max).then(|| (usize::from(last) << shift) | ((1_usize << shift) - 1));
        let mut iter = bytes.iter();
        assert_eq!(decode_varint(&mut iter), expected, "terminal {last}");
        assert_eq!(iter.as_slice(), &[42]);
    }
}

/// Use literal wire values and every truncated prefix of the longest u32.
/// Redundant high zero groups inside the width remain accepted.
#[test]
fn wire_values_and_truncation() {
    for (value, expected) in [
        (0, &[0][..]),
        (127, &[127]),
        (128, &[0x80, 1]),
        (300, &[0xac, 2]),
        (u32::MAX, &[0xff, 0xff, 0xff, 0xff, 0x0f]),
    ] {
        assert_eq!(encode_varint_u32(value), expected);
        assert_eq!(encode_varint(value as usize), expected);
        assert_eq!(decode_varint_u32(&mut expected.iter()), Some(value));
        assert_eq!(decode_varint(&mut expected.iter()), Some(value as usize));
        for end in 0..expected.len() {
            assert_eq!(decode_varint_u32(&mut expected[..end].iter()), None);
            assert_eq!(decode_varint(&mut expected[..end].iter()), None);
            assert_eq!(
                decode_varint_u32_from_reader(&mut BufReader::new(&expected[..end])),
                None
            );
        }
    }
    assert_eq!(decode_varint_u32(&mut [0x80, 0].iter()), Some(0));
    let full = encode_varint(usize::MAX);
    assert_eq!(full.len(), usize::BITS.div_ceil(7) as usize);
    assert_eq!(decode_varint(&mut full.iter()), Some(usize::MAX));
}

/// A name is measured in UTF-8 bytes. A rejected name must leave the
/// existing destination intact even when its character count would fit.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn invalid_name_preserves_existing_destination() {
    use voxelis::{MaxDepth, io::export::export_model_to_vtm, world::VoxModel};
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("model.vtm");
    std::fs::write(&path, b"previous model").unwrap();
    let model = VoxModel::<u8>::empty(MaxDepth::new(1), 2.0, 4096);
    assert!(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| export_model_to_vtm(
            "é".repeat(128),
            &path,
            &model
        )))
        .is_err()
    );
    let error = voxelis::io::export::write_vtm(&"é".repeat(128), &path, &model).unwrap_err();
    assert_eq!(error.kind(), std::io::ErrorKind::InvalidInput);
    assert_eq!(std::fs::read(path).unwrap(), b"previous model");
}

/// Write a mixed chunk and an empty chunk, inspect the file framing, then
/// exercise local reads and an edit in a freshly loaded model.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn exported_header_and_reloaded_sites() {
    use glam::IVec3;
    use md5::{Digest, Md5};
    use voxelis::{
        MaxDepth,
        io::{export::export_model_to_vtm, import::import_model_from_vtm},
        spatial::{VoxOpsRead, VoxOpsWrite},
        world::VoxModel,
    };
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("model.vtm");
    let mut model =
        VoxModel::<u16>::with_dimensions(MaxDepth::new(1), 4.0, IVec3::new(2, 1, 1), 65536);
    let handle = model.get_interner();
    model
        .chunks
        .get_mut(&IVec3::X)
        .unwrap()
        .set(&mut handle.write(), IVec3::Y, 0x1234);
    let name = format!("{}x", "é".repeat(127));
    export_model_to_vtm(name.clone(), &path, &model);
    let bytes = std::fs::read(&path).unwrap();
    let checked = dir.path().join("checked.vtm");
    let size = voxelis::io::export::write_vtm(&name, &checked, &model).unwrap();
    assert_eq!(size, bytes.len() as u64);
    assert_eq!(std::fs::read(checked).unwrap(), bytes);
    assert_eq!(&bytes[..12], b"VoxTreeModel");
    assert_eq!(&bytes[12..17], &[1, 0, 0, 1, 1]);
    assert_eq!(&bytes[17..21], &4.0_f32.to_be_bytes());
    assert_eq!(&bytes[21..29], &[0; 8]);
    assert_eq!(&bytes[29..41], &[0, 0, 0, 2, 0, 0, 0, 1, 0, 0, 0, 1]);
    assert_eq!(bytes[41], 255);
    assert_eq!(&bytes[42..297], name.as_bytes());
    let stored_size = u32::from_be_bytes(bytes[313..317].try_into().unwrap());
    assert_eq!(stored_size as usize, bytes.len() - 317);
    let payload = zstd::decode_all(&bytes[317..]).unwrap();
    assert_eq!(&bytes[297..313], &Md5::digest(&payload)[..]);
    // One big-endian leaf, one branch, child slot y=1 (mask bit 2).
    assert_eq!(
        &payload[..14],
        &[0, 0, 0, 1, 1, 0x12, 0x34, 0, 0, 0, 1, 2, 4, 1]
    );
    for compressed in [true, false] {
        if !compressed {
            let mut plain = bytes[..313].to_vec();
            plain[15] = 0;
            plain.extend_from_slice(&(payload.len() as u32).to_be_bytes());
            plain.extend_from_slice(&payload);
            std::fs::write(&path, plain).unwrap();
        }
        let mut replay = import_model_from_vtm::<u16, _>(&path, 65536, Some(8.0));
        assert_eq!(replay.chunk_world_size, 8.0);
        assert_eq!(replay.world_bounds, IVec3::new(2, 1, 1));
        let handle = replay.get_interner();
        let mut store = handle.write();
        assert_eq!(replay.chunks[&IVec3::ZERO].get(&store, IVec3::Y), None);
        let chunk = replay.chunks.get_mut(&IVec3::X).unwrap();
        assert_eq!(chunk.get(&store, IVec3::Y), Some(0x1234));
        assert_eq!(chunk.get(&store, IVec3::X), None);
        chunk.set(&mut store, IVec3::X, 0xabcd);
        assert_eq!(chunk.get(&store, IVec3::X), Some(0xabcd));
        assert_eq!(chunk.get(&store, IVec3::Y), Some(0x1234));
    }
}

/// A chunk-only payload needs no pattern storage. An overflowing root ID
/// must never be interpreted as the valid empty sentinel at slot zero.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn model_root_id_must_fit_the_wire_type() {
    use glam::IVec3;
    use voxelis::{MaxDepth, spatial::VoxOpsState, world::VoxModel};
    let mut payload = vec![0; 12];
    payload[11] = 1;
    payload.extend_from_slice(b"VoxTreeChunk");
    payload.extend_from_slice(&[0; 12]);
    payload.extend_from_slice(&[0x80, 0x80, 0x80, 0x80, 0x10]);
    let mut model = VoxModel::<u8>::empty(MaxDepth::new(0), 1.0, 4096);
    assert!(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| model.deserialize(&payload)))
            .is_err()
    );
    assert!(model.chunks.is_empty());
    payload.truncate(payload.len() - 5);
    payload.push(0);
    model.deserialize(&payload);
    assert!(model.chunks[&IVec3::ZERO].is_empty());
}

/// Linux's full device rejects even a small buffered write. Both exporters
/// must observe that failure before reporting success.
#[cfg(all(target_os = "linux", feature = "numeric_voxel_impls"))]
#[test]
fn exporters_surface_final_flush_errors() {
    use std::{os::unix::fs::FileTypeExt, path::Path};
    use voxelis::{
        Lod, MaxDepth,
        io::export::{export_model_to_obj, export_model_to_vtm},
        world::VoxModel,
    };
    let full = Path::new("/dev/full");
    if !full
        .metadata()
        .is_ok_and(|m| m.file_type().is_char_device())
    {
        return;
    }
    let model = VoxModel::<u8>::empty(MaxDepth::new(0), 1.0, 4096);
    assert!(voxelis::io::export::write_obj("model", full, &model, Lod::new(0)).is_err());
    assert!(voxelis::io::export::write_vtm("model", full, &model).is_err());
    assert!(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| export_model_to_obj(
            "model".into(),
            &full,
            &model,
            Lod::new(0)
        )))
        .is_err()
    );
    assert!(
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| export_model_to_vtm(
            "model".into(),
            &full,
            &model
        )))
        .is_err()
    );
}

/// Wrap explicit graph bytes in a version 1.0 header without the model writer.
/// Nonzero reserved words and a two-byte name exercise the header offsets.
#[cfg(feature = "numeric_voxel_impls")]
fn vtm_frame(payload: &[u8], compressed: bool) -> Vec<u8> {
    use md5::{Digest, Md5};

    let mut frame = b"VoxTreeModel".to_vec();
    frame.extend([1, 0, 0, u8::from(compressed), 0]);
    frame.extend(2.5_f32.to_be_bytes());
    frame.extend([0xff; 8]);
    for bound in [3_i32, 2, 1] {
        frame.extend(bound.to_be_bytes());
    }
    frame.extend([2, 0xc3, 0xa9]);
    frame.extend(Md5::digest(payload));
    let stored = if compressed {
        zstd::encode_all(payload, 1).unwrap()
    } else {
        payload.to_vec()
    };
    frame.extend(u32::try_from(stored.len()).unwrap().to_be_bytes());
    frame.extend(stored);
    frame
}

/// Both encodings consume exactly one record even through one-byte refills.
/// The decoded byte limit is inclusive and independent of stored compression.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn vtm_reader_consumes_one_frame_and_enforces_decoded_size() {
    use voxelis::io::import::{VtmReadOptions, read_vtm};

    let plain = vtm_frame(&[0; 12], false);
    for compressed in [false, true] {
        let frame = vtm_frame(&[0; 12], compressed);
        let mut options = VtmReadOptions {
            max_payload_bytes: Some(11),
            ..Default::default()
        };
        assert_eq!(
            read_vtm::<u8>(&frame[..], 4096, options)
                .err()
                .unwrap()
                .kind(),
            std::io::ErrorKind::FileTooLarge
        );
        options.max_payload_bytes = Some(12);
        let pair = [frame, plain.clone()].concat();
        let mut reader = BufReader::with_capacity(1, pair.as_slice());
        let model = read_vtm::<u8>(&mut reader, 4096, options).unwrap();
        assert_eq!(model.chunk_world_size, 2.5);
        assert_eq!(model.world_bounds, glam::IVec3::new(3, 2, 1));
        assert!(model.chunks.is_empty());
        options.target_chunk_world_size = Some(1.25);
        let next = read_vtm::<u8>(&mut reader, 4096, options).unwrap();
        assert_eq!(next.chunk_world_size, 1.25);
        assert!(reader.get_ref().is_empty());
        assert!(reader.buffer().is_empty());
    }
}

/// Truncation anywhere, even after a complete compressed stream with an
/// overstated length, must fail. A declared u32 length cannot demand a buffer.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn vtm_reader_rejects_incomplete_storage_and_broken_compression() {
    use voxelis::io::import::read_vtm;

    for compressed in [false, true] {
        let mut frame = vtm_frame(&[0; 12], compressed);
        for end in 0..frame.len() {
            assert!(
                read_vtm::<u8>(&frame[..end], 4096, Default::default()).is_err(),
                "{end}"
            );
        }
        frame[60..64].copy_from_slice(&u32::MAX.to_be_bytes());
        assert_eq!(
            read_vtm::<u8>(&frame[..], 4096, Default::default())
                .err()
                .unwrap()
                .kind(),
            std::io::ErrorKind::UnexpectedEof
        );
    }
    let mut broken = vtm_frame(&[0; 12], true);
    broken[64] ^= 1;
    assert!(read_vtm::<u8>(&broken[..], 4096, Default::default()).is_err());
}

/// Distinguish malformed header, checksum and graph data from invalid
/// caller choices. A scale override cannot make an invalid header valid.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn vtm_reader_checks_both_scales_and_classifies_failures() {
    use std::io::ErrorKind::{InvalidData, InvalidInput};
    use voxelis::io::import::{VtmReadOptions, read_vtm};

    let failure = |bytes: &[u8], budget, target| {
        let options = VtmReadOptions {
            target_chunk_world_size: target,
            ..Default::default()
        };
        read_vtm::<u8>(bytes, budget, options).err().unwrap().kind()
    };
    let frame = vtm_frame(&[0; 12], false);
    for i in [0, 12, 14, 15, 16, 29, 42, 44, 64] {
        let mut bad = frame.clone();
        bad[i] = 0xff;
        assert_eq!(failure(&bad, 4096, None), InvalidData, "offset {i}");
    }
    for size in [
        -1.0_f32,
        0.0,
        -0.0,
        f32::NAN,
        f32::INFINITY,
        f32::NEG_INFINITY,
    ] {
        let mut bad = frame.clone();
        bad[17..21].copy_from_slice(&size.to_be_bytes());
        assert_eq!(failure(&bad, 4096, Some(1.0)), InvalidData);
        assert_eq!(failure(&frame, 4096, Some(size)), InvalidInput);
    }
    assert_eq!(failure(&frame, 0, None), InvalidInput);
    assert_eq!(failure(&frame, usize::MAX, None), InvalidInput);
    assert_eq!(failure(&vtm_frame(&[0; 13], true), 4096, None), InvalidData);
}

/// A reachable leaf needs a second slot after the empty sentinel.
/// Retry the same file with two slots and read back its nonempty root.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn vtm_reader_propagates_pool_exhaustion_and_supports_retry() {
    use voxelis::{VoxInterner, io::import::read_vtm, spatial::VoxOpsRead};

    let mut payload = vec![0, 0, 0, 1, 1, 42, 0, 0, 0, 0, 0, 0, 0, 1];
    payload.extend(b"VoxTreeChunk");
    payload.extend([0; 12]);
    payload.push(1);
    let frame = vtm_frame(&payload, true);
    let slot = VoxInterner::<u8>::node_size();
    assert_eq!(
        read_vtm::<u8>(&frame[..], slot, Default::default())
            .err()
            .unwrap()
            .kind(),
        std::io::ErrorKind::OutOfMemory
    );
    let model = read_vtm::<u8>(&frame[..], 2 * slot, Default::default()).unwrap();
    let origin = glam::IVec3::ZERO;
    assert_eq!(
        model.chunks[&origin].get(&model.interner.read(), origin),
        Some(42)
    );
}

/// Invalid placement fields must be rejected before the destination opens.
/// A positive scale override cannot repair a negative model dimension.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn vtm_export_rejects_invalid_placement_before_opening() {
    use voxelis::{MaxDepth, io::export::export_model_to_vtm, world::VoxModel};
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("preserve.vtm");
    std::fs::write(&path, b"previous model").unwrap();
    let mut model = VoxModel::<u8>::empty(MaxDepth::new(0), 1.0, 4096);
    for (scale, bound) in [(f32::NAN, 0), (0.0, 0), (f32::INFINITY, 1), (1.0, -1)] {
        model.chunk_world_size = scale;
        model.world_bounds.y = bound;
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            export_model_to_vtm("model".into(), &path, &model);
        }));
        assert!(result.is_err(), "scale {scale}, bound {bound}");
        let error = voxelis::io::export::write_vtm("model", &path, &model).unwrap_err();
        assert_eq!(error.kind(), std::io::ErrorKind::InvalidData);
        assert_eq!(std::fs::read(&path).unwrap(), b"previous model");
    }
}

/// A name must not add geometry records. Rejected names preserve the old file
/// and a valid Unicode name can still be written on the next attempt.
#[cfg(feature = "numeric_voxel_impls")]
#[test]
fn obj_name_is_one_record() {
    use voxelis::{Lod, MaxDepth, io::export::write_obj, world::VoxModel};
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("model.obj");
    std::fs::write(&path, b"previous model").unwrap();
    let model = VoxModel::<u8>::empty(MaxDepth::new(0), 1.0, 4096);
    for bad in ["x\nv 0 0 0", "x\rf 1 2 3"] {
        let error = write_obj(bad, &path, &model, Lod::new(0)).unwrap_err();
        assert_eq!(error.kind(), std::io::ErrorKind::InvalidInput);
        assert_eq!(std::fs::read(&path).unwrap(), b"previous model");
    }
    write_obj("café", &path, &model, Lod::new(0)).unwrap();
    assert_eq!(std::fs::read_to_string(&path).unwrap(), "o café\n");
}
