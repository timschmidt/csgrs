//! Header evidence for preview and drawing warnings. Dimensions describe
//! encoded pixels before any display rotation or scaling. No checksum,
//! compressed payload, pixel content or physical geometry is certified.
//!
//! Use a fixed buffer and seek over gaps. JPEG marker scanning can still
//! take time proportional to the input. TIFF visits one directory only.

use std::fs::File;
use std::io::{self, BufReader, Read, Seek, SeekFrom};
use std::path::Path;

use crate::report::{Diagnostic, Severity};

/// Report the supplied drawing role, or preview presence and file size
/// when no drawing role was supplied. The suffix selects the route.
/// A usable header identifies the actual format even on a mismatch.
pub(super) fn diagnostics(
    path: &Path,
    source: &str,
    extension: &str,
    drawing_role: Option<&str>,
) -> Vec<Diagnostic> {
    let (prefix, role) = match drawing_role {
        Some(label) => ("drawing::raster", label),
        None => ("manufacturing-handoff::review-image", "visual review image"),
    };
    let warning = |kind: &str, message: String| Diagnostic {
        source: source.to_owned(),
        line: None,
        severity: Severity::Warning,
        code: format!("{prefix}-{kind}"),
        message,
    };
    let (size, header) = match inspect(path) {
        Ok(result) => result,
        Err(error) => {
            return vec![warning(
                "unreadable",
                format!("{role} could not be read: {error}"),
            )];
        }
    };
    let mut rows = Vec::new();
    if drawing_role.is_none() {
        rows.push(warning(
            "present",
            format!("{role} with .{extension} suffix is present ({size} bytes)"),
        ));
    }
    if let Some(header) = header {
        let expected = match extension {
            "png" => "PNG",
            "jpg" | "jpeg" => "JPEG",
            "tif" | "tiff" => "TIFF",
            "bmp" => "BMP",
            "webp" => "WebP",
            _ => "unknown",
        };
        if expected != header.format {
            rows.push(warning(
                "format-mismatch",
                format!(
                    "{role} has a .{extension} suffix and a {} header",
                    header.format
                ),
            ));
        }
        rows.push(warning(
            "summary",
            format!(
                "{role} {} header reports {} for visual review only. \
                 HyperDRC excludes raster images from dimensional checks.",
                header.format,
                header.evidence()
            ),
        ));
    } else {
        rows.push(warning(
            "unknown-dimensions",
            format!("{role} dimensions could not be read from the file header"),
        ));
    }
    rows
}

/// Nonzero dimensions from the first supported image or canvas header.
struct Header {
    /// Format identified by the signature, independent of the path.
    format: &'static str,
    /// Number of encoded columns.
    width: u32,
    /// Number of encoded rows, independent of storage direction.
    height: u32,
}

impl Header {
    /// Retain the exact pixel ratio beside a six-place display rounded
    /// to nearest with ties to even. Use the fraction for a display that
    /// would round to zero. Both the pixel product and scaled width fit u64.
    fn evidence(&self) -> String {
        let width = u64::from(self.width);
        let height = u64::from(self.height);
        let pixels = width * height;
        let scaled = width * 1_000_000;
        let quotient = scaled / height;
        let twice_remainder = 2 * (scaled % height);
        let rounded = quotient
            + u64::from(
                twice_remainder > height || (twice_remainder == height && quotient % 2 == 1),
            );
        let aspect = if rounded == 0 {
            format!("{width}/{height}")
        } else {
            format!("{}.{:06}", rounded / 1_000_000, rounded % 1_000_000)
        };
        format!(
            "width={width}, height={height}, pixels={pixels}, aspect={aspect}, ratio={width}/{height}"
        )
    }
}

/// Use the same open file for length and dimensions. A short header
/// leaves dimensions unknown. Preserve other I/O failures for the caller.
fn inspect(path: &Path) -> io::Result<(u64, Option<Header>)> {
    let file = File::open(path)?;
    let size = file.metadata()?.len();
    let header = match probe(&mut BufReader::new(file)) {
        Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => None,
        result => result?,
    };
    Ok((size, header))
}

/// Consume exactly one fixed-size field or propagate truncation.
fn read<const N: usize>(input: &mut BufReader<File>) -> io::Result<[u8; N]> {
    let mut bytes = [0; N];
    input.read_exact(&mut bytes)?;
    Ok(bytes)
}

/// Dispatch by signature. Refuse zero dimensions, including deferred JPEG
/// height, before computing the pixel count or aspect ratio.
fn probe(input: &mut BufReader<File>) -> io::Result<Option<Header>> {
    let (format, size) = match &read(input)? {
        b"\x89P" => ("PNG", png(input)?),
        b"\xff\xd8" => ("JPEG", jpeg(input)?),
        order @ (b"II" | b"MM") => ("TIFF", tiff(input, order == b"II")?),
        b"BM" => ("BMP", bmp(input)?),
        b"RI" => ("WebP", webp(input)?),
        _ => return Ok(None),
    };
    Ok(size
        .filter(|&(w, h)| w != 0 && h != 0)
        .map(|(width, height)| Header {
            format,
            width,
            height,
        }))
}

/// Require a 13-byte first IHDR and positive 31-bit dimensions. The
/// remaining five bytes must be present but color settings are unchecked.
fn png(input: &mut BufReader<File>) -> io::Result<Option<(u32, u32)>> {
    if &read(input)? != b"NG\r\n\x1a\n\0\0\0\rIHDR" {
        return Ok(None);
    }
    let width = u32::from_be_bytes(read(input)?);
    let height = u32::from_be_bytes(read(input)?);
    read::<5>(input)?;
    Ok((width <= i32::MAX as u32 && height <= i32::MAX as u32).then_some((width, height)))
}

/// Read the first T.81 frame before any scan or end marker. Skip tables,
/// application data and comments by length. Require the full component
/// list without interpreting sampling factors or following later scans.
fn jpeg(input: &mut BufReader<File>) -> io::Result<Option<(u32, u32)>> {
    loop {
        if read(input)? != [0xff] {
            return Ok(None);
        }
        let mut marker = 0xff;
        while marker == 0xff {
            [marker] = read(input)?;
        }
        let frame = match marker {
            0xc0..=0xc3 | 0xc5..=0xc7 | 0xc9..=0xcb | 0xcd..=0xcf => true,
            0xc4 | 0xcc | 0xdb | 0xdd..=0xdf | 0xe0..=0xef | 0xfe => false,
            0x01 => continue,
            _ => return Ok(None),
        };
        let len = u16::from_be_bytes(read(input)?);
        if len < 2 {
            return Ok(None);
        }
        if !frame {
            input.seek_relative(i64::from(len - 2))?;
            continue;
        }
        if len < 11 {
            return Ok(None);
        }
        let [_precision] = read(input)?;
        let height = u16::from_be_bytes(read(input)?);
        let width = u16::from_be_bytes(read(input)?);
        let [count] = read(input)?;
        if len != 8 + 3 * u16::from(count) {
            return Ok(None);
        }
        for _ in 0..count {
            read::<3>(input)?;
        }
        return Ok(Some((width.into(), height.into())));
    }
}

/// Read classic TIFF's first directory in file byte order. Seek with
/// a widened offset and consume every declared entry. Require exactly
/// one inline SHORT or LONG for each dimension. Ignore the next IFD link.
fn tiff(input: &mut BufReader<File>, little: bool) -> io::Result<Option<(u32, u32)>> {
    let word = if little {
        u16::from_le_bytes
    } else {
        u16::from_be_bytes
    };
    let long = if little {
        u32::from_le_bytes
    } else {
        u32::from_be_bytes
    };
    if word(read(input)?) != 42 {
        return Ok(None);
    }
    let offset = long(read(input)?);
    if offset < 8 || offset % 2 != 0 {
        return Ok(None);
    }
    input.seek(SeekFrom::Start(offset.into()))?;
    let count = word(read(input)?);
    let mut width = None;
    let mut height = None;
    for _ in 0..count {
        let tag = word(read(input)?);
        let kind = word(read(input)?);
        let n = long(read(input)?);
        let value = read(input)?;
        let slot = match tag {
            256 => &mut width,
            257 => &mut height,
            _ => continue,
        };
        if slot.is_some() || n != 1 {
            return Ok(None);
        }
        *slot = Some(match kind {
            3 => word([value[0], value[1]]).into(),
            4 => long(value),
            _ => return Ok(None),
        });
    }
    Ok(width.zip(height))
}

/// Distinguish unsigned core and OS/2 fields from signed Windows info fields.
/// A negative info height denotes top-down storage. Require one plane
/// and a complete recognized DIB header, without inspecting the palette.
fn bmp(input: &mut BufReader<File>) -> io::Result<Option<(u32, u32)>> {
    read::<12>(input)?;
    let len = u32::from_le_bytes(read(input)?);
    let (width, height) = match len {
        12 => (
            u16::from_le_bytes(read(input)?).into(),
            u16::from_le_bytes(read(input)?).into(),
        ),
        16 | 64 => (
            u32::from_le_bytes(read(input)?),
            u32::from_le_bytes(read(input)?),
        ),
        40 | 52 | 56 | 108 | 124 => {
            let width = i32::from_le_bytes(read(input)?);
            let height = i32::from_le_bytes(read(input)?);
            if width <= 0 {
                return Ok(None);
            }
            (width as u32, height.unsigned_abs())
        }
        _ => return Ok(None),
    };
    if u16::from_le_bytes(read(input)?) != 1 {
        return Ok(None);
    }
    // Size, dimensions and plane count consume 10 or 14 bytes of the DIB.
    let consumed = if len == 12 { 10 } else { 14 };
    let mut rest = [0; 124 - 14];
    let remaining = len as usize - consumed;
    input.read_exact(&mut rest[..remaining])?;
    Ok(Some((width, height)))
}

/// Check the declared RIFF extent including odd-byte chunk padding. Read
/// only the first VP8 key frame, VP8L version-zero header or VP8X canvas.
/// A canvas may span several frames. Its area must fit a 32-bit count.
fn webp(input: &mut BufReader<File>) -> io::Result<Option<(u32, u32)>> {
    if &read(input)? != b"FF" {
        return Ok(None);
    }
    let size = u32::from_le_bytes(read(input)?);
    if &read(input)? != b"WEBP" {
        return Ok(None);
    }
    let kind = read(input)?;
    let len = u32::from_le_bytes(read(input)?);
    if size % 2 != 0
        || size > u32::MAX - 9
        || 12 + u64::from(len) + u64::from(len % 2) > u64::from(size)
    {
        return Ok(None);
    }
    let dimensions = match &kind {
        b"VP8 " if len >= 10 => {
            let [tag, _, _, a, b, c] = read(input)?;
            if tag & 1 != 0 || [a, b, c] != [0x9d, 1, 0x2a] {
                return Ok(None);
            }
            let width = u16::from_le_bytes(read(input)?) & 0x3fff;
            let height = u16::from_le_bytes(read(input)?) & 0x3fff;
            (width.into(), height.into())
        }
        b"VP8L" if len >= 5 => {
            if read(input)? != [0x2f] {
                return Ok(None);
            }
            let packed = u32::from_le_bytes(read(input)?);
            if packed >> 29 != 0 {
                return Ok(None);
            }
            (1 + (packed & 0x3fff), 1 + ((packed >> 14) & 0x3fff))
        }
        b"VP8X" if len >= 10 => {
            read::<4>(input)?;
            let [a, b, c, d, e, f] = read(input)?;
            let width = 1 + u32::from_le_bytes([a, b, c, 0]);
            let height = 1 + u32::from_le_bytes([d, e, f, 0]);
            if width.checked_mul(height).is_none() {
                return Ok(None);
            }
            (width, height)
        }
        _ => return Ok(None),
    };
    Ok(Some(dimensions))
}
