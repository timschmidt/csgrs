//! Frame the supported Gerber stream before the line parser can discard
//! command suffixes or convert unchecked fields to integer millionths.
//! Keep offsets relative and omitted axes absent. Only the interpreter
//! resolves motion, unit scaling, image transforms and material.

use super::{IoError, gerber_construction};
use crate::solid::reserve_additional;
use std::{borrow::Cow, collections::HashSet};

/// Check declarations and fixed-point records in source order and give
/// the dependency one command per line. Track numeric aperture IDs and
/// borrowed macro names until this pass ends. Check for lost nonzero
/// parameters before the parser discards the decimal spelling.
/// A packed stream, explicit positive coordinate
/// or center-only draw needs a normalized byte buffer. Otherwise borrow
/// the input. Check capacity before copying each run. This bounds neither
/// the external parser nor the later geometric work.
/// Lexical errors here name the original one-based line. Diagnostics from
/// the dependency refer to the resulting command lines.
pub(super) fn preflight(data: &[u8]) -> Result<Cow<'_, [u8]>, IoError> {
    let source = std::str::from_utf8(data)
        .map_err(|error| IoError::GerberParsing(format!("Invalid UTF-8: {error}")))?;
    let mut tail = source;
    let mut line = 1;
    let mut width = None;
    let mut units_declared = false;
    let mut apertures = HashSet::new();
    let mut macros = HashSet::new();
    let mut mode = "G01";
    let mut output = Vec::new();
    let mut copied = 0;
    while !tail.is_empty() {
        let start = tail.trim_start();
        let leading = &tail[..tail.len() - start.len()];
        line += newlines(leading);
        if start.is_empty() {
            break;
        }
        let error = |reason: &str| IoError::GerberParsing(format!("line {line}: {reason}"));
        let (record, rest) = split_record(start).map_err(error)?;
        let mut prefix = "";
        let mut remove_plus = false;
        if record.starts_with("%F") {
            if width.is_some() {
                return Err(error("repeated coordinate format"));
            }
            width = Some(field_width(record).map_err(error)?);
        } else if record.starts_with("%MO") {
            if units_declared || !matches!(record, "%MOMM*%" | "%MOIN*%") {
                return Err(error("expected a single MM or IN unit declaration"));
            }
            units_declared = true;
        } else if let Some(definition) = record.strip_prefix("%AM") {
            let name =
                macro_name(definition).ok_or_else(|| error("invalid aperture macro name"))?;
            if !register(&mut macros, name)? {
                return Err(error(&format!("repeated aperture macro {name}")));
            }
        } else if record.starts_with("%AD") {
            if !units_declared {
                return Err(error("aperture definition before unit declaration"));
            }
            let body = record
                .strip_prefix("%ADD")
                .and_then(|body| body.strip_suffix("*%"))
                .ok_or_else(|| error("expected ADD"))?;
            if body.contains('%') {
                return Err(error("unexpected delimiter in aperture definition"));
            }
            let digits = body.bytes().take_while(u8::is_ascii_digit).count();
            let code = aperture_code(&body[..digits])
                .ok_or_else(|| error("invalid aperture number"))?;
            if !register(&mut apertures, code)? {
                return Err(error(&format!("repeated aperture definition D{code}")));
            }
            check_template(&body[digits..], &macros).map_err(error)?;
        } else if !units_declared
            && (record.starts_with("%OF") || (record.starts_with("%SR") && record != "%SR*%"))
        {
            return Err(error("image offset or repeat pitch before unit declaration"));
        } else if record.starts_with('M') {
            if record != "M02*" || !rest.trim().is_empty() {
                return Err(error("expected M02* as the final command"));
            }
        } else if !record.starts_with('%') && !record.starts_with("G04") {
            let command = &record[..record.len() - 1];
            if let Some(code) = command.strip_prefix('D').and_then(aperture_code) {
                if !apertures.contains(&code) {
                    return Err(error(&format!("D{code} selected before definition")));
                }
            } else {
                prefix = check_function(command, width, &mut mode, units_declared)
                    .map_err(error)?;
            }
            remove_plus = command.contains('+');
        }

        let packed = !leading.contains('\n') && tail.len() != source.len();
        if packed || remove_plus || !prefix.is_empty() {
            let begin = source.len() - start.len();
            let end = source.len() - rest.len();
            // One slice spans at most isize::MAX bytes. The inserted mode
            // and separator add at most four, which still fits usize.
            let additional = end - copied + prefix.len() + usize::from(packed);
            reserve_additional(&mut output, additional).map_err(gerber_construction)?;
            output.extend_from_slice(&data[copied..begin]);
            if packed {
                output.push(b'\n');
            }
            output.extend_from_slice(prefix.as_bytes());
            if remove_plus {
                output.extend(record.bytes().filter(|&byte| byte != b'+'));
            } else {
                output.extend_from_slice(record.as_bytes());
            }
            copied = end;
        }
        line += newlines(record);
        tail = rest;
    }
    if copied == 0 {
        return Ok(Cow::Borrowed(data));
    }
    reserve_additional(&mut output, data.len() - copied).map_err(gerber_construction)?;
    output.extend_from_slice(&data[copied..]);
    Ok(Cow::Owned(output))
}

/// Reserve space before recording a declaration. Return false for a
/// duplicate key and propagate allocation failure as a construction error.
fn register<K: Eq + std::hash::Hash>(seen: &mut HashSet<K>, key: K) -> Result<bool, IoError> {
    seen.try_reserve(1).map_err(|_| {
        gerber_construction(crate::errors::ValidationError::AllocationFailed {
            elements: seen.len() + 1,
        })
    })?;
    Ok(seen.insert(key))
}

/// Distinguish the four built-in names from case-sensitive macro names.
/// An X inside a name belongs to the name until the argument comma.
fn standard_template(name: &str) -> bool {
    matches!(name, "C" | "R" | "O" | "P")
}

/// Borrow the header before the first star, using the identifier alphabet
/// and length accepted by the dependency at an ADD reference. A macro
/// cannot shadow a built-in template. The parser handles body statements.
fn macro_name(definition: &str) -> Option<&str> {
    let (name, _) = definition.split_once('*')?;
    let name = name.trim();
    let mut bytes = name.bytes();
    let initial = |byte: u8| byte.is_ascii_alphabetic() || matches!(byte, b'.' | b'_' | b'$');
    (name.len() <= 127
        && initial(bytes.next()?)
        && bytes.all(|byte| initial(byte) || byte.is_ascii_digit())
        && !standard_template(name))
    .then_some(name)
}

/// Resolve a custom template before parsing its arguments. For standard
/// templates reject nonzero decimals that parse as signed zero. Inspect
/// only the significand for nonzero digits so that 0e-400 remains zero.
/// Leave syntax, arity and the integer polygon vertex count to the parser.
fn check_template(template: &str, macros: &HashSet<&str>) -> Result<(), &'static str> {
    let (name, args) = template.split_once(',').unwrap_or((template, ""));
    if !standard_template(name) {
        return macros
            .contains(name)
            .then_some(())
            .ok_or("aperture macro used before definition");
    }
    for (index, arg) in args.split('X').enumerate() {
        if name == "P" && index == 1 {
            continue;
        }
        let value = arg.trim();
        if value.parse::<f64>() == Ok(0.0)
            && value
                .bytes()
                .take_while(|b| !matches!(b, b'e' | b'E'))
                .any(|b| matches!(b, b'1'..=b'9'))
        {
            return Err("nonzero aperture parameter rounds to zero");
        }
    }
    Ok(())
}

/// Count physical line breaks, including those inside aperture macros.
fn newlines(text: &str) -> usize {
    text.bytes().filter(|&byte| byte == b'\n').count()
}

/// Keep extended command delimiters together. Only an aperture macro
/// can contain internal stars and newlines in the supported grammar.
fn split_record(input: &str) -> Result<(&str, &str), &'static str> {
    let is_macro = input.starts_with("%AM");
    let terminator = if is_macro { "*%" } else { "*" };
    let end = input.find(terminator).ok_or("missing command terminator")? + terminator.len();
    let (record, rest) = input.split_at(end);
    if !is_macro && record.contains('\n') {
        return Err("command crosses a line without a terminator");
    }
    if !is_macro && input.starts_with('%') {
        if !rest.starts_with('%') {
            return Err("missing extended command delimiter");
        }
        return Ok(input.split_at(end + 1));
    }
    Ok((record, rest))
}

/// Require identical two-digit X and Y specifications. The parser reads
/// only the X pair and subtracts the decimal count from six before scaling.
fn field_width(record: &str) -> Result<usize, &'static str> {
    match record.as_bytes() {
        [
            b'%',
            b'F',
            b'S',
            b'L' | b'T',
            b'A' | b'I',
            b'X',
            x,
            d,
            b'Y',
            y,
            e,
            b'*',
            b'%',
        ] if x == y && d == e && x.is_ascii_digit() && d.is_ascii_digit() => {
            super::coordinate_width(x - b'0', d - b'0')
                .map(usize::from)
                .ok_or("coordinate format exceeds the supported grid")
        },
        _ => Err("expected matching X and Y coordinate formats"),
    }
}

/// Use the parser's numeric key for definitions and selections, including
/// leading zeros. D01 through D03 are operations outside this range.
fn aperture_code(digits: &str) -> Option<i32> {
    if !digits.bytes().all(|byte| byte.is_ascii_digit()) {
        return None;
    }
    digits.parse().ok().filter(|&code| code >= 10)
}

/// Check a mode change or operation. Mode changes may prefix a
/// coordinate operation, never an aperture selection. Return the current
/// circular mode as a prefix for bare I/J draws because the line parser
/// dispatches unprefixed operations only on X, Y or D.
fn check_function(
    command: &str,
    width: Option<usize>,
    mode: &mut &'static str,
    units_declared: bool,
) -> Result<&'static str, &'static str> {
    if matches!(command, "G36" | "G37" | "G74" | "G75") {
        return Ok("");
    }
    let mut operation = command;
    for code in ["G01", "G02", "G03"] {
        if let Some(fields) = command.strip_prefix(code) {
            *mode = code;
            if fields.is_empty() {
                return Ok("");
            }
            operation = fields;
            break;
        }
    }
    validate_operation(operation, width, *mode != "G01")?;
    if !units_declared {
        return Err("operation before unit declaration");
    }
    Ok(if command.starts_with(['I', 'J']) {
        *mode
    } else {
        ""
    })
}

/// Consume the complete operation before the parser can accept a suffix.
/// Each supplied axis occurs once in XYIJ order, with an optional sign and
/// one to the declared number of digits. Thus magnitude is below 10^12
/// even after expansion to millionths. I/J describe circular draws only.
fn validate_operation(
    mut fields: &str,
    width: Option<usize>,
    circular: bool,
) -> Result<(), &'static str> {
    let mut offset = false;
    for axis in ['X', 'Y', 'I', 'J'] {
        if let Some(raw) = fields.strip_prefix(axis) {
            let limit = width.ok_or("coordinate before format declaration")?;
            let digits = raw.strip_prefix(['+', '-']).unwrap_or(raw);
            let count = digits.bytes().take_while(u8::is_ascii_digit).count();
            if count == 0 || count > limit {
                return Err("empty or overlong Gerber coordinate");
            }
            fields = &digits[count..];
            offset |= matches!(axis, 'I' | 'J');
        }
    }
    match fields {
        "D01" | "D1" if circular != offset => {
            Err("a circular draw requires I or J and a linear draw permits neither")
        },
        "D02" | "D2" | "D03" | "D3" if offset => Err("move or flash with a center offset"),
        "D01" | "D1" | "D02" | "D2" | "D03" | "D3" => Ok(()),
        _ => Err("invalid coordinate fields or operation code"),
    }
}
