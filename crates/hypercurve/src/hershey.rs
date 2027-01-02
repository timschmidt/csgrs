//! Compiled single-stroke Hershey fonts and native curve-string text.
//!
//! The font coordinates are compiled into this crate as Rust data. No runtime
//! font files, parser dependency, filesystem access, or primitive-float
//! projection is involved in constructing the returned geometry.

use std::error::Error;
use std::fmt;

use hyperreal::Real;

use crate::policy::check_curve_work;
use crate::{CurveError, CurveString2};

/// Required acknowledgement distributed with the compiled Hershey font data.
pub const FONT_DATA_NOTICE: &str = "\
The Hershey Fonts were originally created by Dr. A. V. Hershey while working \
at the U. S. National Bureau of Standards. The format of the source font data \
was originally created by James Hurt, Cognition, Inc., 900 Technology Park \
Drive, Billerica, MA 01821 (mit-eddie!ci-dandelion!hurt). This converted Rust \
representation is not the U.S. NTIS distribution format.";

/// One pen command in a decoded Hershey glyph.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Vector {
    /// Lift the pen and begin a new stroke at the coordinate.
    MoveTo {
        /// Horizontal position in the original integer glyph grid.
        x: i32,
        /// Vertical position in the original integer glyph grid.
        y: i32,
    },
    /// Draw a line from the current coordinate to this coordinate.
    LineTo {
        /// Horizontal position in the original integer glyph grid.
        x: i32,
        /// Vertical position in the original integer glyph grid.
        y: i32,
    },
}

/// A decoded Hershey glyph.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Glyph {
    /// Historical glyph identifier when supplied by a built-in repertoire.
    pub historical_id: Option<u32>,
    /// Ordered pen commands.
    pub vectors: Vec<Vector>,
    /// Left side bearing from the source glyph.
    pub left_bearing: i32,
    /// Right side bearing from the source glyph.
    pub right_bearing: i32,
    /// Lower X bound of the origin, both side bearings and every pen position.
    pub min_x: i32,
    /// Lower Y bound of the origin and every pen position.
    pub min_y: i32,
    /// Upper X bound of the origin, both side bearings and every pen position.
    pub max_x: i32,
    /// Upper Y bound of the origin and every pen position.
    pub max_y: i32,
}

impl Glyph {
    /// Signed horizontal advance in grid units. Subtract in a wider
    /// type so the difference fits for any two public bearing values.
    pub const fn advance(&self) -> i64 {
        self.right_bearing as i64 - self.left_bearing as i64
    }
}

/// A compiled Hershey font.
///
/// Most historical files contain 96 glyphs in ASCII order beginning at space.
/// Symbol and Japanese repertoires do not define a modern Unicode mapping;
/// callers can access those deterministically with [`Font::glyph_by_index`].
#[derive(Clone, Copy, Debug)]
pub struct Font<'a> {
    /// Catalog name returned by the font, or `custom` for a caller-defined table.
    name: &'a str,
    /// Encoded records in contiguous character-slot order, with two bearing bytes first.
    data: &'a [&'a str],
    /// Source record identifiers by slot when the font comes from the compiled catalog.
    historical_ids: Option<&'a [u32]>,
    /// Unicode scalar value whose numeric offset selects record zero.
    first_character: char,
}

impl<'a> Font<'a> {
    /// Borrow records beginning at `first_character`. Validation is deferred
    /// until decoding or layout. Each record starts with the left and right
    /// bearings followed by printable ASCII coordinate pairs. Subtract the
    /// byte value of `R` from each byte to obtain grid units. A space followed
    /// by `R` in the coordinate stream lifts the pen.
    pub const fn new(data: &'a [&'a str], first_character: char) -> Self {
        Self {
            name: "custom",
            data,
            historical_ids: None,
            first_character,
        }
    }

    /// Attach a catalog name and a parallel source-ID table to the encoded glyph slots.
    pub(crate) const fn named(
        name: &'a str,
        data: &'a [&'a str],
        historical_ids: &'a [u32],
        first_character: char,
    ) -> Self {
        Self {
            name,
            data,
            historical_ids: Some(historical_ids),
            first_character,
        }
    }

    /// Stable built-in or custom font name.
    pub const fn name(&self) -> &str {
        self.name
    }

    /// First character used by the contiguous character mapping.
    pub const fn first_character(&self) -> char {
        self.first_character
    }

    /// Number of compiled glyph records.
    pub const fn len(&self) -> usize {
        self.data.len()
    }

    /// Whether the font contains no glyph records.
    pub const fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    /// Original Hershey repertoire identifier for a built-in glyph record.
    ///
    /// Custom code-defined fonts do not carry historical identifiers.
    pub fn historical_id(&self, index: usize) -> Option<u32> {
        self.historical_ids?.get(index).copied()
    }

    /// Decode just the slot at the numeric code point offset from the
    /// first character. An out-of-range offset returns [`HersheyError::NoSuchGlyph`].
    /// Propagate record and storage errors from [`Self::glyph_by_index`].
    pub fn glyph(&self, character: char) -> Result<Glyph, HersheyError> {
        let character_index = character as u32;
        let first_index = self.first_character as u32;
        let index = character_index
            .checked_sub(first_index)
            .and_then(|index| usize::try_from(index).ok())
            .filter(|index| *index < self.data.len())
            .ok_or(HersheyError::NoSuchGlyph(character))?;
        self.glyph_by_index(index)
    }

    /// Decode one zero-based slot. Missing slots, malformed records and
    /// vector reservation failures return distinct [`HersheyError`] variants.
    /// An empty coordinate stream retains both bearings and draws nothing.
    pub fn glyph_by_index(&self, index: usize) -> Result<Glyph, HersheyError> {
        let encoded = self
            .data
            .get(index)
            .ok_or(HersheyError::NoSuchGlyphIndex(index))?;
        decode_glyph(index, self.historical_id(index), encoded)
    }
}

/// Failure to select or decode a compiled Hershey glyph.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HersheyError {
    /// The font's contiguous character mapping does not contain the character.
    NoSuchGlyph(
        /// Requested character outside the contiguous slot range.
        char,
    ),
    /// The font does not contain the historical record index.
    NoSuchGlyphIndex(
        /// Requested zero-based record index.
        usize,
    ),
    /// The compiled record has an invalid coordinate-pair structure.
    InvalidGlyph(
        /// Slot containing an invalid encoded record.
        usize,
    ),
    /// A decoded glyph buffer exceeds platform capacity.
    CapacityOverflow,
    /// Reserving a decoded glyph buffer failed.
    AllocationFailed {
        /// Intended total number of elements in the buffer.
        elements: usize,
    },
}

impl fmt::Display for HersheyError {
    /// Include the offending character, slot or requested capacity when available.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoSuchGlyph(character) => {
                write!(formatter, "Hershey font has no glyph for {character:?}")
            }
            Self::NoSuchGlyphIndex(index) => {
                write!(formatter, "Hershey font has no glyph at index {index}")
            }
            Self::InvalidGlyph(index) => {
                write!(formatter, "Hershey glyph {index} has invalid compiled data")
            }
            Self::CapacityOverflow => {
                write!(formatter, "Hershey buffer capacity exceeds platform limits")
            }
            Self::AllocationFailed { elements } => write!(
                formatter,
                "could not allocate Hershey buffer for {elements} elements"
            ),
        }
    }
}

impl Error for HersheyError {}

/// Failure to construct complete native Hershey text.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TextError {
    /// Font selection, record validation or buffer reservation failed.
    Font(
        /// Underlying catalog or decoding error.
        HersheyError,
    ),
    /// The active sign predicate classified the scale as zero, even for empty text.
    ZeroSize,
    /// The selected predicate policy could not determine the scale sign.
    UndecidedSize {
        /// Active policy when the scale sign could not be determined.
        policy: hyperlimit::PredicatePolicy,
    },
    /// Native stroke construction failed or the shared work scope stopped.
    Curve(
        /// The original curve error, including a blocked layout.
        CurveError,
    ),
}

impl fmt::Display for TextError {
    /// Format the scale decision or delegate to the underlying glyph or curve error.
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Font(source) => source.fmt(formatter),
            Self::ZeroSize => write!(formatter, "Hershey size must be nonzero"),
            Self::UndecidedSize { policy } => {
                write!(formatter, "Hershey size is undecided under {policy:?}")
            }
            Self::Curve(source) => source.fmt(formatter),
        }
    }
}

impl Error for TextError {
    /// Expose the original glyph or curve error for callers walking the error chain.
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::Font(source) => Some(source),
            Self::Curve(source) => Some(source),
            _ => None,
        }
    }
}

impl From<HersheyError> for TextError {
    /// Retain the precise font failure during layout.
    fn from(source: HersheyError) -> Self {
        Self::Font(source)
    }
}

impl From<CurveError> for TextError {
    /// Retain the native validation failure for a pen-down stroke.
    fn from(source: CurveError) -> Self {
        Self::Curve(source)
    }
}

/// Require a bearing pair and a whole number of printable ASCII coordinate pairs.
fn validate_record(index: usize, encoded: &str) -> Result<(), HersheyError> {
    if encoded.len() < 2
        || !encoded.len().is_multiple_of(2)
        || !encoded.bytes().all(|byte| (b' '..=b'~').contains(&byte))
    {
        return Err(HersheyError::InvalidGlyph(index));
    }
    Ok(())
}

/// Check element and byte counts before requesting additional capacity for decoded output.
fn reserve<T>(values: &mut Vec<T>, additional: usize) -> Result<(), HersheyError> {
    let elements = values
        .len()
        .checked_add(additional)
        .ok_or(HersheyError::CapacityOverflow)?;
    if elements
        .checked_mul(std::mem::size_of::<T>())
        .is_none_or(|bytes| bytes > isize::MAX as usize)
    {
        return Err(HersheyError::CapacityOverflow);
    }
    values
        .try_reserve(additional)
        .map_err(|_| HersheyError::AllocationFailed { elements })
}

/// Decode bearings and integer pen positions, splitting strokes at each space–R pair.
fn decode_glyph(
    index: usize,
    historical_id: Option<u32>,
    encoded: &str,
) -> Result<Glyph, HersheyError> {
    validate_record(index, encoded)?;
    let (pairs, remainder) = encoded.as_bytes().as_chunks::<2>();
    if !remainder.is_empty() {
        return Err(HersheyError::InvalidGlyph(index));
    }
    let mut pairs = pairs.iter();
    let bearings = pairs.next().ok_or(HersheyError::InvalidGlyph(index))?;
    let left_bearing = coordinate(bearings[0]);
    let right_bearing = coordinate(bearings[1]);
    let mut glyph = Glyph {
        historical_id,
        vectors: Vec::new(),
        left_bearing,
        right_bearing,
        min_x: left_bearing.min(right_bearing).min(0),
        min_y: 0,
        max_x: left_bearing.max(right_bearing).max(0),
        max_y: 0,
    };
    let mut move_pending = true;
    reserve(&mut glyph.vectors, pairs.len())?;

    for pair in pairs {
        if pair == b" R" {
            move_pending = true;
            continue;
        }
        let x = coordinate(pair[0]);
        let y = coordinate(pair[1]);
        glyph.min_x = glyph.min_x.min(x);
        glyph.min_y = glyph.min_y.min(y);
        glyph.max_x = glyph.max_x.max(x);
        glyph.max_y = glyph.max_y.max(y);
        glyph.vectors.push(if move_pending {
            move_pending = false;
            Vector::MoveTo { x, y }
        } else {
            Vector::LineTo { x, y }
        });
    }
    Ok(glyph)
}

/// Decode one grid coordinate relative to the source alphabet’s origin byte R.
const fn coordinate(encoded: u8) -> i32 {
    encoded as i32 - b'R' as i32
}

/// Built-in compiled font catalog.
pub mod fonts {
    /// Iterate over the 32 built-in repertoires in catalog order.
    pub use crate::hershey_data::ALL;
    /// Choose `astrology` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::ASTROLOGY;
    /// Choose `cursive` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::CURSIVE;
    /// Look up `cyrilc_1` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::CYRILC_1;
    /// Choose `cyrillic` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::CYRILLIC;
    /// Choose `futural` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::FUTURAL;
    /// Choose `futuram` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::FUTURAM;
    /// Look up `gothgbt` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::GOTHGBT;
    /// Look up `gothgrt` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::GOTHGRT;
    /// Choose `gothiceng` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::GOTHICENG;
    /// Choose `gothicger` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::GOTHICGER;
    /// Choose `gothicita` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::GOTHICITA;
    /// Look up `gothitt` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::GOTHITT;
    /// Choose `greek` glyphs by position. All 96 records have the same historical ID.
    pub use crate::hershey_data::GREEK;
    /// Look up `greekc` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::GREEKC;
    /// Look up `greeks` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::GREEKS;
    /// Choose `japanese` glyphs by position. All 193 records have the same historical
    /// ID.
    pub use crate::hershey_data::JAPANESE;
    /// Choose `markers` glyphs by position. All 97 records have the same historical
    /// ID.
    pub use crate::hershey_data::MARKERS;
    /// Choose `mathlow` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::MATHLOW;
    /// Choose `mathupp` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::MATHUPP;
    /// Choose `meteorology` glyphs by position. All 96 records have the same
    /// historical ID.
    pub use crate::hershey_data::METEOROLOGY;
    /// Choose `music` glyphs by position. All 96 records have the same historical ID.
    pub use crate::hershey_data::MUSIC;
    /// Look up `rowmand` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::ROWMAND;
    /// Look up `rowmans` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::ROWMANS;
    /// Look up `rowmant` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::ROWMANT;
    /// Look up `scriptc` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::SCRIPTC;
    /// Look up `scripts` glyphs by slot and inspect the original ID of each of the 96
    /// records.
    pub use crate::hershey_data::SCRIPTS;
    /// Choose `symbolic` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::SYMBOLIC;
    /// Choose `timesg` glyphs by position. All 96 records have the same historical ID.
    pub use crate::hershey_data::TIMESG;
    /// Choose `timesi` glyphs by position. All 96 records have the same historical ID.
    pub use crate::hershey_data::TIMESI;
    /// Choose `timesib` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::TIMESIB;
    /// Choose `timesr` glyphs by position. All 96 records have the same historical ID.
    pub use crate::hershey_data::TIMESR;
    /// Choose `timesrb` glyphs by position. All 96 records have the same historical
    /// ID.
    pub use crate::hershey_data::TIMESRB;
}

/// Creates native open curve strings for single-stroke text.
///
/// Each run of two or more positions must form a valid [`CurveString2`]. A lone
/// move draws no edge. Whitespace, including line breaks, advances horizontally
/// by six times `size`. Other characters advance by four fifths of their scaled
/// bearing difference.
/// Missing/malformed glyphs and failed strokes return typed errors before any
/// partial text is published. Empty text and blank glyphs remain successful.
///
/// The function validates every encoded record before checking the scale or
/// reading the text. Either sign of nonzero scale is supported. A zero sign
/// yields [`TextError::ZeroSize`] and an unresolved sign yields [`TextError::UndecidedSize`].
/// The default policy is strict. [`crate::evaluate_under`] carries the active policy
/// and its certainty receipt. Buffer checks cover representable capacity and reservation.
/// A stopped work scope returns [`TextError::Curve`] with [`CurveError::Blocked`],
/// even for empty output. The polls do not charge a per-glyph work budget.
pub fn strings(text: &str, font: &Font<'_>, size: Real) -> Result<Vec<CurveString2>, TextError> {
    check_curve_work()?;
    for (index, encoded) in font.data.iter().enumerate() {
        validate_record(index, encoded)?;
        check_curve_work()?;
    }
    let policy = crate::policy::principal_context();
    let sign = crate::classify::real_sign(&size, &policy);
    check_curve_work()?;
    match sign {
        Some(hyperreal::RealSign::Zero) => return Err(TextError::ZeroSize),
        Some(_) => {}
        None => {
            return Err(TextError::UndecidedSize {
                policy: policy.predicate_policy(),
            });
        }
    }
    let mut strings = Vec::new();
    let mut cursor_x = Real::zero();
    let fallback_advance = Real::from(6_u8) * size.clone();

    for character in text.chars() {
        check_curve_work()?;
        if character.is_whitespace() {
            cursor_x += fallback_advance.clone();
            continue;
        }

        let glyph = font.glyph(character)?;
        let strokes = glyph_strings(&glyph, &size, &cursor_x)?;
        reserve(&mut strings, strokes.len())?;
        strings.extend(strokes);

        let scaled_advance = Real::from(glyph.advance()) * size.clone() * Real::from(4_u8);
        cursor_x +=
            (scaled_advance / Real::from(5_u8)).expect("the Hershey advance divisor is nonzero");
    }
    check_curve_work()?;
    Ok(strings)
}

/// Apply signed scale and horizontal offset to each pen position and collect its strokes.
fn glyph_strings(
    glyph: &Glyph,
    scale: &Real,
    offset_x: &Real,
) -> Result<Vec<CurveString2>, TextError> {
    let mut strings = Vec::new();
    let mut points = Vec::new();

    for vector in &glyph.vectors {
        check_curve_work()?;
        let (x, y, starts_stroke) = match vector {
            Vector::MoveTo { x, y } => (*x, *y, true),
            Vector::LineTo { x, y } => (*x, *y, false),
        };
        if starts_stroke {
            retain_stroke(&mut strings, std::mem::take(&mut points))?;
        }
        reserve(&mut points, 1)?;
        points.push([
            offset_x.clone() + Real::from(x) * scale.clone(),
            Real::from(y) * scale.clone(),
        ]);
    }
    retain_stroke(&mut strings, points)?;
    Ok(strings)
}

/// Submit a run of at least two points to native line validation and propagate any failure.
fn retain_stroke(strings: &mut Vec<CurveString2>, points: Vec<[Real; 2]>) -> Result<(), TextError> {
    // A lone MoveTo draws no edge. A failed pen-down stroke must propagate.
    if points.len() >= 2 {
        let string = CurveString2::from_real_point_iter(points)?;
        reserve(strings, 1)?;
        strings.push(string);
    }
    Ok(())
}

/// Witnesses for integer decoding, catalog provenance, native layout and typed failures.
#[cfg(test)]
mod tests {
    use super::{Font, HersheyError, TextError, Vector, fonts, strings};
    use crate::Point2;
    use hyperreal::Real;

    /// A caller can edit either bearing after decoding. Both extreme
    /// differences need one more signed bit than either input.
    #[test]
    fn advance_covers_public_bearing_range() {
        let mut glyph = Font::new(&["MW"], 'A').glyph('A').unwrap();
        glyph.left_bearing = i32::MIN;
        glyph.right_bearing = i32::MAX;
        assert_eq!(glyph.advance(), i64::from(u32::MAX));
        std::mem::swap(&mut glyph.left_bearing, &mut glyph.right_bearing);
        assert_eq!(glyph.advance(), -i64::from(u32::MAX));
    }

    /// Denied work withholds blank and visible text. On retry a space
    /// advances six units and the next stroke starts at the shifted origin.
    #[test]
    fn denied_layout_preserves_font_for_retry() {
        let font = Font::new(&["MWRRSR"], 'A');
        for text in ["", " ", " A"] {
            crate::test_support::after_denial(|| {
                assert_eq!(
                    strings(text, &font, Real::one()),
                    Err(TextError::Curve(crate::CurveError::Blocked {
                        reason: crate::UncertaintyReason::BudgetExhausted
                    }))
                );
            });
        }
        let strokes = strings(" A", &font, Real::one()).unwrap();
        assert_eq!(strokes.len(), 1);
        assert_eq!(strokes[0].start(), Some(&pt!(6, 0)));
        assert_eq!(strokes[0].end(), Some(&pt!(7, 0)));
    }

    /// Decode two independent strokes and their advance from one caller-defined record.
    #[test]
    fn custom_font_decodes_bearings_and_pen_lifts() {
        let font = Font::new(&["MWRMNV RRMVV"], 'A');
        let glyph = font.glyph('A').unwrap();

        assert_eq!(glyph.advance(), 10);
        assert_eq!(glyph.historical_id, None);
        assert_eq!(
            glyph.vectors,
            vec![
                Vector::MoveTo { x: 0, y: -5 },
                Vector::LineTo { x: -4, y: 4 },
                Vector::MoveTo { x: 0, y: -5 },
                Vector::LineTo { x: 4, y: 4 },
            ]
        );
        assert_eq!(font.glyph('@'), Err(HersheyError::NoSuchGlyph('@')));
    }

    /// A glyph entirely to one side of the origin retains the origin in its bounds.
    /// Bearings can be reversed and still determine the signed horizontal advance.
    #[test]
    fn bounds_include_origin_and_bearings_outside_the_pen_positions() {
        let font = Font::new(&["UTVWWX", "NMOOPP"], 'A');
        for (slot, expected) in [(0, (0, 0, 5, 6)), (1, (-5, -3, 0, 0))] {
            let glyph = font.glyph_by_index(slot).unwrap();
            assert_eq!(
                (glyph.min_x, glyph.min_y, glyph.max_x, glyph.max_y),
                expected
            );
            assert_eq!(glyph.advance(), -1);
        }
    }

    /// Check catalog size, exceptional slot counts, the stable name and a historical record ID.
    #[test]
    fn built_in_catalog_is_compiled_and_named() {
        assert_eq!(fonts::ALL.len(), 32);
        assert_eq!(fonts::FUTURAL.len(), 96);
        assert_eq!(fonts::JAPANESE.len(), 193);
        assert_eq!(fonts::MARKERS.len(), 97);
        assert_eq!(fonts::TIMESRB.name(), "timesrb");
        assert_eq!(fonts::CYRILC_1.historical_id(0), Some(2199));
        assert!(fonts::ALL.iter().all(|font| !font.is_empty()));
    }

    /// Decode two copies of a built-in letter separated by whitespace and require rational coordinates.
    #[test]
    fn built_in_ascii_text_produces_exact_native_strokes() {
        let strokes = strings("A A", &fonts::FUTURAL, Real::one()).unwrap();

        assert!(!strokes.is_empty());
        assert!(
            strokes
                .iter()
                .flat_map(|stroke| stroke.segments())
                .all(|segment| segment.start().x().exact_rational().is_some()
                    && segment.start().y().exact_rational().is_some())
        );
    }

    /// Check whole-table validation, an absent glyph, a degenerate stroke, and signed or zero scale.
    #[test]
    fn failures_never_publish_empty_or_partial_strokes() {
        let valid = Font::new(&["MWRMNV RRMVV"], 'A');
        let invalid = Font::new(&["MWRMNV RRMVV", "M"], 'A');
        for text in ["", " ", "ABA"] {
            assert_eq!(
                strings(text, &invalid, Real::one()),
                Err(TextError::Font(HersheyError::InvalidGlyph(1)))
            );
        }
        assert_eq!(
            strings("AB", &valid, Real::one()),
            Err(TextError::Font(HersheyError::NoSuchGlyph('B')))
        );
        assert!(matches!(
            strings("A", &Font::new(&["MWRRRR"], 'A'), Real::one()),
            Err(TextError::Curve(_))
        ));
        for text in ["", "A"] {
            assert_eq!(
                strings(text, &valid, Real::zero()),
                Err(TextError::ZeroSize)
            );
        }
        assert!(strings(" \n\t", &valid, Real::one()).unwrap().is_empty());
        assert!(
            strings("A", &Font::new(&["MW"], 'A'), Real::one())
                .unwrap()
                .is_empty()
        );
        assert_eq!(strings("A", &valid, -Real::one()).unwrap().len(), 2);
    }

    /// Decode every catalog slot and check that a capacity overflow preserves the existing buffer.
    #[test]
    fn catalog_records_and_buffer_capacity_are_checked() {
        for font in fonts::ALL {
            assert!(strings("", &font, Real::one()).unwrap().is_empty());
            for index in 0..font.len() {
                let glyph = font.glyph_by_index(index).unwrap();
                let id = font
                    .historical_id(index)
                    .expect("each catalog slot has a source ID");
                assert_eq!(glyph.historical_id, Some(id));
                let mapped = char::from_u32(font.first_character() as u32 + index as u32).unwrap();
                assert_eq!(font.glyph(mapped).unwrap(), glyph);
            }
        }
        let mut values = vec![0_u8];
        assert_eq!(
            super::reserve(&mut values, usize::MAX),
            Err(HersheyError::CapacityOverflow)
        );
        assert_eq!(values, [0]);
    }

    /// Retry the same trigonometric zero under strict policy after an approximate size decision.
    #[test]
    fn policy_scope_does_not_turn_an_unproved_scale_into_a_strict_fact() {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let size = &sine * &sine + &cosine * &cosine - Real::one();
        let font = Font::new(&["MWRMNV RRMVV"], 'A');
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
            hyperlimit::PredicatePolicy::STRICT,
        ] {
            let outcome = crate::evaluate_under(policy, || strings("A", &font, size.clone()));
            if policy == hyperlimit::PredicatePolicy::STRICT {
                assert!(matches!(
                    outcome.into_unverified(),
                    Err(TextError::UndecidedSize { .. } | TextError::ZeroSize)
                ));
            } else if outcome.as_unverified().is_ok() {
                assert!(!outcome.is_certified());
            }
        }
    }
}
