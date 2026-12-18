//! Estimate occupied KiCad text space for readiness checks.
//! The rectangle neither reproduces glyphs nor guarantees containment.

use crate::Scalar;
use crate::geometry::{Polygon, exact_real};
use crate::sexp::Sexp;

/// Estimate width from 0.65 times the font width per Unicode scalar
/// on the longest line and height from the line count. Count at least
/// one row and column. Add one stroke thickness to both dimensions.
/// Take absolute metrics. Missing or unparseable values default
/// to height 1 mm, width equal to height and thickness 15% of height.
///
/// Return an unrotated box relative to the insertion point. Import
/// the binary64 size estimate before halving either side. The caller
/// places both justification and corners with one KiCad rotation.
/// Missing or empty text and nonpositive or nonfinite dimensions give
/// `None`. Polygon construction failures stay on the returned polygon.
pub(super) fn text_bbox_polygon(primitive: &Sexp) -> Option<Polygon> {
    let text = text_value(primitive)?;
    if text.is_empty() {
        return None;
    }

    let effects = primitive.named_child("effects");
    let font = effects.and_then(|effects| effects.named_child("font"));
    let text_height = font
        .and_then(|font| font.named_child("size"))
        .and_then(|size| size.f64_at(1))
        .unwrap_or(1.0)
        .abs();
    let text_width = font
        .and_then(|font| font.named_child("size"))
        .and_then(|size| size.f64_at(2))
        .unwrap_or(text_height)
        .abs();
    let thickness = font
        .and_then(|font| font.named_child("thickness"))
        .and_then(|thickness| thickness.f64_at(1))
        .unwrap_or(text_height * 0.15)
        .abs();

    let line_count = text.lines().count().max(1);
    let max_chars = text
        .lines()
        .map(|line| line.chars().count())
        .max()
        .unwrap_or_else(|| text.chars().count())
        .max(1);
    let bbox_width = text_width * max_chars as f64 * 0.65 + thickness;
    let bbox_height = text_height * line_count as f64 + thickness;
    if !(bbox_width.is_finite() && bbox_height.is_finite())
        || bbox_width <= 0.0
        || bbox_height <= 0.0
    {
        return None;
    }

    let justify = effects.and_then(|effects| effects.named_child("justify"));
    let [x0, x1] = justified_extent(justify, bbox_width, "left", "right");
    let [y0, y1] = justified_extent(justify, bbox_height, "top", "bottom");
    Some(Polygon::from_source_ring(&[
        [x0.clone(), y0.clone()],
        [x1.clone(), y0],
        [x1, y1.clone()],
        [x0, y1],
    ]))
}

/// Prefer the payload after the footprint text kind. If absent, fall
/// back to the first argument, which can be the kind itself. Other
/// records use the first argument directly.
fn text_value(primitive: &Sexp) -> Option<&str> {
    if primitive.list_name() == Some("fp_text") {
        primitive.atom_at(2).or_else(|| primitive.atom_at(1))
    } else {
        primitive.atom_at(1)
    }
}

/// An anchor at the low edge wins conflicting flags. Center the
/// interval when neither flag occurs. Ignore mirror and upright rules.
fn justified_extent(justify: Option<&Sexp>, size: f64, low: &str, high: &str) -> [Scalar; 2] {
    let has = |flag| {
        justify.is_some_and(|list| {
            list.children()
                .iter()
                .any(|item| item.as_atom() == Some(flag))
        })
    };
    let length = exact_real(size);
    if has(low) {
        [Scalar::zero(), length]
    } else if has(high) {
        [-length, Scalar::zero()]
    } else {
        let half = crate::scalar::half(&length);
        [-&half, half]
    }
}
