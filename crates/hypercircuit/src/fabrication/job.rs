//! Millimetre fields shared by Gerber Job export, CAM audit and release replay.
//! The file carries independent binary64 projections. Only the semantic PCB
//! supplies the exact dimensions needed to reproduce those projections.

use super::{FabricationPackageError, PcbLayout, Real, StackupLayerKind};
#[cfg(feature = "drc")]
use serde::Deserialize;

/// The layout-dependent part of the Job. File attributes and board identity
/// are checked separately against the payload inventory and manifest.
#[derive(PartialEq)]
#[cfg_attr(feature = "drc", derive(Deserialize), serde(rename_all = "PascalCase"))]
pub(super) struct JobDimensions {
    /// Board-wide values, including the count of conducting layers.
    pub(super) general_specs: Specs,
    /// Every layer in the physical order supplied by the design.
    pub(super) material_stackup: Vec<Layer>,
}

/// Whole-board projections. The thickness comes from the exact sum before rounding.
#[derive(PartialEq, serde::Serialize)]
#[cfg_attr(feature = "drc", derive(Deserialize))]
#[serde(rename_all = "PascalCase")]
pub(super) struct Specs {
    /// Number of copper entries, excluding masks and dielectrics.
    layer_number: usize,
    /// Total thickness across all materials.
    board_thickness: Dimension,
    /// Linear exterior bounding box spans. Curved profiles omit this field.
    #[serde(skip_serializing_if = "Option::is_none")]
    #[cfg_attr(feature = "drc", serde(default, deserialize_with = "Size::present"))]
    size: Option<Size>,
}

/// Axis-aligned spans measured before any CAM coordinate quantization.
#[derive(PartialEq, serde::Serialize)]
#[cfg_attr(feature = "drc", derive(Deserialize))]
#[serde(rename_all = "PascalCase")]
struct Size {
    /// Rightmost minus leftmost exterior coordinate.
    x: Dimension,
    /// Highest minus lowest exterior coordinate.
    y: Dimension,
}

/// Physical layer facts expressible by this writer.
#[derive(PartialEq, serde::Serialize)]
#[cfg_attr(feature = "drc", derive(Deserialize))]
#[serde(rename_all = "PascalCase")]
pub(super) struct Layer {
    /// Job category. Custom stackup roles share the Other category.
    #[serde(rename = "Type")]
    kind: Kind,
    /// Independently projected thickness of this layer alone.
    thickness: Dimension,
    /// Authored material name when supplied.
    #[serde(skip_serializing_if = "Option::is_none")]
    material: Option<String>,
}

impl Layer {
    /// Only conductors contribute to the Job's layer count.
    fn conductor_count(layers: &[Self]) -> usize {
        layers
            .iter()
            .filter(|layer| layer.kind == Kind::Copper)
            .count()
    }
}

/// Categories emitted by the Hypercircuit stackup writer.
#[derive(PartialEq, serde::Serialize)]
#[cfg_attr(feature = "drc", derive(Deserialize))]
enum Kind {
    /// Conducting layer counted in LayerNumber.
    Copper,
    /// Insulating layer between conductors.
    Dielectric,
    /// Solder resist coating.
    SolderMask,
    /// Custom source role without a dedicated category.
    Other,
}

/// A finite, strictly positive binary64 length in millimetres.
#[derive(PartialEq, serde::Serialize)]
struct Dimension(
    /// Rounded value. Zero, including signed underflow, is invalid.
    f64,
);

impl Dimension {
    /// Round the scaled exact value once. The floor limits refinement
    /// requests, leaving wide rational arithmetic and total work uncapped.
    fn project(value: Real, field: &str) -> Result<Self, FabricationPackageError> {
        let rounded =
            value
                .to_f64_rounded(-4096)
                .map_err(|source| FabricationPackageError::Projection {
                    field: field.into(),
                    source,
                })?;
        if rounded <= 0.0 {
            return Err(FabricationPackageError::InvalidDimension(field.into()));
        }
        Ok(Self(rounded))
    }
}

#[cfg(feature = "drc")]
impl<'de> Deserialize<'de> for Dimension {
    /// Parse the original number token with Rust's correctly rounded parser.
    /// The default JSON floating-point decoder can move a value by one ULP.
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let raw = <&serde_json::value::RawValue>::deserialize(deserializer)?;
        raw.get()
            .parse::<f64>()
            .ok()
            .filter(|x| x.is_finite() && *x > 0.0)
            .map(Self)
            .ok_or_else(|| serde::de::Error::custom("expected a positive finite Job dimension"))
    }
}

impl JobDimensions {
    /// Use the exact source-to-millimetre scale for each projection. A
    /// refused comparison or failed projection prevents the whole export.
    pub(super) fn project(
        layout: &PcbLayout,
        scale: &Real,
    ) -> Result<Self, FabricationPackageError> {
        let layers = &layout.stackup.layers;
        let total = layers
            .iter()
            .fold(Real::zero(), |sum, layer| sum + layer.thickness.clone());
        let board_thickness = Dimension::project(total * scale, "GeneralSpecs.BoardThickness")?;
        let size = Size::project(layout, scale)?;
        let material_stackup = layers
            .iter()
            .enumerate()
            .map(|(index, layer)| {
                let kind = match &layer.kind {
                    StackupLayerKind::Conductor(_) => Kind::Copper,
                    StackupLayerKind::Dielectric => Kind::Dielectric,
                    StackupLayerKind::SolderMask => Kind::SolderMask,
                    StackupLayerKind::Custom(_) => Kind::Other,
                };
                let thickness = Dimension::project(
                    &layer.thickness * scale,
                    &format!("MaterialStackup[{index}].Thickness"),
                )?;
                Ok(Layer {
                    kind,
                    thickness,
                    material: layer.material.clone(),
                })
            })
            .collect::<Result<Vec<_>, FabricationPackageError>>()?;
        let layer_number = Layer::conductor_count(&material_stackup);
        Ok(Self {
            general_specs: Specs {
                layer_number,
                board_thickness,
                size,
            },
            material_stackup,
        })
    }
}

impl Size {
    /// Preserve the strict comparison receipt for the first undecided bound.
    /// Only an arc or cubic in the exterior permits omission of both spans.
    fn project(layout: &PcbLayout, scale: &Real) -> Result<Option<Self>, FabricationPackageError> {
        let Some(points) = layout.outline.exterior.linear_vertices() else {
            return Ok(None);
        };
        let first = points
            .first()
            .ok_or_else(|| FabricationPackageError::InvalidDimension("GeneralSpecs.Size".into()))?;
        let (mut min_x, mut max_x) = (&first.x, &first.x);
        let (mut min_y, mut max_y) = (&first.y, &first.y);
        for (vertex, point) in points.iter().enumerate().skip(1) {
            for (field, value, min, max) in [
                ("GeneralSpecs.Size.X", &point.x, &mut min_x, &mut max_x),
                ("GeneralSpecs.Size.Y", &point.y, &mut min_y, &mut max_y),
            ] {
                let compare = |bound: &Real| {
                    crate::predicate::required_order(value, bound).map_err(|receipt| {
                        FabricationPackageError::UndecidedJobExtent {
                            field,
                            vertex,
                            needed: receipt.needed,
                            stage: receipt.stage,
                        }
                    })
                };
                if compare(min)?.is_lt() {
                    *min = value;
                }
                if compare(max)?.is_gt() {
                    *max = value;
                }
            }
        }
        Ok(Some(Self {
            x: Dimension::project((max_x - min_x) * scale, "GeneralSpecs.Size.X")?,
            y: Dimension::project((max_y - min_y) * scale, "GeneralSpecs.Size.Y")?,
        }))
    }
}

#[cfg(feature = "drc")]
impl Size {
    /// A present Size must contain both dimensions. Only absence means
    /// the exterior has no reported linear bounds.
    fn present<'de, D: serde::Deserializer<'de>>(
        deserializer: D,
    ) -> Result<Option<Self>, D::Error> {
        Self::deserialize(deserializer).map(Some)
    }
}

#[cfg(feature = "drc")]
use hyperreal::Rational;

/// Twice the preimage of a positive binary64 projection under nearest-even
/// rounding. Doubling keeps both midpoint bounds as sums of exact dyadics.
#[cfg(feature = "drc")]
struct RoundingInterval {
    /// Twice the smallest possible source, or its infimum for an open end.
    lower: Rational,
    /// Twice the largest possible source, or its supremum for an open end.
    upper: Rational,
    /// An even significand owns both ties. A sum owns its endpoints only
    /// when each summand owns the corresponding endpoint.
    closed: bool,
}

#[cfg(feature = "drc")]
impl RoundingInterval {
    /// At MAX use the next binade boundary 2^1024, one final step above
    /// MAX. Its midpoint with MAX rounds out of range and is excluded.
    fn of(&Dimension(f): &Dimension) -> Self {
        let value = Rational::try_from(f).expect("finite Job dimension");
        let previous = Rational::try_from(f.next_down()).expect("positive Job dimension");
        let next = if f == f64::MAX {
            &value + (&value - &previous)
        } else {
            Rational::try_from(f.next_up()).expect("finite successor below MAX")
        };
        Self {
            lower: previous + &value,
            upper: value + next,
            closed: f.to_bits() & 1 == 0,
        }
    }

    /// An independent exact source is possible only when the sum of the
    /// layer intervals meets the total's interval, respecting ties.
    fn admits_sum(&self, layers: &[Layer]) -> bool {
        let mut sum = Self {
            lower: Rational::zero(),
            upper: Rational::zero(),
            closed: true,
        };
        for layer in layers {
            let row = Self::of(&layer.thickness);
            sum.lower = sum.lower + row.lower;
            sum.upper = sum.upper + row.upper;
            sum.closed &= row.closed;
        }
        if self.closed && sum.closed {
            self.lower <= sum.upper && sum.lower <= self.upper
        } else {
            self.lower < sum.upper && sum.lower < self.upper
        }
    }
}

#[cfg(feature = "drc")]
impl JobDimensions {
    /// Check the writer's numeric profile and necessary consistency of
    /// independent rounding. This cannot recover the original stackup.
    pub(super) fn read(bytes: &[u8]) -> Result<Self, String> {
        let job: Self =
            serde_json::from_slice(bytes).map_err(|e| format!("invalid Job dimensions: {e}"))?;
        let layers = &job.material_stackup;
        let count = Layer::conductor_count(layers);
        if count == 0 || count != job.general_specs.layer_number {
            return Err(
                "GeneralSpecs.LayerNumber must equal the positive copper layer count".into(),
            );
        }
        if !RoundingInterval::of(&job.general_specs.board_thickness).admits_sum(layers) {
            return Err("GeneralSpecs.BoardThickness conflicts with MaterialStackup".into());
        }
        Ok(job)
    }
}

/// Compare a Job with the exact board using the unit declared by its
/// manifest. Propagate scalar and predicate refusals through the release.
#[cfg(all(feature = "drc", feature = "interchange"))]
pub(crate) fn verify_job_dimensions(
    bytes: &[u8],
    layout: &PcbLayout,
    unit: super::FabricationLengthUnit,
) -> Result<(), crate::ManufacturingReleaseError> {
    let actual = JobDimensions::read(bytes).map_err(crate::ManufacturingReleaseError::Evidence)?;
    let expected = JobDimensions::project(layout, &unit.millimeter_factor())
        .map_err(crate::ReleaseError::from)?;
    if actual != expected {
        return Err(crate::ManufacturingReleaseError::Evidence(
            "Gerber Job dimensions or stackup differ from the semantic PCB".into(),
        ));
    }
    Ok(())
}

/// Exercise adjacent rounding intervals at the least representable spacing.
#[cfg(all(test, feature = "drc"))]
mod tests {
    use super::*;

    /// In units of the least subnormal, three exact 1.5s round to 2
    /// apiece and 4 in total. Three values rounding to 1 must sum to
    /// strictly more than 1.5 and thus cannot also round to 1.
    #[test]
    fn job_sum_accepts_only_shared_even_ties() {
        for (layer, total, valid) in [(2, 4, true), (1, 1, false), (2, 3, false)] {
            let row = serde_json::json!({"Type": "Copper", "Thickness": f64::from_bits(layer)});
            let bytes = serde_json::to_vec(&serde_json::json!({
                "GeneralSpecs": {"LayerNumber": 3, "BoardThickness": f64::from_bits(total)},
                "MaterialStackup": [row, row, row],
            }))
            .unwrap();
            assert_eq!(JobDimensions::read(&bytes).is_ok(), valid);
        }
    }
}
