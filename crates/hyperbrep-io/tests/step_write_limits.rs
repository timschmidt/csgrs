//! Inclusive selected-writer limits for output counts, rational components and encoded text.

use hyperbrep::{OperationContext, Point3, Real, WorkBudget, builder};
use hyperbrep_io::{
    part21::NumberLimits,
    step::{
        StepBody, StepFile, StepReadOptions, StepWriteOptions, WriteErrorKind, WriteResource,
        write_faceted,
    },
};
/// Use strict predicates with zero solver refinements and promotions for the exact box
/// fixtures.
fn context() -> OperationContext {
    OperationContext::strict(WorkBudget {
        refinements: 0,
        promotions: 0,
    })
}
/// Lower the measured entity, edge-use and byte counts independently, then require
/// byte-identical output on retry.
#[test]
fn output_counts_are_inclusive_and_rejections_can_be_retried() {
    let bodies =
        builder::cuboid(Point3::origin(), Point3::new(1.into(), 1.into(), 1.into())).unwrap();
    let inputs = [StepBody {
        solid: bodies.bodies().next().unwrap(),
        name: "unit",
    }];
    let mut options = StepWriteOptions::new("limits.step", "2026-10-15T00:00:00");
    let output = write_faceted(&inputs, &options, &context())
        .result
        .unwrap()
        .unwrap();
    let file = StepFile::read(output.text().as_bytes(), &StepReadOptions::default()).unwrap();
    options.limits.output_bytes = output.text().len();
    options.limits.entities = file.syntax().entities().len();
    options.limits.edge_uses = 24;
    for resource in [
        WriteResource::OutputBytes,
        WriteResource::Entities,
        WriteResource::EdgeUses,
    ] {
        let mut small = options.clone();
        let limit = match resource {
            WriteResource::OutputBytes => &mut small.limits.output_bytes,
            WriteResource::Entities => &mut small.limits.entities,
            WriteResource::EdgeUses => &mut small.limits.edge_uses,
            _ => unreachable!(),
        };
        *limit -= 1;
        let error = write_faceted(&inputs, &small, &context())
            .result
            .unwrap()
            .unwrap_err();
        assert!(
            matches!(error.kind,WriteErrorKind::Limit {resource: actual, ..} if actual == resource)
        );
        assert_eq!(
            write_faceted(&inputs, &options, &context())
                .result
                .unwrap()
                .unwrap()
                .text(),
            output.text()
        );
    }
    assert!(matches!(
        write_faceted(&[], &options, &context())
            .result
            .unwrap()
            .unwrap_err()
            .kind,
        WriteErrorKind::Invalid(_)
    ));
}

/// Exercise separate mantissa, exponent and intermediate-width refusals through public faceted
/// export.
#[test]
fn decimal_significand_exponent_and_integer_storage_have_separate_limits() {
    for (coordinate, digits, exponent, expected) in [
        ("0.125", 3, 3, None),
        ("0.125", 2, 3, Some(WriteResource::DecimalDigits)),
        ("0.125", 3, 2, Some(WriteResource::DecimalExponent)),
        ("1000", 1, 3, None),
        ("1000", 1, 2, Some(WriteResource::DecimalExponent)),
        ("0.00001", 1, 5, None),
        ("0.00001", 1, 4, Some(WriteResource::DecimalExponent)),
        ("1", 0, 5, Some(WriteResource::DecimalDigits)),
    ] {
        let value = Real::new(coordinate.parse::<hyperreal::Rational>().unwrap());
        let bodies =
            builder::cuboid(Point3::origin(), Point3::new(value, 1.into(), 1.into())).unwrap();
        let mut options = StepWriteOptions::new("numbers.step", "2026-10-15T00:00:00");
        options.limits.number = NumberLimits { digits, exponent };
        let output = write_faceted(
            &[StepBody {
                solid: bodies.bodies().next().unwrap(),
                name: "number",
            }],
            &options,
            &context(),
        )
        .result
        .unwrap();
        if let Some(resource) = expected {
            assert!(
                matches!(output.unwrap_err().kind,WriteErrorKind::Limit {resource: actual, ..} if actual == resource),
                "{coordinate}"
            );
        } else {
            output.unwrap();
        }
    }
    // The source width fits 8 bits, but its fractional decimal coefficient does not.
    let eighth = (Real::one() / Real::from(128)).unwrap();
    let bodies =
        builder::cuboid(Point3::origin(), Point3::new(eighth, 1.into(), 1.into())).unwrap();
    let mut options = StepWriteOptions::new("bits.step", "2026-10-15T00:00:00");
    options.limits.number_bits = 8;
    assert!(matches!(
        write_faceted(
            &[StepBody {
                solid: bodies.bodies().next().unwrap(),
                name: "binary"
            }],
            &options,
            &context()
        )
        .result
        .unwrap()
        .unwrap_err()
        .kind,
        WriteErrorKind::Limit {
            resource: WriteResource::NumberBits,
            ..
        }
    ));
}

/// Check the physical string limit on encoded ASCII, doubled apostrophes and escaped
/// supplementary Unicode scalars.
#[test]
fn escaped_string_expansion_obeys_the_physical_step_limit() {
    let bodies =
        builder::cuboid(Point3::origin(), Point3::new(1.into(), 1.into(), 1.into())).unwrap();
    let inputs = [StepBody {
        solid: bodies.bodies().next().unwrap(),
        name: "unit",
    }];
    for name in ["x".repeat(32_767), "'".repeat(16_383), "🙂".repeat(2047)] {
        let options = StepWriteOptions::new(&name, "2026-10-15T00:00:00");
        let output = write_faceted(&inputs, &options, &context())
            .result
            .unwrap()
            .unwrap();
        let file = StepFile::read(output.text().as_bytes(), &StepReadOptions::default()).unwrap();
        assert_eq!(file.header().name, name);
    }
    for name in ["x".repeat(32_768), "'".repeat(16_384), "🙂".repeat(2048)] {
        let options = StepWriteOptions::new(&name, "2026-10-15T00:00:00");
        assert!(matches!(
            write_faceted(&inputs, &options, &context())
                .result
                .unwrap()
                .unwrap_err()
                .kind,
            WriteErrorKind::Limit {
                resource: WriteResource::StringBytes,
                ..
            }
        ));
    }
}

/// Three metres per output unit can be retained as an unreduced intersection
/// coordinate. Both writers must admit its stored width before reduction and
/// produce the same exchange as the integer scale when that width fits.
#[test]
fn generated_scale_checks_stored_width_before_decimal_conversion() {
    let bodies =
        builder::cuboid(Point3::origin(), Point3::new(3.into(), 3.into(), 3.into())).unwrap();
    let inputs = [StepBody {
        solid: bodies.bodies().next().unwrap(),
        name: "cube",
    }];
    for advanced in [false, true] {
        let write = |options: &StepWriteOptions<'_>| {
            if advanced {
                hyperbrep_io::step::write_advanced(&inputs, options, &context())
                    .result
                    .unwrap()
                    .map(|s| (s.representation(), s.into_text()))
            } else {
                write_faceted(&inputs, options, &context())
                    .result
                    .unwrap()
                    .map(|s| (s.representation(), s.into_text()))
            }
        };
        let mut options = StepWriteOptions::new("three.step", "2026-12-11T00:00:00");
        options.length_unit.metres_per_unit = Real::from(3);
        options.limits.number_bits = 97;
        let expected = write(&options).unwrap();
        let extent = 281_474_976_710_662.0;
        let diagonal = hyperreal::ExactDyadicLine2::from_f64([0., 0.], [extent, extent]).unwrap();
        let (_, [scale, _]) = diagonal
            .intersection_point_f64([0., 3.], [extent, 3.])
            .unwrap();
        assert_eq!(
            scale.exact_rational_ref().unwrap().reduction_input_bits(),
            98
        );
        options.length_unit.metres_per_unit = scale;
        for warm in [false, true] {
            if warm {
                assert_eq!(
                    options
                        .length_unit
                        .metres_per_unit
                        .exact_rational_ref()
                        .unwrap()
                        .numerator(),
                    &3_u8.into()
                );
            }
            let error = write(&options).expect_err("98-bit stored ratio exceeds 97 bits");
            assert!(matches!(
                error.kind,
                WriteErrorKind::Limit {
                    resource: WriteResource::NumberBits,
                    observed: 98,
                    limit: 97
                }
            ));
            assert_eq!(error.body, None);
            assert_eq!(error.entity, None);
        }
        options.limits.number_bits = 98;
        let actual = write(&options).unwrap();
        assert_eq!(actual, expected);
        let (representation, text) = actual;
        let file = StepFile::read(text.as_bytes(), &StepReadOptions::default()).unwrap();
        let imported = file
            .import_representation(
                representation,
                &hyperbrep_io::step::ImportLimits::default(),
                &context(),
            )
            .result
            .unwrap()
            .unwrap();
        let [body] = imported.bodies() else {
            panic!("single cuboid")
        };
        assert_eq!(body.solid().volume().unwrap(), Real::from(27));
        assert_eq!(
            body.solid()
                .classify_point(&Point3::new(3.into(), 1.into(), 1.into()))
                .unwrap(),
            hyperbrep::SolidPointLocation::Boundary
        );
    }
}
