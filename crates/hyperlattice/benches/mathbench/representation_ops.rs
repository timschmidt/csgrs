/// Time a combined vector, matrix and complex workload on 22 shared scalar recipes.
///
/// Labels are benchmark identifiers, not checked internal tags or a proof of exhaustive
/// representation coverage. In particular One labels the rational 3/2, not the value
/// one; Irrational labels the computable recipe sin(1), not an irrationality proof.
/// Construction can reuse symbolic dependencies and simplify expressions.
/// Check the public kind after each registration, including filtered rows.
///
/// | Label | Mathematical input |
/// | --- | --- |
/// | One | 3/2 |
/// | Pi | pi |
/// | PiPow | pi squared |
/// | PiInv | 1/pi |
/// | PiExp | pi times e |
/// | PiInvExp | e/pi |
/// | PiSqrt | pi times sqrt(2) |
/// | ConstProduct | pi squared times e |
/// | ConstOffset | pi minus 3 |
/// | ConstProductSqrt | pi squared times e times sqrt(2) |
/// | Sqrt | sqrt(2) |
/// | Exp | exp(2) |
/// | Ln | ln(3) |
/// | LnAffine | ln(2e), mathematically ln(2)+1 |
/// | LnProduct | ln(2) times ln(3) |
/// | Log10 | base-ten logarithm of 2 |
/// | Log2 | base-two logarithm of 3 |
/// | Pow10 | 10 raised to 1/7 |
/// | Pow2 | 2 raised to 1/7 |
/// | SinPi | sin(pi/5) |
/// | TanPi | tan(pi/5) |
/// | Irrational | sin(1), with argument in radians |
///
/// For scalar x, construct vector (x,1,2), matrix `[[x,1,0],[0,2,1],[1,0,3]]`
/// and complex number x+i. Return the self-dot, determinant and complex cube
/// together to `black_box`. The integration suite checks the expanded formulas
/// x²+5, 6x+1 and (x³−3x)+(3x²−1)i outside Criterion. That check rejects
/// proved inequality. If equality and the difference sign remain undecided
/// at precision −160, overlapping enclosures leave the identity unresolved.
/// A positive complex power error panics. The workload selects no Hyperlimit
/// predicate policy.
///
/// Recipes are constructed before registration. SmallInput batched setup clones
/// each retained scalar outside the measured routine, so this is not reconstruction
/// of a fresh symbolic source or a cold-cache guarantee. Inside the routine, scalar
/// clones/constants, object construction and all three operations are measured.
/// Criterion drops the returned tuple after the batched measured interval; local
/// objects are destroyed inside the routine. The group requests 20 samples, 250 ms
/// warm-up and 750 ms measurement per row, not a total runtime or resource bound.
/// There is no separate dispatch-trace hook in this family, so the driver's trace-only
/// mode still constructs recipes but filters out these measured rows.
fn bench_real_representations(c: &mut Criterion) {
    let cases = representations::optimized_certificate_representatives();
    assert_eq!(cases.len(), 22, "update the Real representation benchmark");

    let mut group = c.benchmark_group("real_representations");
    group
        .sample_size(20)
        .warm_up_time(std::time::Duration::from_millis(250))
        .measurement_time(std::time::Duration::from_millis(750));

    for case in cases {
        group.bench_function(case.certificate, |b| {
            b.iter_batched(
                || case.value.clone(),
                |value| black_box(representation_products::evaluate(value)),
                BatchSize::SmallInput,
            )
        });
        assert_eq!(
            case.value.detailed_facts().symbolic.kind,
            case.public_kind,
            "{}",
            case.certificate
        );
    }
    group.finish();
}
