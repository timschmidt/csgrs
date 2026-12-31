//! Optional dispatch sampling for the Hyperlimit predicate benchmark executable.
//!
//! With dispatch-trace, records calling-thread events outside Criterion timing
//! loops and retains named snapshots for a Markdown report. The global row map
//! persists between run-start and write calls; workers need their own tracing
//! arrangement. Without the feature, callbacks are not invoked and an explicit
//! write request fails. Samples are diagnostic observations, not correctness, certainty, or
//! completed-workload evidence. Timing comparisons require non-tracing builds.

/// Feature-enabled sampling and Markdown reporting over Hyperreal's thread-local trace state.
///
/// The run switch and retained row map are process-global; recording counters are
/// per-thread. This helper neither merges worker traces nor validates sample results.
#[cfg(feature = "dispatch-trace")]
mod enabled {
    use std::collections::BTreeMap;
    use std::hint::black_box;
    use std::path::Path;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Mutex, OnceLock};

    /// Lazily allocated global row map, ordered by name and retained for the process lifetime.
    ///
    /// A single benchmark driver starts each run. There is no retained-memory bound.
    static ROWS: OnceLock<Mutex<BTreeMap<String, hyperreal::dispatch_trace::TraceSnapshot>>> =
        OnceLock::new();
    /// Sticky process-global switch permitting sampling after begin_trace_run; initially false.
    static TRACE_RUN: AtomicBool = AtomicBool::new(false);

    /// Return the lazily initialized global map mutex without clearing or locking its rows.
    fn rows() -> &'static Mutex<BTreeMap<String, hyperreal::dispatch_trace::TraceSnapshot>> {
        ROWS.get_or_init(|| Mutex::new(BTreeMap::new()))
    }

    /// Discard prior samples and enable recording. Call between runs on the
    /// single driver thread, with no pending samples. A poisoned map panics.
    pub fn begin_trace_run() {
        rows()
            .lock()
            .expect("dispatch trace rows lock poisoned")
            .clear();
        TRACE_RUN.store(true, Ordering::Relaxed);
    }

    /// Sample one closure once on the calling thread and retain a nonempty dispatch snapshot.
    ///
    /// Before enablement, does not invoke the closure or convert the name. Once enabled,
    /// resets this thread's counters, records the closure, and drains the resulting
    /// dispatch and rational counters. Worker threads are not collected automatically.
    /// Return InvalidInput for an empty dispatch vector and AlreadyExists for
    /// a duplicate name. Both errors preserve the prior rows.
    ///
    /// Not an isolated nested recorder: reset/drain can destroy an enclosing recording's
    /// counters, though the scalar recording guard restores its prior enabled flag.
    /// Captured values and name expressions are still created by the caller before
    /// entry, even when sampling is skipped. No correctness or certainty check occurs.
    ///
    /// # Panics
    ///
    /// Sample/name-conversion panics propagate; a poisoned row mutex panics. If the
    /// sample panics, no row is inserted and the post-sample drain is not reached.
    pub(super) fn trace_row(name: impl Into<String>, sample: impl FnOnce()) -> std::io::Result<()> {
        if !TRACE_RUN.load(Ordering::Relaxed) {
            return Ok(());
        }

        hyperreal::dispatch_trace::reset();
        hyperreal::dispatch_trace::with_recording(|| {
            sample();
        });
        let trace = hyperreal::dispatch_trace::take_trace();
        let name = name.into();
        if trace.dispatch.is_empty() {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidInput,
                format!("no dispatch events for {name}"),
            ));
        }
        let mut rows = rows().lock().expect("dispatch trace rows lock poisoned");
        match rows.entry(name) {
            std::collections::btree_map::Entry::Vacant(entry) => {
                entry.insert(trace);
                Ok(())
            }
            std::collections::btree_map::Entry::Occupied(entry) => Err(std::io::Error::new(
                std::io::ErrorKind::AlreadyExists,
                format!("duplicate dispatch row {}", entry.key()),
            )),
        }
    }

    /// Record one aggregate row by visiting the case slice in order and black-boxing each reference.
    ///
    /// Delegates to trace_row, inheriting its thread scope, reset/drain, duplicate-row,
    /// and panic behavior. No per-case normalization, warm-up, or outcome validation
    /// occurs here. Before enablement the callback is skipped. While recording,
    /// an empty or duplicate sample panics before publication.
    pub fn trace_cases<T>(name: impl Into<String>, cases: &[T], mut sample: impl FnMut(&T)) {
        trace_row(name, || {
            for case in cases {
                sample(black_box(case));
            }
        })
        .expect("invalid dispatch sample");
    }

    /// Write the requested Markdown snapshot from all retained rows.
    ///
    /// An empty map returns an error before publication. Holds the global map mutex
    /// through formatting and file I/O, emits rows in name order, and keeps them afterward.
    /// Correlation categories may overlap; operation summaries group labels, and rational
    /// peak operand bits are not a heap-memory measurement. No timing or completion
    /// certificate is produced. Row/label text is inserted without Markdown escaping.
    ///
    /// Stage the full snapshot beside its destination. A failed write returns
    /// the I/O error and leaves any previous report intact. Calling this function
    /// does not require the run flag to be enabled.
    ///
    /// # Panics
    ///
    /// Panics on a poisoned row mutex. Formatting while holding the lock can poison it
    /// if it unwinds; there is no recovery path here.
    pub fn write_report(path: &Path) -> std::io::Result<()> {
        let rows = rows().lock().expect("dispatch trace rows lock poisoned");
        if rows.is_empty() {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidInput,
                "no dispatch trace samples",
            ));
        }

        let mut out = String::new();
        out.push_str("# Hyperlimit Dispatch Trace\n\n");
        out.push_str("Generated by running `cargo bench --bench predicates --features dispatch-trace -- --write-dispatch-trace-md`. Each row is sampled outside Criterion's measured loop. Use a non-tracing benchmark build for timing comparisons; the trace feature intentionally compiles diagnostic hooks into hyperlimit and hyperreal.\n\n");
        out.push_str("## Correlation Summary\n\n");
        out.push_str("| Benchmark Row | Dispatch | Predicate | Linear Algebra | Object Facts | Scalar Facts | Detailed Facts | Unknown Facts | Rational Kinds | Sign/Zero Queries | Exact Reducers | Approximation | Approx Starts | Approx Cache | Refinement | Predicate Stages | Cache | Fallback/Abort | Rational Temps | Rational Reductions | Rational GCDs |\n");
        out.push_str("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n");
        for (row, trace) in rows.iter() {
            let summary = trace.correlation_summary();
            out.push_str(&format!(
                "| `{}` | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} |\n",
                row,
                summary.dispatch_events,
                summary.predicate_events,
                summary.linear_algebra_events,
                summary.object_fact_events,
                summary.scalar_fact_events,
                summary.detailed_fact_events,
                summary.unknown_fact_events,
                summary.exact_rational_kind_events,
                summary.sign_or_zero_query_events,
                summary.exact_reducer_events,
                summary.approximation_events,
                summary.approximation_start_events,
                summary.approximation_cache_events,
                summary.refinement_events,
                summary.predicate_decision_stage_events,
                summary.cache_events,
                summary.fallback_or_abort_events,
                summary.rational_temporaries,
                summary.rational_reductions,
                summary.rational_gcds
            ));
        }
        out.push('\n');
        out.push_str("## Dispatch Paths\n\n");
        out.push_str("| Benchmark Row | Layer | Operation | Path | Count |\n");
        out.push_str("| --- | --- | --- | --- | ---: |\n");
        for (row, trace) in rows.iter() {
            for count in &trace.dispatch {
                out.push_str(&format!(
                    "| `{}` | `{}` | `{}` | `{}` | {} |\n",
                    row, count.layer, count.operation, count.path, count.count
                ));
            }
        }
        out.push_str("\n## Operation Summary\n\n");
        out.push_str("| Benchmark Row | Layer | Operation | Count |\n");
        out.push_str("| --- | --- | --- | ---: |\n");
        for (row, trace) in rows.iter() {
            for summary in trace.operation_summaries() {
                out.push_str(&format!(
                    "| `{}` | `{}` | `{}` | {} |\n",
                    row, summary.layer, summary.operation, summary.count
                ));
            }
        }
        out.push_str("\n## Rational Reducer Summary\n\n");
        out.push_str("| Benchmark Row | Temporaries | Reductions | GCDs | Peak Operand Bits |\n");
        out.push_str("| --- | ---: | ---: | ---: | ---: |\n");
        for (row, trace) in rows.iter() {
            out.push_str(&format!(
                "| `{}` | {} | {} | {} | {} |\n",
                row,
                trace.rational.temporary_rationals,
                trace.rational.reductions,
                trace.rational.gcds,
                trace.rational.peak_operand_bits
            ));
        }

        perf_atlas::benchmark_report::write_snapshot(path, &out)
    }
}

/// Without instrumentation, skip callbacks and reject report requests.
#[cfg(not(feature = "dispatch-trace"))]
mod enabled {
    /// There are no counters to initialize.
    pub fn begin_trace_run() {}

    /// Drop the supplied arguments without invoking the callback or converting the name.
    pub fn trace_cases<T>(_name: impl Into<String>, _cases: &[T], _sample: impl FnMut(&T)) {}

    /// Reject explicit requests when the executable lacks the counters.
    pub fn write_report(_path: &std::path::Path) -> std::io::Result<()> {
        Err(std::io::Error::new(
            std::io::ErrorKind::Unsupported,
            "enable the dispatch-trace feature",
        ))
    }
}

/// Case-sampling alias selecting the enabled recorder or disabled no-op implementation.
pub(crate) use enabled::trace_cases as trace_dispatch_cases;

/// Start a fresh sample set when dispatch tracing is compiled in.
pub(crate) fn begin_dispatch_trace_run() {
    enabled::begin_trace_run();
}

/// Publish the retained rows or return a feature, empty-sample or I/O error.
/// The enabled writer keeps the rows and holds their lock through publication.
pub(crate) fn write_dispatch_trace_report(path: &std::path::Path) -> std::io::Result<()> {
    enabled::write_report(path)
}

/// Exercise the recorder lifecycle without publishing a file.
#[cfg(test)]
mod tests {
    /// A second driver run cannot publish stale rows. Reject silent losses within a run.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn runs_are_independent_and_require_distinct_nonempty_samples() {
        use super::*;
        use hyperlimit::{Point2, PredicatePolicy, orient2};
        trace_dispatch_cases("disabled", &[()], |_| panic!("not started"));
        begin_dispatch_trace_run();
        let record = || {
            enabled::trace_row("line", || {
                let point = Point2::new(0.into(), 1.into());
                let _ = orient2(&point, &point, &point, PredicatePolicy::STRICT);
            })
        };
        record().unwrap();
        assert_eq!(
            record().unwrap_err().kind(),
            std::io::ErrorKind::AlreadyExists
        );
        assert_eq!(
            enabled::trace_row("empty", || {}).unwrap_err().kind(),
            std::io::ErrorKind::InvalidInput
        );
        assert_eq!(
            record().unwrap_err().kind(),
            std::io::ErrorKind::AlreadyExists
        );
        begin_dispatch_trace_run();
        assert_eq!(
            write_dispatch_trace_report(std::path::Path::new(""))
                .unwrap_err()
                .kind(),
            std::io::ErrorKind::InvalidInput
        );
    }

    /// Feature-free builds must skip the sample and reject explicit report publication.
    #[cfg(not(feature = "dispatch-trace"))]
    #[test]
    fn disabled_sampler_cannot_claim_a_report() {
        use super::*;
        begin_dispatch_trace_run();
        trace_dispatch_cases("disabled", &[()], |_| panic!("no counters"));
        assert_eq!(
            write_dispatch_trace_report(std::path::Path::new(""))
                .unwrap_err()
                .kind(),
            std::io::ErrorKind::Unsupported
        );
    }
}
