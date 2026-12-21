# Selected rational SVG range replay

## Contract and reproduced failure

Hypercurve's native SVG graph owns portable source, parameter and endpoint
relations under P12, P15 and P17–P20. The input domain is retained rational
Bezier ranges with portable scalar parameters and exact endpoint definitions.
The existing rational source carrier and point/parameter codecs retain their
validation authority.

On the combined SVG/NURBS revision, the original pair of cubic NURBS
admitted a unique trim-only fillet of radius `1/2`. Each span has weights
`[1, 2, 2, 1]`. The [fixture](../../crates/hypercurve/tests/hypercurve_open_path_compositions.rs)
divides the seed numerator 6 by 3. Exporting either generated rational trim returned a typed
unsupported-carrier error. The authored NURBS path exported successfully.
The original full-fillet witness and its circle-frame blocker are retained in
the local admission evidence.

A separate exact quarter-circle restriction exposed a missing standalone path
codec dispatch for the existing retained Bezier record. Its direct graph
writer already encoded the piece. The standalone public path export failed.
The original regression preserves that source chart and its irrational trim.

## Implementation and acceptance witnesses

Tag 40 retains a native rational source, two portable scalar parameters, both
original endpoint definitions and traversal. Import type-checks backward
references, checks a strictly ascending nonempty range, proves that the source
denominator stays nonzero throughout the range and validates each endpoint's
source/parameter relation. The retained point definitions remain available to
subsequent authored inverse queries.

Owner regressions exercise both traversal directions, forged endpoints,
forward references, descending ranges and interior denominator poles.
Standalone retained Bezier and selected rational paths exercise the ordinary
path encoder. Byte and depth failures are followed by a valid replay.

The maintained NURBS witness exports the authored path and both generated
trims, replays them in a fresh process, then recovers each authored contact
under STRICT and APPROXIMATE_512 with 64 refinements and zero promotions per
query. Independent rational parameter bounds and exact forward point equality
verify incidence. A separate assertion checks deterministic serialization.
Its capability-catalog containment envelope is 900 seconds.
The [archive index](../evidence-archive.tsv) lists the original record
under `2026-11-10-selected-rational-svg-replay`.

The preliminary source-matched external witness completed in 385.20 seconds,
including 355.52 seconds in the fresh child. A read-only backtrace during the
child run identified exact Sturm-sequence rebuilding in parameter admission.
Final owner, downstream, lint and catalog results are recorded separately in
the source-hashed admission receipts.

## Remaining closure and resource work

At that checkpoint, the full generated fillet required native replay for its
retained normal circle frame. The [11 November selected-circle extension](parallel-normal-svg-replay-2026-11-11.md)
now completes the original full-fillet replay witnesses under both requested
policies. That finite extension retains separate source-bound qualification. The earlier independent comparison of two reconstructed candidate center views
exhausted the declared 1,024-refinement limit; the wrong normal side was proved
distinct without refinement. Those observations motivated the checked joint
contact relation in the later extension.

The original round-stroke chain remains open. The exact range addition
provides the demonstrated rational trim replay and subsequent authored inverse
queries. General selected fibers, arbitrary generated circle frames and full
finite-operation closure remain unqualified. Byte and dependency-depth limits
have typed outcomes. Total arithmetic work, coefficient growth, retained
memory and cancellation retain their existing qualification gaps.
