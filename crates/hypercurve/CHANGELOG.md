# Changelog

## [0.4.0] - Unreleased

- Report storage refusal and cancellation while assembling exact
  strokes, offset bands and dilation walks. A split connector now
  reserves both legs. Region offsets append each loop together with
  its filled side and retain source counts on both parallels.

- Keep both fragments’ certainty when joining adjacent pieces of a
  selected semicircle. Strict callers reject a join that depended on
  an approximate decision. Reversing, trimming and offsetting these
  pieces report refused storage or cancellation. A failed round join
  leaves the previous boundary intact.

- Stop chamfers and fillets when a circular chart or replacement span
  cannot be shared. A failed extension leaves both cuts unchanged.
  Selected-circle endpoint checks now respect work limits and replay
  the certainty of the retained interval before accepting a shared cut.

- Preserve stationary circle contacts when a zero offset needs no
  tangent certificate. Report refused coefficient storage for source
  and parallel circle queries, including endpoint extensions.

- Report storage refusal while building source tangent fields and
  comparing tangent directions on analytic parallels. A cancelled
  reversal leaves the shared field available for retry. Denied work
  also stops a query that found a cached constant GCD.

- Classify the original tangent point against the displaced chord.
  A nonzero normal offset could turn an interior crossing into a false
  endpoint contact. Opposite offsets still restore exact incidence.
- Stop weighted tangent comparisons when coefficient storage or work
  is refused. Both shared and independent parameter charts use checked
  coefficient buffers.

- Report refused storage when checking whether a known endpoint accounts
  for every contact between a chord and a conic. A failed proof could
  previously return a successful empty list of remaining contacts.
- Stop collinear chord clipping on cancellation or refused storage while
  splitting retraced spans, ordering visits and collecting overlaps.

- Recheck chord incidence after mapping a selected parallel parameter.
  A shifted point could inherit the original contact even when it lay
  strictly on one side of the chord.
- Report refused storage during analytic point comparisons, including
  similarity transport and circle tests. Check power rows and tensor
  storage before publishing displaced coordinates or tangent lines.

- Stop parallel intersection replay when either rational image,
  root pairing or tangent proof loses work or storage. A failed
  derivative allocation can no longer look like a missing crossing proof.
- Split the cubic offset benchmark at both cusps on each path.
  The [parallel pair check](PERFORMANCE.md#parallel-pair-benchmark-2027-01-02)
  exercises the full source ranges and checks the surviving contact.

- Fit and verify polynomial parallels without a recursive call per
  subdivision. Report refused storage for pending spans and derivative
  rows, including degree elevation.
- Preserve full binary64 observations in the large rational Bézier
  benchmark checksums on both 32-bit and 64-bit targets. See the
  [checksum migration](../../docs/MIGRATIONS.md#large-rational-bezier-benchmark-checksums-2027-01-02).

- Use `point.transform_similarity(&map)?` for exact point images.
  The single fallible method replaces `Similarity2::transform_point`.
  Propagate refused storage through arc and control images, selected
  circle contacts and convex translation obstacles.

- Return the full signed difference of Hershey glyph bearings as
  `i64`. Stop text layout on denied work, including blank text.
- Stop native circle cut export on denied work and preserve resource
  failures during center and tangent replay. Return storage refusal
  when either coordinate of a represented oblique contact cannot be copied.
- Report buffer reservation failures in linear and finite triangulation.
  A blocked finite projection withholds the entire mesh.

- Stop collecting circle overlap cuts and inverse parameters on
  cancellation or storage refusal. A retry can use the same source
  geometry. Filtering selected roots reuses their original buffer.

- Preserve the certainty of selected roots when reusing Bézier
  parameters in overlaps and region operations. Stop on denied work
  before a projection and withhold results on cancellation.
- Report a refused root copy during circle-contact clipping and
  preserve the original isolator for retry.

- Reject proved descending Bézier restrictions even when a cut has
  unresolved unit membership. Allow either bound of an ordered range
  to exclude a parameter.
- Withhold projected roots on work or storage refusal, including
  constant projections and joins of finite and incident ray results.

- Report exterior and descending unit cuts on general rational Bézier
  curves as invalid input. Keep unresolved comparisons retryable.
- Check both parameter visits before merging contacts. One interior cut
  on either operand proves that a native overlap is partial.
- Honor work refusal on identical finite ranges and low-degree root
  candidates. Report refused storage when growing a list of split cuts.

- Use either finite circle chart to prove a miss before an approximate
  inverse. Skip inverse construction for an empty native arc report.
- Report refused span tables and seam visits without publishing a
  partial result. Retain both operands on joint native predicate
  failures and check work before replaying provisional contacts.

- Exclude a line or arc contact when either bounded operand proves
  a miss. Distinguish nested circles and unequal corner supports
  without requiring a decision on every center coordinate.
- Preserve the first operand's signed line offset or retained circular
  conic on exact overlaps. Report refused contact and overlap storage
  before publishing any part of the intersection.

- Preserve the incoming visit at a full circle's seam when a zero
  setback meets a positive chamfer. Reject a proved invalid native
  restriction even if another bound remains undecided.
- Stop retaining a chart product when its first ray has no owned
  interval. Report allocation refusal for chart pairs, their cells
  and finite overlap records. An interrupted query remains retryable.

- Report refused collocation buffers, uniform cache storage and
  solved control points as NURBS interpolation blockers. Reuse the
  basis workspace across rows and the input vector for solved points.

- Reuse small integer differences when evaluating translated
  polynomial splines and NURBS, reversing polynomial knots and
  wrapping periodic parameters. A cancellation during NURBS
  derivative storage now blocks the result before it reaches the caller.
- Reuse small signed integers in point displacements. Report storage
  refusal when retaining a selected point's line parameter, copying a
  denominator for root isolation or assembling roots from both rays.
  A failed reservation leaves the decision open for retry.
- Unclamped polynomial splines now take their endpoints directly
  from native spans. Knot refinement and degree elevation report a
  refused control point without publishing a partial decomposition.

- Report refused coefficient rows and grids when constructing parallel
  contact equations, checking point incidence and testing whether
  zero speed occurs only at the endpoints. Cusp and chord callers
  propagate failures from first-parameter products.

- Path intersections now report refused storage for shared evidence
  and split topology. Retrying preserves source indices and exact cuts.
  Point incidence and zero-distance projection propagate resource
  failures to callers, including the boundary checks for filled area.
  Analytic parallel intersections also preserve refusals when selecting
  a shared component before or after projection.

- Preserve small turns during polyline reconstruction and keep the
  direction of semicircular fits across changes of length unit.
  Zero distance allowance requires ordered collinearity of the
  projected samples. A failed exact comparison stops the fit.

- Report failed storage and interrupted proofs from `CurveRegion2::filled_area`.
  A refused line projection now keeps its original blocker. Retrying a
  repeated boundary preserves the fill rule and any required qualification.

- Preserve reversals on straight Bézier boundaries. Directed contour
  reconstruction declines a fitted segment that would erase retracing.
  Linear profile queries report storage refusal and cancellation while
  preparing the material and hole contours and can be retried.

- Report storage failure or cancellation while converting region
  loops and building bounds for membership and nesting. Retry reuses
  complete evidence and rebuilds any unfinished table.

- Report storage refusal when retaining an offset chord or semicircle.
  Stop a bevel, chamfer or fillet when its tangent or line proof runs
  out of resources. Exact SVG replay checks work before accepting or
  rejecting a rational quadratic circle certificate.
- Report storage refusal when collecting circular parallel contacts,
  offsetting algebraically trimmed circles or comparing mapped
  polynomial points. Preserve both construction policies when
  comparing points under equal similarities. Cancellation blocks
  chart construction and evaluation, including at stored seams.
  A concentric image now builds only the equation its caller needs.
- Report refused storage for shared speed polynomials, norm caches
  and recursive circle equations. Cancellation during target key
  creation leaves the previous equations usable. Signed replay
  stops when a component exhausts work, even if it returns a sign.
  Circle projection reuses the cached norm without copying its row.
- Compare selected chord contacts independently when one equation
  has several roots. Different parameter maps can still give the
  same value. The regression used the internal contact constructor.
- Report refused storage and work limits during monotone contact
  refinement and finite clipping. A later request can retry interval
  preparation. Rational graph clipping checks storage for the upper
  edge equation and passes that row directly to root isolation.
- Keep both visits when a retracing quartic on a circle meets a
  parabola. The conic solver previously panicked when the circle
  equation had no corresponding quadratic parameter frame.
- Report work and storage failures during conic and graph parameter
  mapping, circle validation and endpoint checks. A failed endpoint
  lookup can no longer turn into a successful crossing on retry
  inside the same request.
- Stop rational image selection on denied work, including exact scalar
  shortcuts. Reuse completed chart proofs in scoped requests and keep
  newly computed evidence local. Report refused storage for the unit
  powers and accumulator even in a constant preimage. See the
  [migration notes](../../docs/MIGRATIONS.md#quotient-matrix-proofs-and-scoped-chart-images-2027-01-01).
- Stop point location on refused ray and algebraic predicate storage.
  Preserve storage failures from batched fiber counts and check for
  cancellation before publishing selected contacts.
- Stop algebraic Bézier sign replay when the selected-root proof
  reports a work or storage failure. Preserve its reason even when
  a later isolation could have decided the sign.
- Preserve storage refusals from ordered-field Bézier isolation.
  Pair and selected-fiber sign replay retain work and storage failures
  as uncertainty. Check exhausted work before copying a retained
  rational selection.
- Avoid constructing full rational residuals for short Bézier
  polynomials when bisection needs only a sign. This removes two
  digit allocations in the repeated-root regression at 3/4.
- Keep display rounding out of midpoint and child selection during
  Bézier parameter refinement, including repeated roots. A nonzero
  residual below binary64 range no longer selects a false exact root.
- Suspend display rounding for Bézier polynomial degree, root
  isolation, factor removal, multiplicity and crossing tests. Keep
  the chosen predicate policy and its certainty receipt. Preserve
  open gaps, endpoint ownership and source equations on solver import.
- Reuse quadratic Bernstein control storage in power conversion.
  Report a refused solver coefficient copy before importing the root.
- Preserve refinement uncertainty in the bounded three-parameter
  sign test used by semicircle contacts. A stopped proof cannot
  fall through to a more expensive sign test.
- Preserve chart orientation and open incident-ray membership when
  preview rounds a nonzero value to zero. Preview can read certified
  rational point and derivative images without populating their caches.
- Propagate refusal of homogeneous substitution and conic coefficient
  rows. A denied scope blocks even an identity parameter map.
- Preview equality, sign tests and scalar searches leave shared
  scalar witnesses and search results unchanged. A bracket with
  symbolic bounds no longer prevents rational reconstruction after
  refinement.
- Linear and quadratic projection report refused candidate storage
  before publishing a root or choosing a fallback.
- Algebraic root selection, refinement and chart changes report
  refused shared storage. A failed refinement leaves the last
  committed bracket intact. Refinements share one polynomial.
- Bernstein isolation caches a simple-root proof only when the
  selected bracket's control signs are certified. Qualified signs
  elsewhere still qualify the complete operation.
- Unit Bernstein isolation reports refused control rows, subdivision
  storage, retained polynomial copies and root list growth. A failure
  discards all previously selected roots. Retry on the same polynomial.
- Bézier contact classification checks multiplicity in the source
  equation. A root that is simple in a retained factor can be
  repeated in the source. Refusal of a derivative, divisibility
  or repeated-root proof row now blocks the batch.
- Bézier crossing tests reject a different root in the same bracket.
  Closed-interval isolation reports undecided boundary order and
  stops on refused Sturm partitions, root buffers or coefficient
  copies. A retry starts with the original polynomial.
- Square-free Bézier projections count each bisection used to recover
  a rational parameter against the refinement budget. A refused
  integer or residue row stops the search with `StorageUnavailable`.
  Retrying the same isolated root can still recover its exact value.
- Retained Bézier sign tests report a storage failure if the integer
  coefficient or enclosure rows cannot be reserved. Successive brackets
  in one proof share the coefficient scale and reuse two scratch rows.
- A refused affine restriction, Bernstein control row or sign-test
  column stops the enclosure query with a storage failure. The
  square and cube tests reuse their coefficient columns.
- Budget for each Bernstein sign split in a Bézier fiber proof,
  including unsuccessful interval passes and exact subdivision.
  Denied splits stop the proof before projection.
- A Bézier fiber exclusion proof reports `StorageUnavailable` when
  it cannot reserve the rational Bernstein controls or split buffers.
- Bézier chord speeds, parallel points and semicircle contacts
  propagate a denied signed square-root proof as `BudgetExhausted`.
- Bézier parameter ordering and arithmetic relation checks preserve
  work denial during comparison. Retry the same selectors after
  leaving the exhausted scope.
- Bézier sign queries now stop if a translation or affine proof
  cannot reserve its image or common-root row. Retry with the original
  parameters after restoring storage.
- Split preview lines use their displayed chord without claiming
  the source line's support. Collapsed chords block the split. Tiny
  tolerances retain the distinction between zero and a positive distance.
- Contour sweeps fall back to scanning when strict coordinate
  comparisons cannot establish an order. Unproved chart relations
  and overlap lengths now retain their typed blockers through event,
  marker, split map and fragment admission.
- Use `ContourIntersection::source_segment_index` for the recorded
  index and `ContourSplitMarkers::endpoints` or `ContourSplitMap::endpoints`
  for checked endpoint rows. Borrow entries with `markers()` or
  `parameters()`. Failed marker and parameter insertions
  roll back the complete merge, including pending incidence checks.
- Contour and Boolean sweeps report refused candidate, rank and
  interval tables before visiting pairs. Overlap records and event
  lists now report storage failure without returning a partial set.
  Winding index preparation blocks the batch on refusal. Failure
  to store an individual boundary lookup affects that point.
- Native line and arc queries now report refused bounding boxes during
  trimming, intersection, contact detection and point location. A
  failed contour or region preparation blocks the batch. Failed binary
  index and Boolean query builds leave the cache available for retry.
- Exact bounds now preserve work and storage failures across trimmed
  Béziers, mixed-weight subdivision, normal parallels and circular arcs.
  Boolean and intersection queries propagate a blocked enclosure.
  A geometric decline can still use a certified alternative.
  Failed point insertion leaves both box corners unchanged.
- Region queries now preserve resource failures when selecting a boundary
  sample, rejecting a point by its bounds or assigning an owned hole.
  Loop roles, profile lists and material component tables report refused
  storage. Retrying after a refusal keeps the original boundary order.
- Finite projection preserves work and storage failures while selecting
  display parameters, restricting retained curves and assigning sampled
  rings. Only a geometric decline permits fallback to projected hole
  ownership. That fallback rejects nonfinite area, vertex mean and ray
  calculations. Checked ring measurements and triangulation now report
  refused normalization storage.
- Rational Bézier area and first moments now report a refused affine
  projection instead of returning a missing integral. Certified segmentation
  and finite polyline projection report storage failures while constructing
  the control hull or appending vertices. A retry can reuse the source.
- Selected-fiber sign queries report a refused polynomial row or table.
  `CurveParameter2::affine_point` reports refused controls and weights.
  Homogeneous projection now reports a refused coordinate allocation
  and leaves the affine control cache available for retry.
  NURBS and rational Bézier line reductions preserve resource failures
  instead of treating them as a reason to try a circular fit.
- Use `CurveParameter2::retained_rational_form` to distinguish a missing
  query from a failed copy.
  `CurvePointRationalForm2::into_recipe` moves
  the point and guarded grids into a consumer without copying them.
- Rational comparisons and arithmetic report refused grids. Selected queries
  share their enclosure across reversals. Refusing a recipe, enclosure
  or binary operand owner leaves the inputs available for retry.
- Use `PolynomialCurveBranch2::certify_polynomial_identity` and
  `certify_same_parameterization` to preserve a refused proof.
- Checked rational substitutions, reversed point queries and their affine,
  projective and native SVG consumers report refused coefficient grids.
  Retrying uses the original denominator exclusions.
- Use `PolynomialCurveBranch2::certify_affine_view` and
  `certify_similarity_view` to distinguish resource failures from an
  unavailable chart.
- A rational map with a certified nonzero weight and nonsingular affine
  quotient can prove injectivity even when the Jacobian enclosure is
  inconclusive. Repeated images use the quotient to tighten the next
  input box. Original poles still split constant image preimages.
- Reconstruct graph endpoints on whole vertical components from the
  incident root of the residual equation. A mapped graph can now recover
  its source at such a crossing.
- Polynomial graph import, section queries, derivatives and map extension
  report `StorageUnavailable` for refused checked rows. A failed tangent
  proof stops the query before it can misclassify a constant image.
- Selected parameter replay propagates storage refusals from cofactor
  lifts and trivariate elimination. A refused lift leaves the cache
  available for a fresh attempt.
- Polynomial curve intersections and selected parameter projections
  preserve `StorageUnavailable` when the solver cannot reserve a
  symbolic determinant table or coefficient row.
- Parameter sign replay and sampled parallel component checks
  propagate refused modular proof storage before attempting a
  different proof or moving to a new sample.
- Selected fiber images propagate failures in checked ratio, factor
  sign and root storage. Retry with the original selection after
  restoring resources. A declined divisibility proof still permits
  the general sign test.
- Selected fiber pair correlation propagates a refused subresultant
  matrix as `UncertaintyReason::StorageUnavailable`. Retry with the
  original source and image selections.
- Selected dense root projection and quadratic guides propagate refused
  normalization, guide and isolation rows. Subrange filtering reuses the
  isolated roots and preserves exhausted work.
- Selected dense projections report unavailable input and modular
  reduction rows before elimination. A retry can reuse the same
  tensor and root selections.
- Selected degree, identity and candidate-box proofs preserve refused
  coefficient, derivative and face rows. Axis contacts and retained
  line systems distinguish unavailable bivariate grids from unsupported
  field constructions.
- Selected projections stop on refused independent-axis storage
  before a norm can introduce extra multiplicity. A refused frame tensor
  stops the batch before field admission.
- Dense selected projections and fiber queries preserve reported
  storage failures before attempting alternative proofs.
- Represented circle intersections report refused shared frame
  tensors, constant tensors and contact lists as storage failures.
- Semicircle frame matching, translation and chord coordinate order
  now propagate work and storage refusals from selected-root proofs
  before trying another support, axis or solver. A refusal on either
  radial coordinate takes precedence over an unresolved predicate.
- Chord, parallel and semicircle calculations preserve work and
  storage failures when identifying shared algebraic coordinates.
  Projective import stops on a refused basis proof before trying
  another representation.
- Semicircle intersections and chord ordering preserve work and
  storage failures from strict signs of selected roots. A refused
  sign stops contact selection or ordering before a fallback can
  report a result.

- Semicircle parameter recovery from selected dot and cross products
  preserves resource failures from strict sign queries. A stopped
  quarter-turn proof on unit radials blocks the general product
  fallback. Both queries can retry with the original selections.

- `Contour2::try_clone` reports `StorageUnavailable` if the segment
  array cannot be reserved. Successful copies retain the original
  source identity, junction evidence and shared integral caches.

- Simple-loop orientation stops on a resource failure while choosing
  a witness or proving either side. Winding queries report refused
  loop and fragment storage. Callers can retry on the original geometry.

- Path intersections keep candidates with undecided bounds and
  propagate resource refusals from either bound. Even an empty
  report checks for denied work. Refused storage for grouping
  cuts or listing split records now blocks arrangement.

- Mapped polynomial points stop substituting older maps once both
  query polynomials are constant and their grids are normalized.
  Each original denominator still needs a sign check. Bounding a
  mapped fiber reports `StorageUnavailable` if the traversal list
  cannot grow and preserves work refusals during box evaluation.

- Exact SVG export reports `StorageUnavailable` if the tables for
  selected circle frames, mapped cuts or polynomial sources cannot
  grow. Sharing a chart no longer copies the branch's rational maps.

- Exact SVG point traversal, polynomial row storage and point replay
  tables now report `StorageUnavailable` on allocation refusal. The
  reader checks the minimum byte cost of a selected coefficient list
  before following its first point reference.

- Verified path offsets accept point-ordered chords with two stored
  coordinate pairs. Each exact line keeps its original directed chord
  in the receipt through native replay.

- Native parallel replay now accepts homogeneous rational Bézier
  circle records and verifies their center and squared radius. The
  exact SVG codec reports refused graph storage separately from
  configured byte and depth limits.
- Computing an offset no longer changes how a line compares with
  a freshly decoded copy. Trims still retain their defining chords.

- Verified path offsets now stop when verification runs out of work,
  a span or receipt cannot be stored in the output vector, or a leaf
  count overflows. Endpoint comparisons preserve the reason for an
  inconclusive result. A proved gap still needs a separate join.

- Repeated offsets now report unavailable storage for cusp events,
  regular parameter ranges, spans and fragments. A denied endpoint
  promotion stops the offset or fillet. A bounded projection that
  simply cannot represent the endpoint still permits a selected curve.

- Regular Bézier offsets and strokes now stop when the exact rational
  offset construction runs out of work or storage. Analytic parallels
  remain available when the Pythagorean hodograph test declines.
  Open paths and closed boundaries also report refused span storage.

- At a stationary Bézier parameter, offset and stroke construction now
  report refused work or storage during the branch join. A smooth join
  keeps its split fragments together. Opposite tangents still separate
  the spans even when a zero offset leaves the endpoints equal.

- Tangent comparisons can now determine the direction of a circle at a
  selected algebraic endpoint when a retained contact proves the point.
  Refused storage during the match reaches the caller through both
  parallelism and direction checks.

- Rational quadratic point queries now preserve uncertainty when a
  constant coordinate cannot be proved equal or unequal. A second
  coordinate can still exclude the point. Direct root, parameter,
  extremum and crossing lists report refused storage before publication.

- Polynomial ray intersections now preserve storage refusals through
  coefficient conversion, root ordering and contact collection. Point
  queries stop before retrying another direction or publishing a batch.
  Rational spans keep the same diagnostic on a restricted chart.

- Tangency proofs retained on a circle or transferred by concentric
  scaling now report refused work and storage before intersection or
  Boolean discovery can discard a witness. Intersection failures during
  span pair discovery identify both supports in operand order.

- Rational quadratic weight classification and supporting-line contact
  tests now stop on denied work, including direct decisions from exact
  weights or collinear controls.

- Intersections between analytic parallels and rational circle arcs
  preserve denied work and storage through circle recognition, root
  selection and inverse parameter mapping. Boolean discovery reports
  both families on these pair failures. Retry with fresh resources
  before consuming contacts.

- Point and derivative queries on authored restrictions preserve parameter
  cancellation through the range checks and stored endpoint lookups.
  Failed derivative range checks now identify evaluation as the operation.

- Polynomial B-spline and NURBS point and derivative queries preserve
  scalar parameter cancellation through seam comparison, span selection
  and periodic wrapping. Clear the signal before retrying.

- A rational span constant at a point of a selected polynomial graph
  can now return its entire parameter range paired with one graph
  visit. The original denominator must stay nonzero on that range.

- Parallel intersections now retain isolated crossings alongside a
  shared rational arc. Rebuilding the arc independently or reversing
  its traversal preserves the distinct parameter pairs at a node.

- Circle and parallel intersections now stop when rational replay
  runs out of work or storage. A failed check for a constant curve
  also preserves that refusal during component discovery.

- Region boundary intersection and splitting now return an error when a
  carrier pair reports a work or storage refusal, even if the same pair
  first reported an undecided geometric predicate.

- SVG import now requires one complete `<svg>` root and matching tags.
  Self-closing groups and SVG elements validate the same attributes as
  paired tags. Use `<svg/>` for an empty drawing.

- `RationalBezier2::axis_monotone_parameters` returns exact cuts for
  splitting a rational span into pieces monotone in one coordinate.
  Algebraic cuts keep their root selections.
- A displaced chord close to tangency can meet a selected circle
  twice. The solver now checks the contact count against the exact
  discriminant and isolates all roots if the numeric guide misses one.
- Circle overlaps retain their finite parameter boundaries when both
  terms of the incidence equation vanish. Selected-fiber clipping now
  carries earlier approximation decisions through exact comparisons.

- Round region offsets can now join a circular parallel that has shrunk
  to its center to a neighboring span at a certified outer turn. This
  lets a subsequent dilation consume an eroded reflex corner. A primitive
  arc offset still needs a nondegenerate arc result.

- Trim-only chord-setback chamfers now accept selected polynomial branches
  whose retained rational maps are certified similarities. Setbacks are
  measured in world coordinates and the trimmed branch keeps its original
  denominator guards.

- Standard SVG circular arcs now import and export the specified sweep.
  Earlier versions reversed the traversal and could choose the other circle
  center for the same endpoints. The correction applies to ordinary SVG path
  commands. Native path records carry their own explicit center and direction.

- Closing a standard SVG subpath now keeps its move point for subsequent
  drawing commands. Export preserves tiny finite display coordinates and
  rejects viewport extents that overflow binary64. Import reports an
  unsupported rounded rectangle when a positive corner radius underflows.

- Three-carrier straight-skeleton queries recover isolated contacts when parallel
  spatial constraints fix the event time. This includes opposed lines meeting
  a transverse line and circles with collinear centers. Both points of a
  simultaneous secant intersection reach the existing branch and lifetime checks.

- `Contour2::straight_skeleton` now completes on the reported radical
  triangles, quadrilateral and pentagon, and on the convex and concave
  footprints in the [regression corpus](tests/straight_skeleton_radicals.rs).
  The original failures returned `UncertainWavefrontRelation` before the first
  event.
  - Each edge event is now solved along the collapsing edge's own direction.
    Both moving vertices lie on that edge's moving line, so their difference
    vanishes exactly when its component along the line does.
  - Each run of adjacent edges collapsing at the same time becomes one node,
    and new wavefront vertices inherit the node of the edge that collapsed
    between them.
  - Before, both relations were proved by testing exact zeros, or coordinate
    equality, across unrelated radicals, which exact arithmetic cannot always
    decide. The concave split fixtures now produce trees with one graph
    node for each collapsed run.
  - The final ridges of a fully simultaneous collapse are split at the final
    nodes inside them. Before, an axis-aligned T of uniform width got a ridge
    straight through its multi-way vertex event, which closed a cycle.
  - Remaining work is planned in `STRAIGHT_SKELETON_PLAN.md`.

- **Breaking:** the re-exported `BudgetExceeded` receipt has private fields
  and exact `u64` accessors. See Hypersolve's changelog and
  [the migration note](../../docs/MIGRATIONS.md).

- Add optional prepared rational Bézier coordinate and tangent ranges through
  the shared dyadic expression evaluator. Retain native source, local domain,
  derivative association and full-domain regularity evidence across repeated
  queries, with typed domain/resource failures and explicit accounting limits.

- Retain exact SVG transform tokens and affine composition, including nested
  groups, authored rotation centers and symbolic rotation/skew trigonometry.
  Matrix coefficients and underflow-small translations no longer enter through
  binary64. Undefined skew poles retain typed scalar failures. Existing SVG
  geometry and native replay own the resulting paths and regions.

- Preserve the exact decimal values of standard SVG path-data coordinates,
  Bézier controls and circular radii. Relative commands, scientific notation,
  compact arc flags and distinct coordinates retain their authored values
  through filled-region operations and checked native replay. Malformed numeric
  unit suffixes retain their syntax errors. Numeric SVG
  primitive attributes and style dimensions remain separate work.

- Complete finite point preimages on checked selected polynomial graph branches
  despite unselected common supports. Preserve original source equations, map
  guards, algebraic endpoints and selected query fields through trimming,
  reversal, affine maps and cold native replay. Existing ordinary sections and
  constant-image proofs run first; continuous selected overlaps remain typed
  blockers. See the [admission](../../docs/research/implicit-shared-sections-2026-11-08.md)
  for the exact corpus, adverse resource costs and remaining closure gaps.

- Retain punctured constant-image point preimages on selected polynomial
  branches when exact guard factoring and isolation complete. Keep original
  pole exclusions, selected points and source charts through restriction,
  reversal, component evaluation and cold native SVG replay. Independent
  irrational constant queries do not require scalar coordinates. General
  shared-component incidence and algebraic guard coefficients remain open.

- Retain per-output parallel fidelity through extraction, exact edits and checked
  native SVG replay. Distinguish exact images and same-parameter error bounds;
  preserve source selections and qualification. Native graph tags and annotated
  path/string handling change intentionally; `SvgOptions` gains an independent
  replay verification-depth limit. See the [R24 qualification](PERFORMANCE.md#r24-per-output-parallel-fidelity-2026-11-04)
  for supported compositions, measured costs and remaining consumer gaps.

- Intersect native polynomial branches in distinct charts with proved rational
  relative similarities. Preserve both source parameters, selected joint
  fields and nonlinear overlap correspondences through restriction, splitting,
  reversal and native replay. Rational image maps and general algebraic
  relative transforms remain open. See the [R07 qualification](PERFORMANCE.md#r07-polynomial-pairs-in-distinct-charts-2026-11-04).

- Admit rational vertical polynomial components in selected exchanged charts.
  Preserve full equations, factor powers and exact selected points through
  restrictions, similarities, line sections, named filled operations and
  native SVG/BRep replay. `graph_branch` checks source-chart references;
  `certifies_polynomial_identity` supplies a sufficient whole-image proof.
  General algebraic coefficient/bound admission remains open. See the [R06 qualification](PERFORMANCE.md#r06-native-vertical-charts-2026-11-04).

- Replay retained Bezier ranges through exact SVG graph metadata. An arc cut
  at an algebraic parameter, as a chamfer on an ellipse leaves it, now writes
  graph definition tag 32 with its native source and exact boundaries; import
  rebuilds the piece in the source chart with the exact splitter. Older readers
  reject documents containing the new tag.

- Keep circle certificates through exact SVG graph replay. A rational
  quadratic that retains its circle now writes graph definition tag 31 with
  the center and radius squared; import checks the circle identity exactly
  before attaching it. Replayed round joins again support further offsets
  that depend on their circles. Older readers reject documents containing
  the new tag.

- Fix dilation of regions with holes. A hole dilated to or past its
  half-width, a channel that should close between surviving parts of a hole,
  or a convex hole edge that vanishes first stayed open because the crossed
  parallels kept the hole's winding. Such regions now use the exact boundary
  bands, as contraction does. Circular and strictly convex polygonal holes
  certified to survive keep the boundary walk.

- Add `evaluate_with_cancellable_budget` and re-export `CancellationToken`.
  A cancelled evaluation reports `WorkKind::Cancellation`, publishes no
  partial result, and leaves no cached blocker that prevents a retry.
- `PolynomialCurveBranch2::affine_view` is public. Two polynomial branches
  with equal exact affine views intersect in their shared source chart
  (pulling points back through the inverse affine map and flipping tangent
  signs for reflections), point location inverts exact affine views, and
  injective-image certification accepts injective affine views.

- Polynomial branches whose retained rational maps are all certified exact
  nonsingular affine maps (not only similarities) are no longer collapsed in
  subdivision, intersect native lines through the inverse affine view (with
  tangent signs flipped by reflecting views), and supply generated-chord
  supports. Original maps stay authoritative; nonlinear rational images keep
  their typed `Unsupported` frontier.

- Intersect, locate points on and certify injectivity of polynomial branches
  whose retained rational maps are all certified exact similarities, through
  the public `PolynomialCurveBranch2::similarity_view`. Chord sections and
  shared-chart pair intersections use the composed affine view; returned
  points still evaluate the authoritative maps.

- Trim polynomial branches whose retained rational maps are all certified
  exact similarities inside regions. Such images are decidedly not points and
  their line-chord forms use the maps' composed affine view; the original maps
  and denominators remain authoritative.

- Preserve typed exact failures from SVG region arrangement and region union
  through the public importer and its adapters.

- Share polynomial-point map ancestry across retained prefixes, with iterative
  comparison and cleanup and unchanged native definitions.

- Reuse successful rational-image signs within one query, retaining original
  pole and policy checks without repeated numerator/denominator traversal.

- Keep selected-query denominators unchanged under affine parameter charts,
  including the original pole guard for constant images.

- Retry region probes at unresolved or stationary contacts. Such events no longer
  disappear from winding classification or regularization exterior-face proofs.

- Enclose zero chord displacements from the original endpoint or explicit
  origin plus translation. Tiny nonzero directions no longer require a
  normalized speed for zero-distance bounds or exact native SVG replay.

- Consume checked repeated polynomial supports in derivatives, incidence,
  regions, chord setbacks and projection. Original definitions and per-branch
  defining exponents survive restrictions, reversal, images and native replay.
  Defining exponents do not substitute for winding or local contact order.

- Admit the solver-certified empty zero sets of first-coordinate-only rational
  polynomials as native curve sets. Source equations and domains survive
  reconstruction, with no spurious curve or isolated-point component.

- Consume generated chord displacements over selected polynomial endpoints in
  exact point queries. Retain one positive speed relation and the original
  procedural source through reversal, zero distance and native replay. The
  original two-step polynomial chamfer now completes within its 180 s fixture.

- Native SVG replay retains an uncut original native line and its provenance
  after the shared arrangement checks its full source range. Ordinary region
  construction keeps its existing retained carriers and STEP export coverage.
- Polynomial bounds retain certified source abscissa trims before transporting
  maps. Disjoint selected supports can therefore bypass unsupported general
  image-pair incidence without changing their source or using display chords.
- Project admitted polynomial graph branches through certified whole-arc
  enclosures, including selected trims, singular endpoints, reversal, retained
  rational maps and similarities. The exact source remains authoritative;
  finite coordinates must satisfy the requested error without inflating it
  to machine spacing. Polynomial subdivision depth and attempted-box limits
  are explicit, and exhausted attempts permit a larger-budget retry.
- Native SVG graph tags 29 and 30 retain shared polynomial sources and selected
  branches. Replay rebuilds topology from equations and domains before checking
  branch ordinals, exact trims, maps and transforms. `SvgError::PolynomialTopology`
  preserves the solver's typed reconstruction failure. Older readers reject the
  new tags; existing native and generated encodings remain readable.

- Reuse exact finite abscissa ranges, complete source-side separation proofs and
  checked slab event incidence when intersecting retained polynomial branches
  and generated chords. Endpoint contacts keep their tangent evidence;
  independently reconstructed equal topology does not require pointer identity.
  The named Boolean-generated elliptic-corner chamfer now completes through
  reversed boundary reconstruction and a further Boolean, retaining exact
  setback equations and original supports. Polynomial region classification
  tries available exact axis probes before general selected chords, preserving
  completion of the existing algebraic-similarity Boolean witness. Probes with
  unresolved crossing behavior at nontransverse contacts try another direction
  instead of treating a missing tangent certificate as an absent crossing.

- Construct exact trim-only polynomial chamfer cuts from selected circle
  sections, retaining the original corner fields, branch endpoints and generated
  chord parameters. Known selected points can be reused by branch evaluation
  after equation, branch-rank, fiber-census and source-chart validation.
- Intersect admitted polynomial branches with generated selected-endpoint
  chords, including similarities, reversed traversal, finite contacts and
  common-component overlaps. Singular tangent signs remain explicit. The named
  witnesses do not establish general polynomial offsets, fillets, whole-path
  SVG replay or unrestricted repeated corner edits.

- Retain singleton polynomial roots whose coefficients are exact point queries,
  including independent selected fields, repeated factors and algebraic data.
  The generated point keeps every coefficient source and original denominator
  through further evaluation, rational derivatives and native replay.
- SVG point graphs and HyperBRep selected-parameter graphs preserve these
  coefficient dependencies. Replay validates selectors, references and guards;
  repeated coefficient constructions share archive records.

- Polynomial graph evaluation consumes source-bound rational queries over
  retained selected fields. Dependent fibers preserve their original equation,
  parameter recipe and selector through further queries and native replay;
  branch evaluation honors the configured subdivision-depth limit.

- Normalize signed homogeneous point weights before shared orientation and
  coordinate predicates. Supporting-line intersections transport their tangent
  certificate through retained-support reversals, and cardinal displacements
  preserve the sign of the imported endpoint representation.

- Rational query division retains the original divisor denominator as a pole
  guard in scalar recipes and native replay, including after cancellation.

- Rational spans evaluate exact derivatives at source-bound query parameters.
  Derivative images retain their joint source, selected roots and original
  denominator guards. Nonunit spline charts apply the scale at every order;
  source restrictions preserve that chart through reversal and native replay.

- Independent rational queries over admitted polynomial-fiber and native point
  fields compose in shared selected fields while retaining their original
  sources, selectors and denominator guards. Their scalar parameters feed
  affine charts, rational-curve evaluation, restrictions and subdivision.
- Retained-point orientation and circle residuals reuse native shared radical
  fields before constructing general query pairs, preserving existing fillet
  and subsequent Boolean completion. Query-pair alignment reuses its common
  field before an optional semantic point-equality check, preserving exact
  selected-quintic Boolean composition.
  Scalar, finite and batched chord predicates reuse certified cardinal-support
  evidence before joining selected fields, preserving generated-line overlap,
  restriction and reversal.
- `CurvePointRationalForm2::parameter` retains a replayable query scalar.
  `CurveParameter2::retained_rational_form` exposes its source recipe. HyperBRep
  native archives preserve these parameters and joint query points, including
  original guards and metadata admission before scalar decoding.
- Native SVG graphs retain query-pair points and source-bound query parameters.
  Replay validates all source references and original guards, including unused
  records; definition-depth limits include these dependencies. Finite display
  projection consumes certified query enclosures without replacing exact data.

- Geometric region queries validate inherited normalization policy before empty
  and cached shortcuts. Native similarity lowering retains that policy on its
  result; authorized approximate queries expose their consumed certainty.

- Export and replay exact empty SVG documents through the native zero-root
  graph, using a unit display viewport. Empty topology retains consumed policy
  through Boolean identities, affine transforms and finite projection; strict
  consumers continue to reject inherited approximate topology.

- Add independent selected-fiber predicate tests for source identity, repeated
  roots, degree drops, tiny nonzero residues, nonrational coefficients and
  certainty-preserving bounded retries.

- Clarify that `BezierLineImageFitRelation::NotLine` includes collapsed images
  and does not certify nonlinearity. Independent circle, point, retracing,
  singular-chart and policy-receipt tests preserve the existing fit behavior.

- Retained formula roots compare locally with polynomial roots over independently
  rebuilt equivalent selected-source fields and radical towers. Exact nearby
  roots can be ordered without global projection; unsupported field combinations
  retain the existing typed fallback.

- Exact box containment admits nonmonotone rational Bézier/NURBS spans and
  selected rational trims within their unit source charts. It proves the
  denominator on the active range and compares stationary selected points
  without forcing Cartesian reconstruction. Conservative `bounds()` is unchanged.

- Finite sampling refines retained Bézier parameter intervals in source
  coordinates before selecting their midpoints, avoiding displacement from
  coarse root isolators. Sampling remains an explicit fidelity boundary.

- Affine transforms of terminal-qualified loops retain their boundary evidence
  without requiring a strictly closed native contour accelerator. Translation,
  reflection and nonsingular scaling preserve the consumed-policy receipt.

- `CurveRegionProfile2::sample_to_linear_contours` retains native line members,
  shared native endpoints and classified hole ownership while sampling curved
  interiors. It is an explicit sampled modeling boundary; finite export APIs
  continue to project every coordinate to `f64`.

### Breaking

- `CurvePointDefinition2` gains `SelectedPolynomialRoot`; exhaustive matches
  must handle the new variant. SVG point tag 28 and the corresponding HyperBRep
  planar record require a reader with selected-coefficient root support.

- `CurvePointDefinition2::PolynomialFiber::parameter` is now `CurveParameter2`.
  Convert existing `BezierParameter2` values with `.into()`; borrow their native
  view with `as_bezier_parameter()` when required. SVG fiber records and HyperBRep
  planar archives accept retained query-parameter references in that field.

- Independent selected-fiber rational queries now compose through distinct
  retained generators. Callers that handled `Blocked(Unsupported)` for two
  different selectors can receive an exact result. The opposite-root fixture
  retains its original geometry and now requires the exact negative product,
  separate source selections, policy certainty and replayed equations.

- Update exhaustive matches for `CurvePointDefinition2::RationalQueryPair`
  and `CurveError::Blocked { reason }`. The blocker can arise during
  exact construction, event admission or finite projection. SVG projection
  preserves the reason in an `Exact` evaluation blocker.
  Older native readers reject the new query record tags; existing records
  retain their encoding.
- `CurveError` gains `IncompatiblePredicatePolicy`; exhaustive matches must
  handle it. Retained chord and selected-fiber replay validators use this cause
  instead of a generic topology string. Principal operations report it as
  `ExactCurveError::Blocked(Predicate)`, preserving operation/family context.
- Policy-taking operations, such as `Contour2::{winding_number,
  classify_point, intersect_contour}`, `LineSeg2::classify_point`,
  `Aabb2::from_*` and the Bézier flattening, length and moment methods, no
  longer take a `&CurvePolicy` argument and evaluate under the strict
  predicate policy. Most of their decision results changed from
  `Classification<T>` to `ExactCurveResult<T>`, which reports an undecided
  predicate as `ExactCurveError::Blocked`. `CurvePolicy`, `NumericMode` and
  `Tolerance` are removed. Use `provisional` or `evaluate_under` to select a
  predicate policy, and `CurvePreviewOptions` for display tolerances.
- `Region2`, `RegionView2`, `BezierRegion2`, `BezierRetainedRegion2` and
  their boundary-loop types are replaced by `CurveRegion2`, the single
  filled-region type for every curve family. `Region2::from_material_contours`
  becomes the fallible `CurveRegion2::try_from_native_material_contours`.
  `Region2::boolean_region(other, op, fill_rule, policy)` becomes
  `CurveRegion2::boolean_region(other, op)`, with the fill rule chosen at
  construction. The staged Boolean pipeline types (`RegionIntersectionSet`,
  `RegionFragmentSet`, `BooleanFragmentClassification`,
  `BooleanFragmentSelection`, `BooleanBoundaryLoopSet` and related) are no
  longer public.
- `PolynomialBSplineCurve2` is replaced by `PolynomialSplineCurve2`, and
  `RationalQuadraticBSplineCurve2` and `RationalBSplineCurve2` by
  `NurbsCurve2`. Bézier span extraction moves to
  `Curve2::native_bezier_fragments`.
- The staged Bézier offset API (`offset_preflight`, `offset_left_staged`,
  `offset_right_staged`, `BezierOffsetCandidate2`, `BezierOffsetPreflight2`,
  `BezierOffsetRisk`) and the curve-string and contour offset methods
  (`CurveString2::offset_outline*`, `offset_left_with_line_joins`,
  `offset_left_checked`) are replaced by `parallel_left` and `parallel_right`
  on the Bézier types, `CurveRegion2::offset` and `CurveRegion2::stroke_path`.
- `Classification` and `UncertaintyReason` are now re-exports of
  `hypersolve::classification`, and `UncertaintyReason` has a new
  `BudgetExhausted` variant. The `ZeroStatus` alias is removed; use
  `ZeroKnowledge`.
- Exhaustive public types changed. `CurveError` has new variants, including
  NURBS interpolation, arc sweep, curve path, offset and corner option, and
  periodic spline errors. `ContourPointIntersection`,
  `ContourOverlapIntersection`, `ContourUncertainIntersection` and
  `CurveStringIntersection` gained `a_segment_kind` and `b_segment_kind`;
  `CurveStringIntersection` and `ContourFragment` gained source segment
  endpoints; `LineArcIntersectionPoint` gained `arc_param` and
  `ArcArcIntersectionPoint` gained `a_param` and `b_param`.
- `Point2::{new, x, y}`, the `Aabb2` extent accessors, several `CircularArc2`
  and `Segment2` accessors, and `LineSeg2::new_unchecked` and
  `Contour2::new_unchecked` are no longer `const fn`.
  `BezierArcLengthParameterRegion2::parameter_span` now returns the exact
  `(start, end)` pair instead of a `BezierMonotoneSpan`.

### Added

- `Curve2`, an exact curve type covering lines, arcs, polynomial and rational
  Bézier curves, B-splines, NURBS and generated curves such as analytic
  parallels. It supports evaluation, derivatives, splitting, subcurves,
  reversal, similarity transforms, bounds, point location, curve/curve
  intersection (`intersect_curve`, `intersection_topology`) and trimming
  against a region. `CurvePath2` represents connected paths, and
  `CurvePoint2` and `CurveParameter2` keep exact algebraic points and
  parameters without rounding.
- Graph branches of a `PolynomialCurveSet2` intersect authored lines with
  rational endpoints through `Curve2::intersect_curve` and
  `Curve2::intersection_topology`, in either operand order and after
  restriction or reversal. Every crossing and tangency is reported, with its
  exact tangent cross sign where certified. The line parameter retains the
  branch's correlated fiber point, and both operands split in their own
  parameter charts. Subsequent extensions in this release cover selected
  component lines, graph pairs in distinct charts and reconstruction of
  regions with polynomial boundaries. See the [pair qualification](PERFORMANCE.md#r07-polynomial-pairs-in-distinct-charts-2026-11-04)
  and [vertical-chart qualification](PERFORMANCE.md#r06-native-vertical-charts-2026-11-04)
  for their admitted domains.
- `Curve2::box_containment` and `CurvePath2::box_containment` decide whether
  a curve lies in a closed axis-aligned box. They return
  `CurveBoxContainment2::Contained`, or `Escapes` with a `CurveBoxEscape2`
  naming the curve, axis, `BoxBoundary2` and an exact curve point outside the
  box. `bounds()` is a conservative enclosure, the control hull for
  polynomial Bézier spans, and remains the fast path; sides it does not settle
  are decided from exact coordinate extrema. The cubic with controls
  `(8, 0), (9, 3), (11, 3), (12, 0)` has hull height 3 and curve height 9/4,
  so the box `y <= 5/2` contains it however the curve is split, and `y <= 2`
  is left at `(10, 9/4)`. Curves without exact extremum candidates report a
  typed blocker when the enclosure is not enough.
- `PolynomialSplineCurve2` and `NurbsCurve2` support periodic construction,
  knot insertion, splitting and subcurves; `NurbsCurve2` also supports knot
  removal and degree elevation. `NurbsCurve2::interpolate_global`,
  `interpolate_uniform`, `interpolate_chord_length`, `interpolate_centripetal`
  and `interpolate_with_parameters_and_knots` provide exact global
  interpolation. `RationalBezier2` is a rational Bézier curve of any positive
  degree stored as homogeneous controls (`HomogeneousControl2`), including
  zero-weight controls.
- `CurveRegion2` construction from closed boundary paths under an explicit
  `FillRule` (`try_from_boundary_paths`), from native contours or from
  unordered segments, with point classification (also batched), signed and
  filled area, and similarity and affine transforms.
- Regularized region Booleans: `CurveRegion2::boolean_region` with
  `BooleanOp::{Union, Intersection, Difference, Xor}`, `boolean_regions`
  for all four results from one evaluation, and `intersect_region` for the
  contacts and overlaps between region boundaries.
- Region offsets and strokes: `CurveRegion2::offset` with
  `OffsetCornerStyle2`, `CurveRegion2::stroke_path` with `OffsetCap`, and
  exact Bézier parallel curves (`BezierParallel2`) with certified
  approximations (`approximate_parallel_blend2d_certified`).
- Corner and path editing: `CurvePath2::fillet_vertex` (exact radius with
  optional center or contact constraints) and
  `CurvePath2::chamfer_vertex_by_setbacks` return finite sets of exact
  solutions (`CurveCornerSolutions2`), and `CurveString2` gains
  `link_connected_endpoints`, `connect_endpoints_with_line`,
  `merge_adjacent_collinear_lines`, `remove_adjacent_reversed_duplicates`,
  `trim_between_parameters` and `trim_between_points`.
- `Contour2::straight_skeleton` and `CurvePath2::straight_skeleton` for exact
  straight skeletons of supported line/arc boundaries, and
  `translation_obstacle_convex` for the translational configuration-space
  obstacle of supported convex contours. Unsupported cases return typed
  blockers.
- `evaluate_with_budget` with `WorkBudget`, `BudgetOutcome` and
  `BudgetExceeded` limits instrumented refinement and promotion work and
  reports exhaustion as a typed error. It does not bound wall-clock time or
  memory.
- Optional `svg` and `hershey` features. `svg` adds SVG import and export
  (`import_svg_document`, `export_svg_document`, `parse_svg_path_data`,
  `SvgGeometry2`) using native line, arc and Bézier path commands where
  possible, with a `data-hypercurve-path` attribute that preserves exact
  values for round-trips. `hershey` adds compiled Hershey single-stroke
  fonts rendered to `CurveString2` text by `hershey::strings`.
- `marching_squares` builds the filled `CurveRegion2` of a marching-squares
  polygonal approximation of a sampled scalar grid, and
  `triangulate_linear_contours` (`triangulation` feature) triangulates
  line-only region profiles through Hypertri while keeping exact vertices.

### Changed

- Depends on hyperreal 0.14, hyperlimit 0.5 and hypersolve 0.4. Re-exported
  types such as `Real` and `PredicatePolicy` come from those releases.
- License is now `MIT OR Apache-2.0` (was `Apache-2.0`).
- Declares a minimum supported Rust version (MSRV) of 1.95.0; 0.3.0 declared
  none.
- Development moved to the
  [csgrs repository](https://github.com/timschmidt/csgrs), which the
  `repository` field now names.
- Region Booleans and regularization prepare a Bézier carrier's curve for
  the pair kernels only when a carrier pair that survives the broad phase,
  or the carrier's own self-intersection query, reads it. A Boolean of a
  large region with a small one no longer prepares every carrier of the
  large region. On the Easyduino boards this removes 99% of those
  preparations, 0.7–2.7% of all allocations and up to 5.6% of the peak of
  live bytes, and 6% of the instructions of nano's CAM round-trip audit;
  results are unchanged.

### Fixed

- Two retained local polynomial roots whose isolating brackets still
  overlap after refinement are now ordered by one sign of either defining
  polynomial at the other root, in their own coefficient fields. Equal roots
  no longer go through 512 bisection steps and a global algebraic projection
  of both, and two distinct roots 2^-603 apart, which that route left
  undecided, are now ordered. A local root also keeps the native algebraic
  roots it has been proved equal to. Rebuilding the bevel stroke of a
  chamfered quadratic path from its exported boundary now completes in
  about a minute; it did not finish within forty minutes. With faster
  remainders in Hypersolve it now takes about 15 s.
- Filleting a vertex that an earlier fillet left as a tangent junction now
  completes, in three to five minutes; it did not finish within forty. Signs of
  wide polynomials at a selected parameter, once certified nonzero, are
  refined with interval Horner and Bernstein enclosures over integer common
  denominators instead of normalized rationals. Every enclosure decides as
  before.
- Region construction and Booleans no longer fail with a `RealSign` blocker
  when two contacts lie on one circle and one supporting line but carry
  independent square roots. The line meets the circle in at most two points,
  and the side of the circle center's projection on the line decides whether
  the contacts are the same one. The Easyduino STM32F103 copper aggregate,
  where a route edge and a zero-clearance zone's fragment of that edge cross
  a pad's corner arc at one point, now completes.

### Removed

- Prepared query views (`PreparedLineSeg2`, `PreparedCircularArc2`,
  `PreparedSegment2`, `PreparedCurveStringView2`, `PreparedContourView2`,
  `PreparedRegionView2`) and the `prepare_topology_queries` methods.
- The public Bézier topology, tangent-order, split, arrangement and
  retained-overlap API: `relation_to_*`, `graph_order_*`, `monotone_spans`,
  `cusp_classification`, `inflection_classification`, the
  `compare_algebraic_*` functions, and the `BezierArrangement*`,
  `BezierSplitFragment2`, `BezierRetainedOverlap*` and algebraic-image
  carrier types. Curve/curve and line/curve contacts are available through
  `Curve2::intersect_curve`.
- Retained planar face and p-curve types (`RetainedPlanarFace2`,
  `RetainedPlanarPcurve2` and related), `CurveError::InvalidPlanarFace`, and
  the import provenance records (`RetainedImportRecord2`,
  `FiniteCurveStringImport2`, `FiniteContourImport2`) with the
  `import_finite_*` methods. `CurveString2::from_finite_line_string` and
  `Contour2::from_finite_ring` remain.
- The `predicates` feature, whose functionality is now always enabled (the
  default feature set is now empty), and the `serde` feature, which had no
  effect. Remove them from dependency declarations.

For 0.3.0 and earlier, see [crates.io](https://crates.io/crates/hypercurve/versions).
