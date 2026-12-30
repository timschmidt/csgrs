# Manufacturing releases

`SemanticDocument::build_manufacturing_release` is the authoritative entry
point. Its defaults deliberately require no signing key, vendor profile, panel,
DFT plan, or proprietary adapter:

- the generic prototype HyperDRC profile is selected by release reporting;
- absent panel and DFT intent is explicitly `not_required`;
- the unsigned core and artifact catalog are deterministic.

## Paths and exit status

Build the `hypercircuit` command with the `drc` and `interchange` features.
Use `hypercircuit release build board.json board.zip` to build from
a document, or supply a project design name in place of `board.json`.
A missing or unknown release subcommand fails before provider selection.

The CLI and the bundle's path methods select the transport by the final
extension, ignoring ASCII case. Both `board.zip` and `board.ZiP` select a
ZIP archive. A filename consisting solely of `.zip` has no extension and
selects a directory. Readers use the same rule without inspecting the
contents to guess a format.

Directory readers load the manifest and its listed files. Other files in
the directory stay outside the verified bundle. ZIP readers check archive
limits and include all regular file entries in the inventory check.
Verification rejects an unlisted artifact in the bundle.

| Command | Successful completion |
| --- | --- |
| `release build` | Writes the bundle, including reviewable findings. Returns 0 for a clean release and 2 when blockers remain. |
| `release verify` | Checks the bundle and returns 0 for a clean release or 2 for retained blockers. |
| `release inspect` | Prints the verified manifest and returns 0 even with blockers. Read `core.release_clean` and `core.release_blockers` for readiness. |
| `release compare` | Reports the difference between two readable bundles and returns 0 even when they differ. |
| `release sign` | Verifies and signs the bundle in place. Returns 0 for a clean release or 2 when blockers remain. |

A command error, such as a missing archive, returns 1.

## Readiness evidence

A native release must include every check in `hyperdrc::default_checks()`
once, in order, with the current registry and implementation versions.
Each record must carry the release profile digest. Use
`run_readiness_selected` for diagnosis. Its clean result applies only to
the chosen checks.

Before interpreting a clean check, inspect the layout handoff's
`omissions`. A failed keepout cannot exclude any copper. A partial set
of courtyard polygons cannot define a placement envelope. If a body
supplies the envelope instead, the handoff retains the courtyard
failure alongside that choice. For example, a blocked union appears
as `ProfileConstruction` with source `courtyard:U1` and the original
typed cause. A single failed courtyard graphic also includes its ID.

A route or cubic board contour can fail while reserving points.
`GeometryMaterializationError::ProjectionStorage` identifies the
table and distinguishes a capacity overflow from a refused reservation.
For a cubic board export, inspect `FabricationPackageError::ContourProjection`.
Retry from the source geometry. No partial stroke or contour is available.
These checks do not bound work, scalar storage or report allocations.

Both the live release report and bundle verifier use each check's finding
count to partition the findings in emission order. Passed, inapplicable
and skipped checks emit none. A failed check emits at least one, possibly
only warnings. An uncertain check can emit findings before it encounters
a missing input. A `geometry-uncertainty` finding must retain error severity
and belong to an uncertain check.

Uncertainty and skips without a nonblank reason block release, even with
no findings. Error findings also block release. Verification checks these
totals against the manifest. A malformed plan or inconsistent counts
produce `ReleaseBlocker::DrcEvidence` in memory and fail bundle verification.

When packaging a report with `ManufacturingReleaseBundle::from_report`,
supply finite finding coordinates and areas. Encoding failures return
`ManufacturingReleaseError::DrcEvidenceJson` with the original JSON error.
Correct the source and regenerate the report before retrying.

Native readiness binds each finding to the capability profile before
packaging. Its `EvidenceContext` has `policy_digest` set to the profile
digest and `release_digest` unset. The unsigned core itself depends on
the findings. Separate adapter thresholds, selected layers and the
decision to promote a warning are outside the profile digest.

Both release paths require a nonblank profile ID and revision, a
canonical SHA-256 digest, and finite findings with nonblank check
labels and matching [evidence keys](../../hyperdrc/README.md#finding-identity-and-review).
Bundle verification recomputes the area totals and keys from the
original JSON number tokens. It reads one finding at a time from the
retained array. A refreshed file catalog cannot repair an inconsistent
finding. Regenerate stale results from their source.

Replay checks consistency. The bundle lacks the original profile bytes,
and verification does not rerun the geometric checks. A specialized
finding label alone cannot identify its emitting selection.

## Fabrication evidence

For a retained inventory, `FabricationManifest::verify_files` checks the
schema family and version and compares each payload by case-sensitive
name, role, length and digest. You can supply the payloads alone.
`FabricationPackage::verify_integrity` also requires one copy of the
canonical manifest, including its final line feed. It compares the
retained copper, process and drill totals and production omissions.

Use `FabricationCamRoundTripReport::from_files` to decode the first
packaged manifest independently and parse the manufacturing files.
A missing or undecodable manifest stops replay. Additional copies
are errors even when their bytes agree. Inspect `issues` before using
partial parser evidence. A clean CAM report cannot establish source
fidelity or resolve a retained production omission.

A manufacturing bundle must contain one fabrication manifest for the
PCB named by the semantic document. Each bundled path under
`fabrication/` must correspond to a unique inventory entry or the
manifest itself. The catalog uses the Gerber role for both X2 and X3.
The inventory retains the distinction. Replay compares the reported
integrity, production omission, connectivity omission and CAM counts
with the recovered evidence. A release with matching nonzero counts
can pass verification and still require review.

When building from a public report, regenerate it after editing the
source. The builder rechecks fabrication integrity and the bundle
replays its files. A shared board ID cannot prove that two layouts
describe the same revision or geometry.

### Gerber Job dimensions

The writer scales each length to millimetres and rounds once to the
nearest finite binary64 value, with ties going to the even significand.
Every reported length must remain positive. The board thickness comes
from the exact sum of the source layers. Adding the rounded layer values
can give a different result. For example, layers of 0.1 and 0.2 mm give
a board thickness of 0.3 mm.

For a linear exterior, `Size.X` and `Size.Y` span its axis-aligned bounds.
A curved exterior omits `Size`. An undecided extremum stops export and
identifies the axis and vertex. Projection can also fail on overflow,
underflow to zero or inconclusive refinement. The −4096 binary precision
floor limits enclosure requests. It leaves total work and storage uncapped.

CAM replay checks the positive copper count and tests whether the possible
unrounded layer thicknesses could sum to a value that rounds to the
reported total. The test uses exact midpoint bounds, including the
even-tie rule. Release replay additionally projects the semantic PCB in
the declared source unit and compares the size, total and ordered layer
categories, thicknesses and materials. Different exact inputs can yield
the same Job. These checks cannot certify the original profile or copper
geometry.

## Release identity

The ownership boundary and domain vocabulary are recorded in
[`architecture/manufacturing-boundaries.md`](architecture/manufacturing-boundaries.md);
the adjacent ADRs cover identity, coordinates, signing, ownership, and licensed
exchange adapters. Every release includes its v1 JSON Schema under `metadata/`.
Callers may add sorted `ManufacturingRequirement` entries for required
inspection, test, or special processes; the default is empty because
HyperCircuit must not invent contractual factory operations.

Unsigned releases are the normal local-development and CI form. Signing is a
separate operation so it cannot change the core digest:

```text
hypercircuit release sign release.zip \
  --key-id production-2026 \
  --seed-file /secure/path/ed25519-seed.hex
```

The built-in Ed25519 envelope proves that the core digest was signed by the
embedded public key. Embedding a key does not establish organizational trust;
production intake must pin or certify acceptable key IDs/public keys. The
`ReleaseSigner` and `ReleaseSignatureVerifier` traits allow an HSM, PKCS#11
bridge, or remote signer to own key custody and trust policy. Advantages of the
built-in path are simple offline verification, deterministic signatures, and
no service dependency. Its disadvantages are seed-custody responsibility and
the lack of certificate lifecycle/revocation semantics. External signing keeps
keys out of the process and can enforce approval/audit policy, at the cost of
more setup, availability dependencies, and a required external verifier.

## Format authority and licensing

Attributed Gerber targets the Ucamco Gerber Layer Format revision recorded in
the fabrication manifest. As of this implementation that is `2026.05`.
Gerber Job output separately records job-format specification revision
`2020.08` and public schema revision `2023.06`; it does not imply
that the older job specification was revised with the layer format.

- Ucamco downloads: <https://www.ucamco.com/en/gerber/downloads>
- Public Gerber Job schema:
  <https://www.ucamco.com/files/downloads/file_en/397/gerber-job-file-schema_en.json>

Ucamco's specification text restricts redistribution, so HyperCircuit does not
vendor the PDF, schema, or conformance archives. Tests exercise the emitted
contract and independent parsers without copying those assets.

IPC-2581C output/import is intentionally an adapter boundary until the caller
supplies the official XSD and confirms its licensing. `inspect_ipc2581_xml`
performs pre-schema security checks (DTD/entity rejection, root/revision
policy, byte/depth/event limits) and records the supplied schema digest; it is
not represented as XSD conformance.

- IPC-2581 validation guidance and official-schema location:
  <https://www.ipc2581.com/ipc-2581-file-validation-tool/>

ODB++Design remains out of process behind
`IntelligentPcbExchangeAdapter`. The package protocol is versioned and
content-addressed, and the subprocess implementation enforces timeout,
response-size, crash, malformed-response, version, and digest checks. No ODB++
fields are guessed or reverse engineered. Obtain the current specification and
implementation rights directly from ODB++Design:

- <https://odbplusplus.com/design/odb-design-format-specification/>
- <https://odbplusplus.com/design/partner-terms-of-use/>
