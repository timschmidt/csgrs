//! Construct filled regions and paths, query them and build triangle meshes.
//!
//! A sampled outline defines a polygon. Its predicate certainty describes
//! that polygon and supplies no error bound against the analytic source.
//! Native Bézier and spline paths keep their defining controls. Mesh builders
//! record any profile sampling in the mesh construction evidence.
//!
//! Planar shape constructors accept a final [`crate::GeometryContext`].
//! [`crate::IntoReal`] arguments are imported in order before geometric
//! validation. A finite float supplies its exact binary value, so
//! `0.1_f64` differs from [`crate::ratio`]`(1, 10)`. Nonfinite inputs fail.
//! Keep the receipt through dependent operations with
//! [`crate::GeometryOutcome::and_then`]. Even a zero extent that produces
//! an empty region can depend on an approximate decision.

mod native;

// Planar regions
/// Fill the polygon inscribed in a circle with the requested number of sides.
///
pub use native::circle;
/// Use full axis lengths to sample an ellipse and fill the resulting polygon.
///
pub use native::ellipse;
/// Use the region with no material or holes as a Boolean operand.
///
pub use native::empty;
/// Validate a straight-edged ring, accepting a repeated closing vertex.
///
pub use native::polygon;
/// Build a filled polygon directly from the coordinates of native points.
///
pub use native::polygon_points;
/// Fill the positive-axis rectangle, returning empty for a valid zero extent.
///
pub use native::rectangle;
/// Place the first vertex on positive X at the requested circumradius.
///
pub use native::regular_ngon;
/// Fill the triangle spanned by two nonnegative axis intercepts.
///
pub use native::right_triangle;
/// Use one nonnegative side length for both extents of a filled square.
///
pub use native::square;

// Polygonal outlines and Boolean combinations
/// Join a rectangular shaft to a triangular head of independently chosen width.
///
pub use native::arrow;
/// Keep the portion of a sampled disk on or above a horizontal cut.
///
pub use native::circle_with_flat;
/// Remove a rectangular keyway from the positive X side of a polygonal disk.
///
pub use native::circle_with_keyway;
/// Retain the part of a polygonal disk inside a symmetric horizontal strip.
///
pub use native::circle_with_two_flats;
/// Cut a crescent by region difference on two polygonal disks.
///
pub use native::crescent;
/// Scale a sampled egg outline to the requested extents about the origin.
///
pub use native::egg;
/// Fit a sampled heart outline into a rectangle anchored at the origin.
///
pub use native::heart;
/// Combine the polygonal disk and handle through native region union.
///
pub use native::keyhole;
/// Fill a sampled sector whose signed sweep follows the angle difference.
///
pub use native::pie_slice;
/// Use the requested width as each sampled disk radius without certifying constant width.
///
pub use native::reuleaux;
/// Remove a polygonal inner disk by native region difference.
///
pub use native::ring;
/// Clamp the corner radius and replace each rounded corner with chords.
///
pub use native::rounded_rectangle;
/// Fill a polygon whose vertices lie on a fourth-power superellipse.
///
pub use native::squircle;
/// Interleave vertices on two concentric circles to make a filled star.
///
pub use native::star;
/// Close the sampled superformula outline with a straight edge across the seam.
///
pub use native::supershape;
/// Connect a sampled semicircle to a pointed tip with two straight edges.
///
pub use native::teardrop;
/// Offset the top horizontal edge relative to the base of a filled quadrilateral.
///
pub use native::trapezoid;

// Mechanical profiles
/// Sample thickness along mean-line normals and close the airfoil with straight edges.
///
pub use native::airfoil_naca4;
/// Join samples of the first cycloidal lobes to form a toothed polygon.
///
pub use native::cycloidal_gear;
/// Join sampled cycloidal tooth flanks with flat lands and a backing strip.
///
pub use native::cycloidal_rack;
/// Sample each involute flank at uniform radius increments and join by chords.
///
pub use native::involute_gear;
/// Set straight tooth flanks by pressure angle and reduce pitch thickness by backlash.
///
pub use native::involute_rack;

// Retained paths, fills and clipping
/// Retain one native curve and its construction certainty for the exact control net.
///
pub use native::bezier_path;
/// Require closure and combine the path and even-odd fill receipts.
///
pub use native::bezier_region;
/// Retain a clamped B-spline with a unit interval per span and its admission receipt.
///
pub use native::bspline_path;
/// Preserve trim records when clipping a Hilbert traversal of orders 1 through 10.
///
pub use native::hilbert_paths;
/// Inset the bounding rectangle and clip the Hilbert grid path under one policy.
///
pub use native::hilbert_paths_with_context;
/// Return clipped Hilbert lines when their endpoints have native scalar coordinates.
///
pub use native::hilbert_strings;
/// Keep the clipping receipt while converting Hilbert fragments to line strings.
///
pub use native::hilbert_strings_with_context;

// Profile conversion and mesh construction
/// Request a modeling chord error in coordinate units without a fidelity guarantee.
///
pub use native::SAMPLED_PROFILE_CHORD_ERROR;
/// Connect rotated and scaled slices with triangles that can self-intersect.
///
pub use native::extrude_twisted;
/// Sweep a segmented boundary about Y, allowing partial turns to overlap.
///
pub use native::revolve;
/// Start the segmented boundary sweep at a specified meridian about Y.
///
pub use native::revolve_from;
/// Unite swept polyhedra so overlapping material contributes only once.
///
pub use native::revolve_solid;
/// Move a triangle mesh in all three dimensions, including out of the XY plane.
///
pub use native::translated_solid;
/// Build a capped mesh along Z, sampling nonlinear profile interiors as needed.
///
pub use native::try_extrude;
/// Use a full displacement with nonzero Z for a possibly oblique extrusion.
///
pub use native::try_extrude_vector;
/// Project profile coordinates to binary64 for polygonal interchange.
///
pub use native::try_finite_profiles;
/// Join profile sections along a spatial path without certifying embedding.
///
pub use native::try_sweep;
/// Mesh planar material around its holes, recording any boundary sampling.
///
pub use native::try_triangulate;

// Field, raster and text inputs
#[cfg(feature = "image-io")]
/// Trace exposed edges of selected pixel cells in raster coordinates.
///
pub use native::from_image;
#[cfg(feature = "hershey-text")]
/// Return open lettering strokes for use as paths without filling glyphs.
///
pub use native::hershey_strings;
#[cfg(feature = "hershey-text")]
/// Build native stroke strings and retain the certainty of text construction.
///
pub use native::hershey_strings_with_context;
#[cfg(feature = "metaballs")]
/// Adopt marching-squares chords as the boundary of a planar field model.
///
pub use native::metaballs;
#[cfg(feature = "metaballs")]
/// Report extraction certainty separately from the sampled metaball region.
///
pub use native::metaballs_with_context;
#[cfg(feature = "truetype-text")]
/// Fill glyph contours while retaining their native Bézier segments.
///
pub use native::truetype_text;
#[cfg(feature = "truetype-text")]
/// Apply the selected policy to glyph admission and retain the region receipt.
///
pub use native::truetype_text_with_context;

/// Select the regularized material to retain in [`boolean`].
pub use hypercurve::BooleanOp;
/// Combine two filled regions with a policy and a decision receipt.
pub use native::boolean;

// Planar transforms and queries
/// Completed point classifications, including the region boundary.
pub use hypercurve::RegionPointLocation;
/// Report bounds and certainty even when an algebraic trim has a loose enclosure.
///
pub use native::bounding_box;
/// Locate a point on the native region and retain the decision receipt.
pub use native::classify_xy;
/// Keep the native rotation receipt without replacing curves with chords.
///
pub use native::rotated;
/// Validate the region and scale determinant under the chosen predicate policy.
///
pub use native::scaled;
/// Validate planar weight and topology under the chosen transformation policy.
///
pub use native::transformed;
/// Retain the certainty of native region admission after translation.
///
pub use native::translated;

#[cfg(feature = "hershey-text")]
/// Build single-stroke text from compiled font data as native curve strings.
pub use hypercurve::hershey;
#[cfg(feature = "image-io")]
pub mod image;
#[cfg(feature = "metaballs")]
pub mod metaballs;
#[cfg(feature = "truetype-text")]
pub mod truetype;
