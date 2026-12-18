//! Construct filled regions and paths, query them and build triangle meshes.
//!
//! A sampled outline defines a polygon. Its predicate certainty describes
//! that polygon and supplies no error bound against the analytic source.
//! Native Bézier and spline paths keep their defining controls. Mesh builders
//! record any profile sampling in the mesh construction evidence.

mod native;

// Planar regions
/// Fill the polygon inscribed in a circle with the requested number of sides.
///
pub use native::circle;
/// Report the certainty of polygon construction for a sampled disk.
///
pub use native::circle_with_context;
/// Use full axis lengths to sample an ellipse and fill the resulting polygon.
///
pub use native::ellipse;
/// Validate both full axis lengths and report certainty for the sampled polygon.
///
pub use native::ellipse_with_context;
/// Use the region with no material or holes as a Boolean operand.
///
pub use native::empty;
/// Validate a straight-edged ring, accepting a repeated closing vertex.
///
pub use native::polygon;
/// Build a filled polygon directly from the coordinates of native points.
///
pub use native::polygon_points;
/// Admit a nonempty coordinate ring under the chosen region policy.
///
pub use native::polygon_with_context;
/// Fill the positive-axis rectangle, returning empty for a valid zero extent.
///
pub use native::rectangle;
/// Check both rectangle extents before accepting collapse and report certainty.
///
pub use native::rectangle_with_context;
/// Place the first vertex on positive X at the requested circumradius.
///
pub use native::regular_ngon;
/// Choose the side count for a sampled disk and retain the construction receipt.
///
pub use native::regular_ngon_with_context;
/// Fill the triangle spanned by two nonnegative axis intercepts.
///
pub use native::right_triangle;
/// Decide whether either leg collapses the triangle and keep the receipt.
///
pub use native::right_triangle_with_context;
/// Use one nonnegative side length for both extents of a filled square.
///
pub use native::square;
/// Apply the selected rectangle policy to equal sides and keep its receipt.
///
pub use native::square_with_context;

// Polygonal outlines and Boolean combinations
/// Join a rectangular shaft to a triangular head of independently chosen width.
///
pub use native::arrow;
/// Check shoulder coincidences and retain the certainty of arrow construction.
///
pub use native::arrow_with_context;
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
/// Retain the certainty of normalization and admission for the egg polygon.
///
pub use native::egg_with_context;
/// Fit a sampled heart outline into a rectangle anchored at the origin.
///
pub use native::heart;
/// Keep the decision receipt for fitting and filling the heart polygon.
///
pub use native::heart_with_context;
/// Combine the polygonal disk and handle through native region union.
///
pub use native::keyhole;
/// Fill a sampled sector whose signed sweep follows the angle difference.
///
pub use native::pie_slice;
/// Classify the sweep under the selected policy and report polygon certainty.
///
pub use native::pie_slice_with_context;
/// Use the requested width as each sampled disk radius without certifying constant width.
///
pub use native::reuleaux;
/// Remove a polygonal inner disk by native region difference.
///
pub use native::ring;
/// Clamp the corner radius and replace each rounded corner with chords.
///
pub use native::rounded_rectangle;
/// Decide corner collapse and shared tangent endpoints under the chosen policy.
///
pub use native::rounded_rectangle_with_context;
/// Fill a polygon whose vertices lie on a fourth-power superellipse.
///
pub use native::squircle;
/// Check squircle dimensions and report certainty for the straight-edged result.
///
pub use native::squircle_with_context;
/// Interleave vertices on two concentric circles to make a filled star.
///
pub use native::star;
/// Apply the selected policy to the star dimensions and polygon admission.
///
pub use native::star_with_context;
/// Close the sampled superformula outline with a straight edge across the seam.
///
pub use native::supershape;
/// Evaluate the polar powers and retain the certainty of polygon admission.
///
pub use native::supershape_with_context;
/// Connect a sampled semicircle to a pointed tip with two straight edges.
///
pub use native::teardrop;
/// Check that the sampled cap lies above the tip and report construction certainty.
///
pub use native::teardrop_with_context;
/// Offset the top horizontal edge relative to the base of a filled quadrilateral.
///
pub use native::trapezoid;
/// Validate positive widths and height while allowing either sign of top offset.
///
pub use native::trapezoid_with_context;

// Mechanical profiles
/// Sample thickness along mean-line normals and close the airfoil with straight edges.
///
pub use native::airfoil_naca4;
/// Retain the certainty of validation and admission for the NACA polygon.
///
pub use native::airfoil_naca4_with_context;
/// Join samples of the first cycloidal lobes to form a toothed polygon.
///
pub use native::cycloidal_gear;
/// Validate rolling radii and report certainty for the sampled gear.
///
pub use native::cycloidal_gear_with_context;
/// Join sampled cycloidal tooth flanks with flat lands and a backing strip.
///
pub use native::cycloidal_rack;
/// Check the space left for lands and retain the certainty of rack admission.
///
pub use native::cycloidal_rack_with_context;
/// Sample each involute flank at uniform radius increments and join by chords.
///
pub use native::involute_gear;
/// Check flank separation and retain the certainty of gear polygon construction.
///
pub use native::involute_gear_with_context;
/// Set straight tooth flanks by pressure angle and reduce pitch thickness by backlash.
///
pub use native::involute_rack;
/// Check tip width and the gap between roots under the chosen rack construction policy.
///
pub use native::involute_rack_with_context;

// Retained paths, fills and clipping
/// Keep the Bézier controls as one native curve regardless of display resolution.
///
pub use native::bezier_path;
/// Choose a native carrier by control count and return the path with its receipt.
///
pub use native::bezier_path_with_context;
/// Require coincident endpoints before filling a Bézier path without an extra edge.
///
pub use native::bezier_region;
/// Combine path, closure and even-odd admission decisions in the region receipt.
///
pub use native::bezier_region_with_context;
/// Retain a clamped B-spline over one unit of parameter per knot span.
///
pub use native::bspline_path;
/// Build a polynomial spline from exact controls and return its path and certainty.
///
pub use native::bspline_path_with_context;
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

// Planar transforms and queries
/// Enclose native curves and return `None` for a validated empty region.
///
pub use native::bounding_box;
/// Report bounds and certainty even when an algebraic trim has a loose enclosure.
///
pub use native::bounding_box_with_context;
/// Distinguish interior and exterior from a proved boundary or a failed decision.
///
pub use native::contains_xy;
/// Retain classification certainty and reserve `None` for a boundary decision.
///
pub use native::contains_xy_with_context;
/// Apply a symbolic planar rotation with the angle supplied in degrees.
///
pub use native::rotated;
/// Keep the native rotation receipt without replacing curves with chords.
///
pub use native::rotated_with_context;
/// Allow reflections but reject a zero scale even for an empty region.
///
pub use native::scaled;
/// Validate the region and scale determinant under the chosen predicate policy.
///
pub use native::scaled_with_context;
/// Restrict a homogeneous transform to a nonsingular affine map of the XY plane.
///
pub use native::transformed;
/// Validate planar weight and topology under the chosen transformation policy.
///
pub use native::transformed_with_context;
/// Move the entire region, including holes, by an exact XY displacement.
///
pub use native::translated;
/// Retain the certainty of native region admission after translation.
///
pub use native::translated_with_context;

#[cfg(feature = "hershey-text")]
/// Build single-stroke text from compiled font data as native curve strings.
pub use hypercurve::hershey;
#[cfg(feature = "image-io")]
pub mod image;
#[cfg(feature = "metaballs")]
pub mod metaballs;
#[cfg(feature = "truetype-text")]
pub mod truetype;
