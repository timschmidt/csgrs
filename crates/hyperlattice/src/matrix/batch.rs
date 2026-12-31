//! Matrix batch storage and homogeneous weights.
//!
//! [`crate::Matrix3::transform_vec3_batch`] applies a 3×3 matrix to
//! ordinary column vectors. [`crate::Matrix4::transform_vec4_batch`]
//! retains all four result lanes. For the specialized homogeneous methods,
//! the caller must establish w=1 for points or w=0 for directions. Neither
//! method performs perspective division.
//!
//! [`crate::Matrix4::transform_point3_batch`] embeds Cartesian points
//! and normalizes each result by its output weight. A zero weight rejects
//! the batch. [`crate::Matrix4::transform_direction3_batch`] embeds spatial
//! directions and keeps only the first three output coordinates.
//!
//! The kernels in [`crate::matrix::core`] share matrix facts within one
//! call. They check reservations for results, Cartesian embeddings and
//! mixed-weight classification records. A refused reservation returns
//! [`crate::Problem::Exhausted`] without a partial result. Scalar expressions
//! may still require additional storage and work.
