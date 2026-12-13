//! Fixed-length scalar products and affine expressions on [`crate::Real`].
//!
//! [`crate::Real::dot2_refs`], [`crate::Real::dot3_refs`] and
//! [`crate::Real::dot4_refs`] accept borrowed lanes. The three- and four-lane
//! affine forms add an independent offset to the sum of coefficient–value
//! products. Coefficients may have any sum. If every product is definitely
//! zero, [`crate::Real::affine_combination3_refs`] and
//! [`crate::Real::affine_combination4_refs`] return a clone of the offset.
//! All five implementations share the representation in [`super::arithmetic`].
