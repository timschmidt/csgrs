//! Construction evidence for recursive parameters. Changes to a recipe
//! preserve the selected scalar, projection cache and isolating bounds.

use super::*;

impl BezierRecursiveProjectiveParameter2 {
    /// Own the complete parameter view before returning it. A refusal or
    /// cancellation at the final reservation drops the unpublished view,
    /// including its references to any earlier proof and projection.
    pub(super) fn from_data(data: BezierRecursiveProjectiveParameterData2) -> CurveResult<Self> {
        crate::policy::curve_result_with_work(|| {
            Ok(Self {
                data: crate::storage::share(data)?,
            })
        })
    }

    /// Attach an identity after the caller has proved the correspondence.
    /// A shared selection needs a private record before either the branch
    /// or the identity can change. Refusal leaves all other views intact.
    fn with_identity(
        mut self,
        identity: BezierRecursiveProjectiveParameterIdentity2,
        branch: i8,
    ) -> CurveResult<Self> {
        crate::policy::check_curve_work()?;
        let identity = crate::storage::share(identity)?;
        if !self.data.is_unique() {
            self.data = crate::storage::share((*self.data).clone())?;
        }
        crate::policy::check_curve_work()?;
        let data = triomphe::Arc::get_mut(&mut self.data).expect("exclusive parameter view");
        data.identity = Some(identity);
        data.line_branch = branch;
        Ok(self)
    }

    /// Borrow the affine source only when this view carries that construction.
    pub(crate) fn affine_form_source(&self) -> Option<&crate::CurvePointAffineForm2> {
        match self.data.identity.as_deref() {
            Some(BezierRecursiveProjectiveParameterIdentity2::AffineForm(form)) => Some(form),
            _ => None,
        }
    }

    /// Canonicalize the point expression before attaching it. A failed
    /// pullback or owner allocation cannot publish a partial recipe.
    pub(super) fn with_affine_form_identity(
        self,
        form: crate::CurvePointAffineForm2,
    ) -> CurveResult<Self> {
        let form = super::affine_form::canonical_affine_form_definition(form)?;
        let branch = self.data.line_branch;
        self.with_identity(
            BezierRecursiveProjectiveParameterIdentity2::AffineForm(form),
            branch,
        )
    }

    /// Keep the oriented line and the signed branch selected by the
    /// line–circle contact kernel. Failure to retain either stops the cut.
    pub(super) fn with_line_identity(
        self,
        line: BezierRecursiveLineParameterIdentity2,
        branch: i8,
    ) -> CurveResult<Self> {
        self.with_identity(
            BezierRecursiveProjectiveParameterIdentity2::Line(line),
            branch,
        )
    }

    /// Carry the source radial frame and branch to the image line. Compose
    /// similarities in traversal order. Unrelated identities pass through
    /// unchanged. Return a storage error if the new view cannot be retained.
    pub(crate) fn transported_line_identity(
        self,
        line: LineSeg2,
        transform: &Similarity2,
    ) -> CurveResult<Self> {
        let Some(BezierRecursiveProjectiveParameterIdentity2::Line(identity)) =
            self.data.identity.as_deref()
        else {
            return Ok(self);
        };
        let transform = identity
            .transform
            .as_ref()
            .map_or_else(|| transform.clone(), |source| source.then(transform));
        let image = BezierRecursiveLineParameterIdentity2 {
            source_frame: identity.source_frame.clone(),
            source_radial_distance: identity.source_radial_distance.clone(),
            source_clockwise: identity.source_clockwise,
            line,
            transform: Some(transform),
        };
        let branch = self.data.line_branch;
        self.with_line_identity(image, branch)
    }

    /// Store the tangent determinant sign and chord location certified at
    /// a rational visit, clearing the line branch. Both supports must be
    /// retained together for replay. An allocation failure stops publication.
    pub(crate) fn with_chord_rational_tangent_identity(
        self,
        chord: BezierAlgebraicChord2,
        source: RationalBezier2,
        tangent_cross_sign: RealSign,
        chord_location: BezierRecursiveChordContactLocation2,
    ) -> CurveResult<Self> {
        self.with_identity(
            BezierRecursiveProjectiveParameterIdentity2::ChordRationalTangent(
                BezierRecursiveChordRationalTangentIdentity2 {
                    chord,
                    source,
                    tangent_cross_sign,
                    chord_location,
                },
            ),
            0,
        )
    }
}
