//! Cartesian point and direction decoding for unit-aware STEP placement frames.

use super::{Error, ErrorKind, decode::Resolver};
use crate::part21::ReferenceToken;
use hyperbrep::{Point3, Real, Surface, Vector3};

/// A checked right-handed placement frame and its native planar surface.
#[derive(Clone)]
pub(super) struct Plane {
    /// Native plane constructed from the origin and in-plane axes.
    pub surface: Surface,
    /// Placement origin in metres.
    pub origin: Point3,
    /// Normalized projection of the reference direction.
    pub x: Vector3,
    /// Normalized cross product of the Z and X axes.
    pub y: Vector3,
}
impl Resolver<'_, '_, '_> {
    /// Read exactly three coordinates in source length units. Reuse values by instance ID after charging the lookup.
    /// A refused cache reservation reports the point definition before inserting any entry.
    pub fn point(&mut self, target: ReferenceToken<'_>) -> Result<Point3, Error> {
        let mut args = self.simple(target, "CARTESIAN_POINT")?;
        let id = target.id();
        if let Some(point) = self.points.get(&id) {
            return Ok(point.clone());
        }
        self.text(args.next()?, args.site)?;
        let mut values = args.list()?;
        let mut next = || {
            let value = values
                .next()
                .ok_or_else(|| args.site.error(ErrorKind::Expected("three coordinates")))?;
            self.scalar(value, args.site)
        };
        let point = Point3::new(next()?, next()?, next()?);
        if values.next().is_some() {
            return Err(args.site.error(ErrorKind::Expected("three coordinates")));
        }
        let site = args.site;
        args.finish()?;
        self.points
            .try_reserve(1)
            .map_err(|_| site.error(ErrorKind::Allocation))?;
        self.points.insert(id, point.clone());
        Ok(point)
    }
    /// Normalize three exact direction ratios, propagating arithmetic failure for an unusable direction.
    fn direction(&mut self, id: ReferenceToken<'_>) -> Result<Vector3, Error> {
        let mut args = self.simple(id, "DIRECTION")?;
        self.text(args.next()?, args.site)?;
        let mut values = args.list()?;
        let mut next = || {
            let value = values.next().ok_or_else(|| {
                args.site
                    .error(ErrorKind::Expected("three direction ratios"))
            })?;
            self.scalar(value, args.site)
        };
        let vector = Vector3::new([next()?, next()?, next()?]);
        if values.next().is_some() {
            return Err(args
                .site
                .error(ErrorKind::Expected("three direction ratios")));
        }
        let site = args.site;
        args.finish()?;
        vector
            .normalize_checked()
            .map_err(|problem| site.error(ErrorKind::Numeric(problem)))
    }
    /// Scale the origin into metres, normalize the Z axis and project the reference direction into its normal plane.
    /// Omitted directions use STEP placement defaults. Parallel supplied directions fail normalization.
    pub fn placement(&mut self, id: ReferenceToken<'_>, scale: &Real) -> Result<Plane, Error> {
        let mut args = self.simple(id, "AXIS2_PLACEMENT_3D")?;
        let site = args.site;
        self.text(args.next()?, site)?;
        let origin = self.point(args.reference()?)?;
        let origin = Point3::new(&origin.x * scale, &origin.y * scale, &origin.z * scale);
        let z = match args.optional_reference()? {
            Some(id) => self.direction(id)?,
            None => Vector3::z(),
        };
        let reference = match args.optional_reference()? {
            Some(id) => self.direction(id)?,
            None if z[1] == Real::zero() && z[2] == Real::zero() => Vector3::y(),
            None => Vector3::x(),
        };
        args.finish()?;
        let projected = &reference - &(z.clone() * reference.dot(&z));
        let x = projected
            .normalize_checked()
            .map_err(|problem| site.error(ErrorKind::Numeric(problem)))?;
        let y = z
            .cross(&x)
            .normalize_checked()
            .map_err(|problem| site.error(ErrorKind::Numeric(problem)))?;
        let surface = Surface::plane(origin.clone(), x.clone(), y.clone())
            .map_err(|problem| site.error(ErrorKind::Geometry(problem)))?;
        Ok(Plane {
            surface,
            origin,
            x,
            y,
        })
    }
    /// Require a simple PLANE record and construct its referenced placement in model units.
    pub fn plane(&mut self, id: ReferenceToken<'_>, scale: &Real) -> Result<Plane, Error> {
        let mut args = self.simple(id, "PLANE")?;
        self.text(args.next()?, args.site)?;
        let placement = args.reference()?;
        args.finish()?;
        self.placement(placement, scale)
    }
}
