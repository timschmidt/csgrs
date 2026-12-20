//! Typed attribute cursors and operation-local accounting for selected STEP records.

use super::{
    Error, ErrorKind, ImportLimits, Resource, StepFile,
    error::{charge, push},
};
use crate::part21::{Entity, Record, ReferenceToken, Value, ValueKind, Values};
use hyperbrep::{Point3, Real};
use std::collections::HashMap;

/// Diagnostic fallback for an entity or a header record. Attribute decoders can supply a closer byte offset.
#[derive(Clone, Copy)]
pub(super) struct Site {
    /// Enclosing source instance when one exists.
    pub id: Option<u64>,
    /// Byte in the original Part 21 input.
    pub offset: usize,
}
impl Site {
    /// Locate an error at the start of the defining instance.
    pub fn entity(entity: Entity<'_, '_>) -> Self {
        Self {
            id: Some(entity.id()),
            offset: entity.span().start,
        }
    }
    /// Attach this source location to a typed failure.
    pub fn error(self, kind: ErrorKind) -> Error {
        Error::at(self.id, self.offset, kind)
    }
    /// Report an invariant violation at this source location.
    pub fn invalid(self, reason: &'static str) -> Error {
        self.error(ErrorKind::Invalid(reason))
    }
}

/// Instance number and diagnostic position at lookup, from a direct ID or a source token.
#[derive(Clone, Copy)]
pub(super) struct EntityTarget {
    /// Numeric identity used for lookup, sharing and duplicate checks.
    id: u64,
    /// Start of the reference token, or byte zero for a direct numeric lookup.
    offset: usize,
}
impl From<ReferenceToken<'_>> for EntityTarget {
    /// Use the numeric target for lookup and retain the token start for a failed or refused lookup.
    fn from(token: ReferenceToken<'_>) -> Self {
        Self {
            id: token.id(),
            offset: token.offset(),
        }
    }
}
impl From<u64> for EntityTarget {
    /// Select by ID without attributing the lookup to a reference elsewhere in the file.
    fn from(id: u64) -> Self {
        Self { id, offset: 0 }
    }
}

/// Cursor over the immediate attributes of one simple record or complex-entity component.
pub(super) struct Args<'e, 'a> {
    /// Location used when a missing attribute has no token of its own.
    pub site: Site,
    /// Remaining top-level attributes of this component.
    values: Values<'e, 'a>,
}
impl<'e, 'a> Args<'e, 'a> {
    /// Start before the first attribute and retain the enclosing diagnostic site.
    pub fn new(record: Record<'e, 'a>, site: Site) -> Self {
        Self {
            site,
            values: record.arguments(),
        }
    }
    /// Consume one complete attribute, reporting a missing attribute at the enclosing site.
    pub fn next(&mut self) -> Result<Value<'e, 'a>, Error> {
        self.values
            .next()
            .ok_or_else(|| self.site.error(ErrorKind::Expected("another attribute")))
    }
    /// Require exhaustion and point to the first unexpected attribute on failure.
    pub fn finish(mut self) -> Result<(), Error> {
        if let Some(value) = self.values.next() {
            return Err(Error::at(
                self.site.id,
                value.span().start,
                ErrorKind::Expected("end of attributes"),
            ));
        }
        Ok(())
    }
    /// Consume a required instance reference and preserve its position for lookup.
    pub fn reference(&mut self) -> Result<ReferenceToken<'e>, Error> {
        reference(self.next()?, self.site)
    }
    /// Accept an omitted ($) attribute or a reference with its original position.
    pub fn optional_reference(&mut self) -> Result<Option<ReferenceToken<'e>>, Error> {
        let value = self.next()?;
        if value.kind() == ValueKind::Omitted {
            Ok(None)
        } else {
            reference(value, self.site).map(Some)
        }
    }
    /// Read a two-valued STEP Boolean, rejecting an unknown logical at its token.
    pub fn boolean(&mut self) -> Result<bool, Error> {
        let value = self.next()?;
        match value.kind() {
            ValueKind::Enumeration("T") => Ok(true),
            ValueKind::Enumeration("F") => Ok(false),
            _ => Err(Error::at(
                self.site.id,
                value.span().start,
                ErrorKind::Expected("BOOLEAN (.T. or .F.)"),
            )),
        }
    }
    /// Consume an aggregate and iterate its immediate members in source order.
    pub fn list(&mut self) -> Result<Values<'e, 'a>, Error> {
        aggregate(self.next()?, self.site)
    }
}
/// Borrow a reference node or locate the wrong attribute type at the supplied value.
pub(super) fn reference<'e>(value: Value<'e, '_>, site: Site) -> Result<ReferenceToken<'e>, Error> {
    value.reference_token().ok_or_else(|| {
        Error::at(
            site.id,
            value.span().start,
            ErrorKind::Expected("entity reference"),
        )
    })
}
/// Require an aggregate and return its members without flattening nested aggregates.
pub(super) fn aggregate<'e, 'a>(value: Value<'e, 'a>, site: Site) -> Result<Values<'e, 'a>, Error> {
    if value.kind() == ValueKind::Aggregate {
        Ok(value.children())
    } else {
        Err(Error::at(
            site.id,
            value.span().start,
            ErrorKind::Expected("aggregate"),
        ))
    }
}
/// Find the first component of this name. Callers requiring uniqueness validate the component set first.
pub(super) fn component<'e, 'a>(entity: Entity<'e, 'a>, name: &str) -> Option<Record<'e, 'a>> {
    entity.components().find(|record| record.name() == name)
}
/// Require each mandatory component once and allow at most one of each optional component.
pub(super) fn parts(
    entity: Entity<'_, '_>,
    required: &[&str],
    optional: &[&str],
) -> Result<(), Error> {
    let site = Site::entity(entity);
    for record in entity.components() {
        if !required.contains(&record.name()) && !optional.contains(&record.name()) {
            return Err(site.error(ErrorKind::Unsupported("entity component in this mapping")));
        }
        if entity
            .components()
            .filter(|other| other.name() == record.name())
            .count()
            != 1
        {
            return Err(site.invalid("duplicate complex-entity component"));
        }
    }
    if required
        .iter()
        .any(|name| component(entity, name).is_none())
    {
        return Err(site.error(ErrorKind::Expected("required entity component")));
    }
    Ok(())
}

/// State for a single selected import or unit query. Separate public calls start with fresh counters and caches.
pub(super) struct Resolver<'e, 'a, 'l> {
    /// Immutable syntax and checked header shared by this query.
    pub file: &'e StepFile<'a>,
    /// Caller-selected typed mapping limits.
    pub limits: &'l ImportLimits,
    /// Entity lookup attempts charged so far.
    visits: usize,
    /// Exact numeric materialization attempts.
    scalars: usize,
    /// Decoded text bytes charged across records.
    text_bytes: usize,
    /// Directed boundary uses charged across bodies.
    edge_uses: usize,
    /// Expanded knot entries charged across decoded curves.
    spline_knots: usize,
    /// Successful visits with repeats until publication sorts and deduplicates them.
    pub used: Vec<u64>,
    /// Decoded Cartesian coordinates in source units, keyed by point instance.
    pub points: HashMap<u64, Point3>,
    /// Completed exact SI conversions keyed by unit instance.
    pub units: HashMap<u64, super::Unit>,
}
impl<'e, 'a, 'l> Resolver<'e, 'a, 'l> {
    /// Begin an independent decode against this file and its caller-selected allowances.
    pub fn new(file: &'e StepFile<'a>, limits: &'l ImportLimits) -> Self {
        Self {
            file,
            limits,
            visits: 0,
            scalars: 0,
            text_bytes: 0,
            edge_uses: 0,
            spline_knots: 0,
            used: Vec::new(),
            points: HashMap::new(),
            units: HashMap::new(),
        }
    }
    /// Charge a visit before lookup, including repeated or absent targets. Record successful visits for the import report.
    /// A failed or refused reference points at the consumed token. For a direct selection
    /// the limit identifies the requested ID, while a missing ID has no referring entity.
    pub fn entity(&mut self, target: impl Into<EntityTarget>) -> Result<Entity<'e, 'a>, Error> {
        let target = target.into();
        let id = target.id;
        charge(
            &mut self.visits,
            1,
            self.limits.entity_visits,
            Resource::EntityVisits,
        )
        .map_err(|kind| {
            let owner = if target.offset == 0 {
                Some(id)
            } else {
                self.file.syntax.entity_id_at(target.offset)
            };
            Error::at(owner, target.offset, kind)
        })?;
        let entity = self.file.syntax.entity(id).ok_or_else(|| {
            Error::at(
                self.file.syntax.entity_id_at(target.offset),
                target.offset,
                ErrorKind::MissingEntity(id),
            )
        })?;
        push(&mut self.used, id).map_err(|kind| Site::entity(entity).error(kind))?;
        Ok(entity)
    }
    /// Require a single, simple record of the given name and return its attribute cursor.
    pub fn simple(
        &mut self,
        id: ReferenceToken<'_>,
        name: &'static str,
    ) -> Result<Args<'e, 'a>, Error> {
        let entity = self.entity(id)?;
        let site = Site::entity(entity);
        let mut components = entity.components();
        let record = components.next().expect("syntax requires a component");
        if entity.is_complex() || record.name() != name || components.next().is_some() {
            return Err(site.error(ErrorKind::Expected(name)));
        }
        Ok(Args::new(record, site))
    }
    /// Decode one STEP string under the shared UTF-8 output allowance.
    pub fn text(&mut self, value: Value<'_, '_>, site: Site) -> Result<String, Error> {
        super::text::decode(value, site, &mut self.text_bytes, self.limits.text_bytes)
    }
    /// Charge before checking the attribute type or materializing an exact number.
    /// All three failures point to the start of the attempted value.
    pub fn scalar(&mut self, value: Value<'_, '_>, site: Site) -> Result<Real, Error> {
        let at_value = |kind| Error::at(site.id, value.span().start, kind);
        charge(&mut self.scalars, 1, self.limits.scalars, Resource::Scalars).map_err(at_value)?;
        match value.kind() {
            ValueKind::Real(number) | ValueKind::Integer(number) => number
                .to_real(&self.limits.number)
                .map_err(|e| at_value(ErrorKind::Syntax(e))),
            _ => Err(at_value(ErrorKind::Expected("numeric value"))),
        }
    }
    /// Charge one directed boundary use before constructing its topology.
    pub fn edge_use(&mut self, site: Site) -> Result<(), Error> {
        charge(
            &mut self.edge_uses,
            1,
            self.limits.edge_uses,
            Resource::EdgeUses,
        )
        .map_err(|kind| site.error(kind))
    }
    /// Admit all repeated entries of a knot vector before reserving its storage.
    pub fn spline_knots(&mut self, count: usize, site: Site) -> Result<(), Error> {
        charge(
            &mut self.spline_knots,
            count,
            self.limits.spline_knots,
            Resource::SplineKnots,
        )
        .map_err(|kind| site.error(kind))
    }
}
