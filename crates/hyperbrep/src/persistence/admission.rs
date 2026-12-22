//! Resource-only record admission before any exact scalar is deserialized.

use std::fmt;
use std::marker::PhantomData;

use serde::de::{
    DeserializeOwned, DeserializeSeed, Error, IgnoredAny, MapAccess, SeqAccess, Visitor,
};
use serde::{Deserialize, Deserializer};

use super::{
    ArchiveLimitExceeded, ArchiveLimits, ArchiveResource, FORMAT_VERSION, PersistenceError,
};

mod shapes;
use shapes::{Curve, Face, Pcurve, Selection, Solid, Surface, Vertex, Wire};

/// Checks the archive version, record counts and per-shape limits before exact
/// scalar decoding. Only a single complete object with one version field
/// can override a metadata error with an unsupported version diagnosis.
pub(super) fn check_records(json: &str, limits: &ArchiveLimits) -> Result<(), PersistenceError> {
    let mut budget = Budget {
        limits,
        records: 0,
        dependency_depths: Vec::new(),
        geometry_elements: 0,
        topology_references: 0,
        failure: None,
    };
    match Envelope(Some(&mut budget)).read(json) {
        Ok(FORMAT_VERSION) => Ok(()),
        Ok(version) => Err(PersistenceError::UnsupportedVersion(version)),
        Err(error) => {
            // A record before the version may belong to an older schema. Retry
            // just the envelope, with the same object and end-of-input checks.
            if let Ok(version) = Envelope(None).read(json)
                && version != FORMAT_VERSION
            {
                return Err(PersistenceError::UnsupportedVersion(version));
            }
            Err(budget
                .failure
                .unwrap_or_else(|| PersistenceError::Json(error.to_string())))
        }
    }
}

/// State shared by every visited record during one archive admission.
struct Budget<'a> {
    /// Caller limits for this decoding attempt.
    limits: &'a ArchiveLimits,
    /// Longest dependency chain for each previously admitted selected definition, in archive order.
    dependency_depths: Vec<usize>,
    /// Records charged so far, including inline sources and selected graph entries.
    records: usize,
    /// Cumulative geometry entries charged by the individual record shapes.
    geometry_elements: usize,
    /// Cumulative topology references charged by the individual record shapes.
    topology_references: usize,
    /// Preserve the original limit or native inspector failure across Serde's
    /// message-only error channel until version recovery has finished.
    failure: Option<PersistenceError>,
}

impl Budget<'_> {
    /// Stop record admission without formatting away the native curve cause.
    fn native_error<E: Error>(&mut self, cause: hypercurve::SvgError) -> E {
        self.failure = Some(PersistenceError::NativeCurve(cause));
        E::custom("native fidelity inspection failed")
    }

    /// Records a typed limit failure when the observed value exceeds the inclusive cap.
    /// Cumulative counts are bounded by distinct entries in the borrowed JSON.
    fn check<E: Error>(
        &mut self,
        resource: ArchiveResource,
        observed: usize,
        limit: usize,
    ) -> Result<(), E> {
        if observed > limit {
            self.failure = Some(PersistenceError::ResourceLimit(ArchiveLimitExceeded {
                resource,
                observed,
                limit,
            }));
            Err(E::custom("archive record resource limit exceeded"))
        } else {
            Ok(())
        }
    }

    /// Charge one record, before reading a streamed entry or when processing an inline summary.
    fn record<E: Error>(&mut self) -> Result<(), E> {
        self.records += 1;
        self.check(ArchiveResource::Records, self.records, self.limits.records)
    }

    /// Checks one geometric or algebraic degree against the per-object cap.
    fn degree<E: Error>(&mut self, degree: usize) -> Result<(), E> {
        self.check(ArchiveResource::Degree, degree, self.limits.degree)
    }

    /// Checks the solver step count requested by an encoded construction.
    fn solver_steps<E: Error>(&mut self, steps: usize) -> Result<(), E> {
        self.check(
            ArchiveResource::SolverSteps,
            steps,
            self.limits.solver_steps,
        )
    }

    /// Adds the entries in this geometry payload to the archive total.
    fn geometry<E: Error>(&mut self, amount: usize) -> Result<(), E> {
        self.geometry_elements += amount;
        self.check(
            ArchiveResource::GeometryElements,
            self.geometry_elements,
            self.limits.geometry_elements,
        )
    }

    /// Adds the references in this topology payload to the archive total.
    fn topology<E: Error>(&mut self, amount: usize) -> Result<(), E> {
        self.topology_references += amount;
        self.check(
            ArchiveResource::TopologyReferences,
            self.topology_references,
            self.limits.topology_references,
        )
    }
}

/// A deserializable structural summary that can charge one record’s nested contents.
trait Record: DeserializeOwned {
    /// Checks this shape and charges its nested entries against the shared limits.
    fn admit<E: Error>(self, budget: &mut Budget<'_>) -> Result<(), E>;
}

impl Record for IgnoredAny {
    /// Completes a record whose outer entry is its only charge during this pass.
    fn admit<E: Error>(self, _: &mut Budget<'_>) -> Result<(), E> {
        Ok(())
    }
}

/// Streams one archive array and discards each summary after admission.
struct Records<'a, 'b, T>(
    /// Records all charges against the enclosing archive.
    &'a mut Budget<'b>,
    /// Each element is decoded using this record shape.
    PhantomData<T>,
);
/// Charges and checks one element of a streamed record array.
struct One<'a, 'b, T>(
    /// Records all charges against the enclosing archive.
    &'a mut Budget<'b>,
    /// Type of the structural summary decoded for the charged record.
    PhantomData<T>,
);

impl<'de, T: Record> DeserializeSeed<'de> for One<'_, '_, T> {
    /// Admission retains only the charges in the shared budget.
    type Value = ();
    /// Charges the entry before checking its structural summary.
    fn deserialize<D: Deserializer<'de>>(self, decoder: D) -> Result<(), D::Error> {
        // Charge before inspecting this record, including its ignored scalar payload.
        self.0.record()?;
        T::deserialize(decoder)?.admit(self.0)
    }
}

impl<'de, T: Record> DeserializeSeed<'de> for Records<'_, '_, T> {
    /// Streaming the array produces no retained collection.
    type Value = ();
    /// Requires a sequence of records of the chosen shape.
    fn deserialize<D: Deserializer<'de>>(self, decoder: D) -> Result<(), D::Error> {
        decoder.deserialize_seq(self)
    }
}

impl<'de, T: Record> Visitor<'de> for Records<'_, '_, T> {
    /// Each accepted element has already updated the shared budget.
    type Value = ();
    /// Describes the array type for Serde’s shape diagnostics.
    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("an array of archive records")
    }
    /// Admits entries in stream order until the sequence ends or a charge fails.
    fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<(), A::Error> {
        while seq
            .next_element_seed(One::<T>(self.0, PhantomData))?
            .is_some()
        {}
        Ok(())
    }
}

/// Recognized JSON keys for the archive envelope and its selected geometry graph.
#[derive(Deserialize)]
#[serde(field_identifier, rename_all = "snake_case")]
enum Field {
    /// Schema version in the outer archive object.
    Version,
    /// Object containing the selected geometry tables.
    Selection,
    /// Vertex records carrying point geometry.
    Vertices,
    /// Model-space curve records.
    Curves,
    /// Parameter-space curve records.
    Pcurves,
    /// Surface records, including control grids.
    Surfaces,
    /// Edge records charged once per entry.
    Edges,
    /// Oriented edge uses charged once per entry.
    EdgeUses,
    /// Wire records with edge-use references.
    Wires,
    /// Face records with boundary references.
    Faces,
    /// Arrays of face references.
    Shells,
    /// Solid records with shell references.
    Solids,
    /// Selected parameter definitions in dependency order.
    Parameters,
    /// Curves retained as point sources in the selection graph.
    PointSources,
    /// Parameter-space curves retained by selected geometry.
    PcurveSources,
    /// Polynomial definitions shared by selected geometry.
    PolynomialSources,
    /// Any other key, whose value this resource pass skips.
    #[serde(other)]
    Ignore,
}

/// Reads the format version and routes top-level arrays to their admission shapes.
struct Envelope<'a, 'b>(
    /// The metadata pass charges this budget. Version-only recovery skips all
    /// payloads, as does the first pass after reading an unsupported version.
    Option<&'a mut Budget<'b>>,
);
/// Streams the selected geometry tables into the enclosing archive budget.
struct Graph<'a, 'b>(
    /// Shared counts and depth information for this archive.
    &'a mut Budget<'b>,
);

impl Envelope<'_, '_> {
    /// Read exactly one JSON object. A positional array or trailing value
    /// cannot establish the schema, even when only checking the version.
    fn read(self, json: &str) -> serde_json::Result<u32> {
        let mut decoder = serde_json::Deserializer::from_str(json);
        decoder.disable_recursion_limit();
        let version = serde_stacker::Deserializer::new(&mut decoder).deserialize_map(self)?;
        decoder.end()?;
        Ok(version)
    }
}
impl<'de> DeserializeSeed<'de> for Graph<'_, '_> {
    /// Graph charges remain in the enclosing budget.
    type Value = ();
    /// Requires the selected geometry tables to be stored in an object.
    fn deserialize<D: Deserializer<'de>>(self, decoder: D) -> Result<(), D::Error> {
        decoder.deserialize_map(self)
    }
}
impl<'de> Visitor<'de> for Envelope<'_, '_> {
    /// Schema version used by the caller to select the archive format.
    type Value = u32;
    /// Describes the top-level object for Serde’s diagnostics.
    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("an archive object")
    }
    /// Reads exactly one version and streams recognized records. Once an unsupported
    /// version is known, skips later payloads for version diagnosis.
    fn visit_map<A: MapAccess<'de>>(mut self, mut map: A) -> Result<u32, A::Error> {
        let mut version = None;
        while let Some(field) = map.next_key::<Field>()? {
            match (field, self.0.as_deref_mut()) {
                (Field::Version, _) => {
                    if version.is_some() {
                        return Err(A::Error::duplicate_field("version"));
                    }
                    let found = map.next_value()?;
                    if found != FORMAT_VERSION {
                        self.0 = None;
                    }
                    version = Some(found);
                }
                (Field::Selection, Some(budget)) => map.next_value_seed(Graph(budget))?,
                (Field::Vertices, Some(budget)) => {
                    map.next_value_seed(Records::<Vertex>(budget, PhantomData))?
                }
                (Field::Edges | Field::EdgeUses, Some(budget)) => {
                    map.next_value_seed(Records::<IgnoredAny>(budget, PhantomData))?
                }
                (Field::Curves, Some(budget)) => {
                    map.next_value_seed(Records::<Curve>(budget, PhantomData))?
                }
                (Field::Pcurves, Some(budget)) => {
                    map.next_value_seed(Records::<Pcurve>(budget, PhantomData))?
                }
                (Field::Surfaces, Some(budget)) => {
                    map.next_value_seed(Records::<Surface>(budget, PhantomData))?
                }
                (Field::Wires, Some(budget)) => {
                    map.next_value_seed(Records::<Wire>(budget, PhantomData))?
                }
                (Field::Faces, Some(budget)) => {
                    map.next_value_seed(Records::<Face>(budget, PhantomData))?
                }
                (Field::Shells, Some(budget)) => {
                    map.next_value_seed(Records::<shapes::Count>(budget, PhantomData))?
                }
                (Field::Solids, Some(budget)) => {
                    map.next_value_seed(Records::<Solid>(budget, PhantomData))?
                }
                _ => {
                    map.next_value::<IgnoredAny>()?;
                }
            }
        }
        version.ok_or_else(|| A::Error::missing_field("version"))
    }
}
impl<'de> Visitor<'de> for Graph<'_, '_> {
    /// Successful admission leaves depth and count information in the budget.
    type Value = ();
    /// Names the selected graph when reporting an unexpected JSON type.
    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("a selected geometry graph")
    }
    /// Routes each known source table to its matching summary and skips unknown keys.
    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<(), A::Error> {
        while let Some(field) = map.next_key::<Field>()? {
            match field {
                Field::Parameters => {
                    map.next_value_seed(Records::<Selection>(self.0, PhantomData))?
                }
                Field::PointSources => {
                    map.next_value_seed(Records::<Curve>(self.0, PhantomData))?
                }
                Field::PcurveSources => {
                    map.next_value_seed(Records::<Pcurve>(self.0, PhantomData))?
                }
                Field::PolynomialSources => {
                    map.next_value_seed(Records::<shapes::PolynomialSource>(self.0, PhantomData))?
                }
                _ => {
                    map.next_value::<IgnoredAny>()?;
                }
            }
        }
        Ok(())
    }
}
