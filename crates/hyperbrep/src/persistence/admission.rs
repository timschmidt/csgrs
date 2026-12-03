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
/// scalar decoding. On a structural error, an independently readable unsupported
/// version takes precedence. A successful pass must consume the entire document.
pub(super) fn check_records(json: &str, limits: &ArchiveLimits) -> Result<(), PersistenceError> {
    let mut budget = Budget {
        limits,
        records: 0,
        dependency_depths: Vec::new(),
        geometry_elements: 0,
        topology_references: 0,
        exceeded: None,
    };
    let mut decoder = serde_json::Deserializer::from_str(json);
    decoder.disable_recursion_limit();
    let result = Envelope(&mut budget).deserialize(serde_stacker::Deserializer::new(&mut decoder));
    let version = match result {
        Ok(version) => version,
        Err(error) => {
            // A record may precede `version` and belong to an unsupported schema.
            // Only on failure, diagnose the envelope independently; the admitted
            // path reads version and structure together in one pass.
            /// Reads the version independently when field order exposed a record error first.
            #[derive(Deserialize)]
            struct Header {
                /// Schema identifier used to classify the failed admission.
                version: u32,
            }
            let mut header = serde_json::Deserializer::from_str(json);
            header.disable_recursion_limit();
            if let Ok(header) = Header::deserialize(serde_stacker::Deserializer::new(&mut header))
                && header.version != FORMAT_VERSION
            {
                return Err(PersistenceError::UnsupportedVersion(header.version));
            }
            return Err(match budget.exceeded {
                Some(exceeded) => PersistenceError::ResourceLimit(exceeded),
                None => PersistenceError::Json(error.to_string()),
            });
        }
    };
    if version != FORMAT_VERSION {
        return Err(PersistenceError::UnsupportedVersion(version));
    }
    decoder
        .end()
        .map_err(|e| PersistenceError::Json(e.to_string()))
}

/// State shared by every visited record during one archive admission.
struct Budget<'a> {
    /// Caller limits for this decoding attempt.
    limits: &'a ArchiveLimits,
    /// Longest dependency chain for each previously admitted selected definition, in archive order.
    dependency_depths: Vec<usize>,
    /// Total top-level and selected-graph records visited so far.
    records: usize,
    /// Cumulative geometry entries charged by the individual record shapes.
    geometry_elements: usize,
    /// Cumulative topology references charged by the individual record shapes.
    topology_references: usize,
    /// Carries the exceeded limit and observed count through Serde's error channel.
    exceeded: Option<ArchiveLimitExceeded>,
}

impl Budget<'_> {
    /// Records a typed limit failure when the observed value exceeds the inclusive cap.
    /// Cumulative counts are bounded by distinct entries in the borrowed JSON.
    fn check<E: Error>(
        &mut self,
        resource: ArchiveResource,
        observed: usize,
        limit: usize,
    ) -> Result<(), E> {
        if observed > limit {
            self.exceeded = Some(ArchiveLimitExceeded {
                resource,
                observed,
                limit,
            });
            Err(E::custom("archive record resource limit exceeded"))
        } else {
            Ok(())
        }
    }

    /// Charges one array entry before its payload is inspected.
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
    /// Shared counts and depth information for this archive.
    &'a mut Budget<'b>,
);
/// Streams the selected geometry tables into the enclosing archive budget.
struct Graph<'a, 'b>(
    /// Shared counts and depth information for this archive.
    &'a mut Budget<'b>,
);

impl<'de> DeserializeSeed<'de> for Envelope<'_, '_> {
    /// Schema version read alongside the resource counts.
    type Value = u32;
    /// Requires the outer archive to be a JSON object.
    fn deserialize<D: Deserializer<'de>>(self, decoder: D) -> Result<u32, D::Error> {
        decoder.deserialize_map(self)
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
    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<u32, A::Error> {
        let mut version = None;
        while let Some(field) = map.next_key::<Field>()? {
            match field {
                Field::Version => {
                    if version.is_some() {
                        return Err(A::Error::duplicate_field("version"));
                    }
                    version = Some(map.next_value()?);
                }
                _ if version.is_some_and(|version| version != FORMAT_VERSION) => {
                    map.next_value::<IgnoredAny>()?;
                }
                Field::Selection => map.next_value_seed(Graph(self.0))?,
                Field::Vertices => map.next_value_seed(Records::<Vertex>(self.0, PhantomData))?,
                Field::Edges | Field::EdgeUses => {
                    map.next_value_seed(Records::<IgnoredAny>(self.0, PhantomData))?
                }
                Field::Curves => map.next_value_seed(Records::<Curve>(self.0, PhantomData))?,
                Field::Pcurves => map.next_value_seed(Records::<Pcurve>(self.0, PhantomData))?,
                Field::Surfaces => map.next_value_seed(Records::<Surface>(self.0, PhantomData))?,
                Field::Wires => map.next_value_seed(Records::<Wire>(self.0, PhantomData))?,
                Field::Faces => map.next_value_seed(Records::<Face>(self.0, PhantomData))?,
                Field::Shells => {
                    map.next_value_seed(Records::<shapes::Count>(self.0, PhantomData))?
                }
                Field::Solids => map.next_value_seed(Records::<Solid>(self.0, PhantomData))?,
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
