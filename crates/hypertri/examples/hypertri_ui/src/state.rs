//! Convert between live editors and the version-one URL schema. Only input data and
//! display controls are persisted. Reopening the link runs triangulation again.

use super::*;

/// Version-one input snapshot sufficient to reconstruct all four editors and their display controls.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub(super) struct MainAppState {
    /// Select the wire schema checked before installing any editor.
    version: u8,
    /// Tab to display immediately after replay.
    active: Scene,
    /// Saved editable polygon and its reset preset.
    polygon: PolygonSceneState,
    /// Saved Delaunay sites and their reset preset.
    points: PointSceneState,
    /// Saved constrained input and its reset preset.
    constraints: ConstraintSceneState,
    /// Options for rerunning the built-in comparison.
    compare: CompareSceneState,
    /// Visibility of each plot layer after replay.
    view: ViewOptions,
}

/// Retain edited rings independently of the preset used by Reset.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct PolygonSceneState {
    /// Preset used for subsequent polygon resets.
    case: PolygonCase,
    /// Actual edited rings passed to ear cutting on replay.
    input: PolygonInput,
}

/// Preserve the exact binary64 inputs used to reconstruct the point editor.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct PointSceneState {
    /// Distribution selected for subsequent resets.
    case: PointCase,
    /// Sites in their original index order, including pointer edits.
    points: Vec<[f64; 2]>,
}

/// Keep the selected reset graph and the edited constrained input.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct ConstraintSceneState {
    /// Preset to use if the restored graph is reset.
    case: ConstraintCase,
    /// Current graph, including added sites.
    input: ConstraintInputState,
}

/// Persist the query used to recompute the runtime comparison.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct CompareSceneState {
    /// Requested quality policy for automatic triangulation.
    quality: QualityPolicyState,
}

/// Stable version-one names for the runtime selector's quality requests.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
enum QualityPolicyState {
    /// Request the boundary-preserving policy.
    PreserveBoundary,
    /// Request the Delaunay-preferred policy.
    PreferDelaunay,
}

/// Wire representation of the editable segment graph.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct ConstraintInputState {
    /// Finite binary64 positions addressed by segment endpoint indices.
    points: Vec<[f64; 2]>,
    /// Segments in submission order, with endpoints in the saved site array.
    constraints: Vec<ConstraintState>,
}

/// A saved segment referencing two different site indices.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
struct ConstraintState {
    /// Index of the first endpoint.
    from: usize,
    /// Index of the second endpoint.
    to: usize,
}

/// Maximum number of sites or concatenated polygon vertices per saved editor.
const MAX_SHARED_POINTS: usize = 16_384;
/// Maximum number of indexed segments in the saved constraint editor.
const MAX_SHARED_CONSTRAINTS: usize = 32_768;

/// Require bounded finite vertices and increasing ring starts defining at least three vertices per ring.
fn validate_polygon_input(input: &PolygonInput, label: &str) -> Result<(), String> {
    validate_points(&input.vertices, 3, label)?;
    if input.holes.len() >= input.vertices.len() {
        return Err(format!("{label} has too many hole starts"));
    }

    let mut previous = 0usize;
    for (index, &hole) in input.holes.iter().enumerate() {
        if hole == 0 || hole >= input.vertices.len() {
            return Err(format!(
                "{label} hole start {index} is outside the vertex range"
            ));
        }
        if hole <= previous {
            return Err(format!("{label} hole starts must be strictly increasing"));
        }
        if hole - previous < 3 {
            return Err(format!(
                "{label} ring {index} needs at least three vertices"
            ));
        }
        previous = hole;
    }

    if input.vertices.len() - previous < 3 {
        return Err(format!("{label} final ring needs at least three vertices"));
    }
    Ok(())
}

/// Bound the graph and require distinct, existing endpoint indices for each segment.
fn validate_constraint_input(input: &ConstraintInputState, label: &str) -> Result<(), String> {
    validate_points(&input.points, 2, label)?;
    if input.constraints.len() > MAX_SHARED_CONSTRAINTS {
        return Err(format!(
            "{label} has {} constraints; the shared-state limit is {MAX_SHARED_CONSTRAINTS}",
            input.constraints.len()
        ));
    }
    for (index, constraint) in input.constraints.iter().enumerate() {
        if constraint.from >= input.points.len() || constraint.to >= input.points.len() {
            return Err(format!(
                "{label} constraint {index} references a missing point"
            ));
        }
        if constraint.from == constraint.to {
            return Err(format!(
                "{label} constraint {index} has identical endpoints"
            ));
        }
    }
    Ok(())
}

/// Require finite coordinates and a count between the scene minimum and the shared limit, inclusive.
fn validate_points(points: &[[f64; 2]], min_count: usize, label: &str) -> Result<(), String> {
    if points.len() < min_count {
        return Err(format!("{label} needs at least {min_count} point(s)"));
    }
    if points.len() > MAX_SHARED_POINTS {
        return Err(format!(
            "{label} has {} points; the shared-state limit is {MAX_SHARED_POINTS}",
            points.len()
        ));
    }
    for (index, point) in points.iter().enumerate() {
        if !point[0].is_finite() || !point[1].is_finite() {
            return Err(format!(
                "{label} point {index} must have finite coordinates"
            ));
        }
    }
    Ok(())
}

impl QualityPolicyState {
    /// Map the kernel quality request to its stable version-one variant name.
    fn from_quality(quality: QualityPolicy) -> Self {
        match quality {
            QualityPolicy::PreserveBoundary => Self::PreserveBoundary,
            QualityPolicy::PreferDelaunay => Self::PreferDelaunay,
        }
    }

    /// Restore the quality request used when recomputing the runtime overlay.
    fn into_quality(self) -> QualityPolicy {
        match self {
            Self::PreserveBoundary => QualityPolicy::PreserveBoundary,
            Self::PreferDelaunay => QualityPolicy::PreferDelaunay,
        }
    }
}

impl ConstraintInput {
    /// Copy live sites and segment indices into the wire record without reordering.
    fn state(&self) -> ConstraintInputState {
        ConstraintInputState {
            points: self.points.clone(),
            constraints: self
                .constraints
                .iter()
                .map(|constraint| ConstraintState {
                    from: constraint.from,
                    to: constraint.to,
                })
                .collect(),
        }
    }

    /// Restore indexed segments after their references have been checked.
    fn from_state(state: ConstraintInputState) -> Self {
        Self {
            points: state.points,
            constraints: state
                .constraints
                .into_iter()
                .map(|constraint| Constraint::new(constraint.from, constraint.to))
                .collect(),
        }
    }
}

impl MainAppState {
    /// Check the schema version and all input editors before publication or installation. Geometry is checked on use.
    fn validate(&self) -> Result<(), String> {
        if self.version != 1 {
            return Err(format!("unsupported state version {}", self.version));
        }
        validate_polygon_input(&self.polygon.input, "polygon scene")?;
        validate_points(&self.points.points, 3, "point scene")?;
        validate_constraint_input(&self.constraints.input, "constraint scene")
    }
}

impl MainApp {
    /// Return the decoded browser scene, absence of a state parameter, or the retrieval or validation error.
    #[cfg(target_arch = "wasm32")]
    pub(super) fn load_shared() -> Result<Option<Self>, String> {
        crate::share::load_from_location()?
            .map(Self::from_state)
            .transpose()
    }

    /// Install validated inputs and clear drag selections and the previous share message.
    fn from_state(state: MainAppState) -> Result<Self, String> {
        state.validate()?;
        Ok(Self {
            active: state.active,
            view: state.view,
            polygon: PolygonScene {
                case: state.polygon.case,
                input: state.polygon.input,
                drag: None,
            },
            points: PointScene {
                case: state.points.case,
                points: state.points.points,
                drag: None,
            },
            constraints: ConstraintScene {
                case: state.constraints.case,
                input: ConstraintInput::from_state(state.constraints.input),
                drag: None,
            },
            compare: CompareScene {
                quality: state.compare.quality.into_quality(),
            },
            #[cfg(target_arch = "wasm32")]
            share_status: None,
        })
    }

    /// Capture all tabs and reject inputs that the version-one reader would refuse.
    pub(super) fn state(&self) -> Result<MainAppState, String> {
        let state = MainAppState {
            version: 1,
            active: self.active,
            view: self.view.clone(),
            polygon: PolygonSceneState {
                case: self.polygon.case,
                input: self.polygon.input.clone(),
            },
            points: PointSceneState {
                case: self.points.case,
                points: self.points.points.clone(),
            },
            constraints: ConstraintSceneState {
                case: self.constraints.case,
                input: self.constraints.input.state(),
            },
            compare: CompareSceneState {
                quality: QualityPolicyState::from_quality(self.compare.quality),
            },
        };
        state.validate()?;
        Ok(state)
    }
}

/// Verify version-one link compatibility, structural validation and downstream geometry.
#[cfg(test)]
mod tests {
    use super::*;

    /// Outgoing editor state must meet the same structural limits as an incoming link.
    #[test]
    fn over_limit_editor_cannot_publish_an_unloadable_scene() {
        let mut app = MainApp::default();
        app.points.points.resize(MAX_SHARED_POINTS + 1, [1.0, 2.0]);
        assert!(app.state().is_err());
    }

    /// Replay a version-one link written by f27ba9730 and consume the recovered sites.
    #[test]
    fn historical_link_triangulates_three_distinct_sites() {
        let payload = include_str!("../tests/fixtures/v1-adjacent-sites.txt").trim_end();
        let app = MainApp::from_state(crate::share::decode_state(payload).unwrap()).unwrap();
        let x = 51.248178375505404_f64;
        assert_eq!(app.active, Scene::Points);
        assert_eq!(
            app.points
                .points
                .iter()
                .map(|p| p.map(f64::to_bits))
                .collect::<Vec<_>>(),
            [[x, -0.0], [x.next_up(), 0.0], [x, 1.0]].map(|p| p.map(f64::to_bits))
        );
        let outcome = hypertri::f64::delaunay(&APPROX, &app.points.points).unwrap();
        assert_eq!(outcome.certainty, TriangulationCertainty::Certified);
        let triangles = outcome.value.triangles();
        assert_eq!(triangles.len(), 1);
        assert!(matches!(triangles[0], [0, 1, 2] | [1, 2, 0] | [2, 0, 1]));
    }

    /// Round-trip edited active and inactive tabs, display switches and signed zero.
    #[test]
    fn app_state_round_trips_through_share_encoding() {
        let mut app = MainApp {
            active: Scene::Points,
            ..MainApp::default()
        };
        app.polygon.insert_vertex([0.125, -0.25]);
        app.points.points[0] = [51.248178375505404_f64, -0.0];
        app.constraints.input = ConstraintCase::Crossing.input();
        app.compare.quality = QualityPolicy::PreferDelaunay;
        app.view.show_indices = true;
        let encoded = crate::share::encode_state(&app.state().unwrap()).unwrap();
        let decoded = crate::share::decode_state::<MainAppState>(&encoded).unwrap();
        let restored = MainApp::from_state(decoded).unwrap();

        assert_eq!(
            serde_json::to_string(&restored.state().unwrap()).unwrap(),
            serde_json::to_string(&app.state().unwrap()).unwrap()
        );
        assert_eq!(restored.active, app.active);
        assert_eq!(restored.view.show_triangles, app.view.show_triangles);
        assert_eq!(
            restored.polygon.input.vertices.len(),
            app.polygon.input.vertices.len()
        );
        assert_eq!(restored.points.points.len(), app.points.points.len());
        assert_eq!(
            restored.constraints.input.constraints.len(),
            app.constraints.input.constraints.len()
        );
    }

    /// Reject a hole start beyond the end of the concatenated ring vertices.
    #[test]
    fn app_state_rejects_invalid_polygon_holes() {
        let mut state = MainApp::default().state().unwrap();
        state.polygon.input.holes = vec![state.polygon.input.vertices.len() + 1];

        assert!(MainApp::from_state(state).is_err());
    }

    /// Reject a segment referencing a site just past the end of the input.
    #[test]
    fn app_state_rejects_constraints_with_missing_vertices() {
        let mut state = MainApp::default().state().unwrap();
        state.constraints.input.constraints[0].to = state.constraints.input.points.len();

        assert!(MainApp::from_state(state).is_err());
    }
}
