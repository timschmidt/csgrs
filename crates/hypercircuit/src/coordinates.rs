//! Exact manufacturing coordinate, orientation, and transform contracts.

use hyperreal::Real;

/// Length unit declared at an external manufacturing boundary.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LengthUnit {
    /// Each length unit represents one millimetre.
    Millimeter,
    /// Each length unit represents one inch.
    Inch,
}

impl LengthUnit {
    /// Exact millimetres per unit. One international inch is 127/5 millimetres.
    pub(crate) fn millimeter_factor(self) -> Real {
        match self {
            Self::Millimeter => Real::one(),
            Self::Inch => (Real::from(127) / Real::from(5)).expect("nonzero constant denominator"),
        }
    }
}

/// Positive direction of one named axis.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AxisDirection {
    /// Increasing coordinates follow the positive native axis.
    Positive,
    /// Increasing coordinates follow the negative native axis.
    Negative,
}

/// Coordinate-system handedness.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Handedness {
    /// Both axes have the same direction sign relative to the native axes.
    RightHanded,
    /// Exactly one axis is reversed relative to the native axes.
    LeftHanded,
}

/// Sign convention for reported rotations.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RotationConvention {
    /// Positive reported angles turn counterclockwise.
    CounterClockwisePositive,
    /// Positive reported angles turn clockwise.
    ClockwisePositive,
}

/// Physical view used to interpret side and mirroring.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ViewConvention {
    /// Interpret board orientation from the top face.
    TopLookingDown,
    /// Interpret board orientation from the bottom face.
    BottomLookingUp,
}

/// Complete two-dimensional manufacturing coordinate convention.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CoordinateFrame2 {
    /// Nonblank name recorded with manufacturing data.
    pub id: String,
    /// Declared length unit for coordinates expressed in this frame.
    pub unit: LengthUnit,
    /// Sign of the horizontal axis relative to the native frame.
    pub x_direction: AxisDirection,
    /// Sign of the vertical axis relative to the native frame.
    pub y_direction: AxisDirection,
    /// Orientation implied by the two axis signs.
    pub handedness: Handedness,
    /// Sign convention for reported rotation angles.
    pub rotation: RotationConvention,
    /// Physical side from which the coordinates are viewed.
    pub view: ViewConvention,
}

impl CoordinateFrame2 {
    /// Opinionated native board frame used when a caller supplies no convention.
    pub fn board_default() -> Self {
        Self {
            id: "board-native".into(),
            unit: LengthUnit::Millimeter,
            x_direction: AxisDirection::Positive,
            y_direction: AxisDirection::Positive,
            handedness: Handedness::RightHanded,
            rotation: RotationConvention::CounterClockwisePositive,
            view: ViewConvention::TopLookingDown,
        }
    }

    /// Opinionated native panel frame used for panelized release artifacts.
    pub fn panel_default() -> Self {
        Self {
            id: "panel-native".into(),
            ..Self::board_default()
        }
    }

    /// Require a nonblank name and handedness consistent with the two axis signs.
    pub fn validate(&self) -> Result<(), CoordinateTransformError> {
        if self.id.trim().is_empty() {
            return Err(CoordinateTransformError::EmptyFrameId);
        }
        let derived = if self.x_direction == self.y_direction {
            Handedness::RightHanded
        } else {
            Handedness::LeftHanded
        };
        if derived != self.handedness {
            return Err(CoordinateTransformError::ContradictoryHandedness);
        }
        Ok(())
    }
}

/// Counterclockwise rotation of an exact manufacturing point, represented on the wire as a byte.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[cfg_attr(feature = "interchange", serde(try_from = "u8", into = "u8"))]
#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(u8)]
enum QuarterTurns {
    /// Keep the local axes.
    Zero = 0,
    /// Map (x, y) to (-y, x).
    One = 1,
    /// Reverse both axes.
    Two = 2,
    /// Map (x, y) to (y, -x).
    Three = 3,
}

impl TryFrom<u8> for QuarterTurns {
    /// Carries the rejected count outside the cardinal domain.
    type Error = CoordinateTransformError;

    /// Admit exactly the four canonical quarter-turn counts.
    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Zero),
            1 => Ok(Self::One),
            2 => Ok(Self::Two),
            3 => Ok(Self::Three),
            _ => Err(CoordinateTransformError::InvalidQuarterTurns(value)),
        }
    }
}

impl From<QuarterTurns> for u8 {
    /// Preserve the historical wire value for each cardinal angle.
    fn from(value: QuarterTurns) -> Self {
        value as u8
    }
}

/// Exact rigid transform with optional reflection and cardinal rotation.
/// Construction and native decoding require zero through three quarter turns.
/// Coordinates are already in the common length unit used by the caller.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct RigidTransform2 {
    /// Translation in the destination frame's declared unit.
    pub translation: [Real; 2],
    /// Counter-clockwise cardinal quarter turns, restricted to `0..=3`.
    quarter_turns: QuarterTurns,
    /// Reflect local X before rotation.
    pub mirror_x: bool,
}

impl Default for RigidTransform2 {
    /// Identity transform with zero translation and no reflection.
    fn default() -> Self {
        Self {
            translation: [Real::zero(), Real::zero()],
            quarter_turns: QuarterTurns::Zero,
            mirror_x: false,
        }
    }
}

impl RigidTransform2 {
    /// Constructs a validated exact cardinal transform.
    pub fn new(
        translation: [Real; 2],
        quarter_turns: u8,
        mirror_x: bool,
    ) -> Result<Self, CoordinateTransformError> {
        Ok(Self {
            translation,
            quarter_turns: quarter_turns.try_into()?,
            mirror_x,
        })
    }

    /// Return the canonical counterclockwise rotation count in `0..=3`.
    pub fn quarter_turns(&self) -> u8 {
        self.quarter_turns.into()
    }

    /// Negate local X if mirrored, rotate by the selected quarter turns, then add translation.
    pub fn apply(&self, point: [Real; 2]) -> [Real; 2] {
        let [x, y] = self.orient(point);
        [
            x + self.translation[0].clone(),
            y + self.translation[1].clone(),
        ]
    }

    /// Apply the linear part alone, including reflection. The images of the two unit
    /// axes are the columns of the exact matrix used to transform an entire region.
    pub(crate) fn orient(&self, point: [Real; 2]) -> [Real; 2] {
        let [mut x, y] = point;
        if self.mirror_x {
            x = -x;
        }
        match self.quarter_turns {
            QuarterTurns::Zero => [x, y],
            QuarterTurns::One => [-y, x],
            QuarterTurns::Two => [-x, -y],
            QuarterTurns::Three => [y, -x],
        }
    }
}

/// Compose exact counterclockwise placement angles in the native board axes.
/// Reflecting local X before the parent rotation reverses the child's signed turn.
/// Degree values retain their winding and need no trigonometry or normalization.
pub(crate) fn compose_placement_angle(parent: &Real, mirror_x: bool, child: &Real) -> Real {
    if mirror_x {
        parent - child
    } else {
        parent + child
    }
}

/// Identity-preserving mapping from one panel child to board coordinates.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct PanelToBoardTransform {
    /// Identity of the panel child to which the mapping applies.
    pub child_id: String,
    /// Coordinate convention on the board side of the mapping.
    pub board_frame: CoordinateFrame2,
    /// Coordinate convention on the panel side of the mapping.
    pub panel_frame: CoordinateFrame2,
    /// Declared rigid map. Applying it uses the exact stored translation and cardinal orientation.
    pub transform: RigidTransform2,
}

/// Invalid coordinate convention or exact transform.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CoordinateTransformError {
    /// The frame identifier is empty after trimming whitespace.
    EmptyFrameId,
    /// The two axis directions imply a different handedness.
    ContradictoryHandedness,
    /// The rotation count is outside the inclusive interval zero through three.
    InvalidQuarterTurns(
        /// Original count from the constructor or wire.
        u8,
    ),
}

impl std::fmt::Display for CoordinateTransformError {
    /// Identify the inconsistent frame declaration or the rejected rotation count.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::EmptyFrameId => f.write_str("coordinate frame ID is empty"),
            Self::ContradictoryHandedness => {
                f.write_str("coordinate frame handedness disagrees with the axis directions")
            }
            Self::InvalidQuarterTurns(value) => {
                write!(f, "quarter turns must be in 0..=3, got {value}")
            }
        }
    }
}

impl std::error::Error for CoordinateTransformError {}

#[cfg(test)]
/// Coordinate convention, exact point image and interchange regression tests.
mod tests {
    use super::*;

    /// Every encodable cardinal angle round-trips. The wire reader enforces the constructor's domain.
    #[cfg(feature = "interchange")]
    #[test]
    fn wire_rotation_matches_the_constructor_domain() {
        for turns in 0..=u8::MAX {
            let input = RigidTransform2::new([Real::from(2), Real::from(3)], 0, true).unwrap();
            let mut wire = serde_json::to_value(&input).unwrap();
            wire["quarter_turns"] = turns.into();
            let decoded = serde_json::from_value::<RigidTransform2>(wire.clone());
            match RigidTransform2::new(input.translation, turns, true) {
                Ok(expected) => {
                    let decoded = decoded.unwrap();
                    assert_eq!(serde_json::to_value(&decoded).unwrap(), wire);
                    assert_eq!(decoded.quarter_turns(), turns);
                    assert_eq!(decoded, expected);
                }
                Err(CoordinateTransformError::InvalidQuarterTurns(value)) => {
                    assert_eq!(value, turns);
                    assert!(decoded.is_err(), "wire accepted {turns} quarter turns");
                }
                Err(error) => panic!("unexpected rotation error {error:?}"),
            }
        }
    }

    /// Check all four exact cardinal images and reflection before rotation and translation.
    #[test]
    fn cardinal_and_mirrored_transforms_remain_exact() {
        let point = [Real::from(2), Real::from(3)];
        let expected = [
            [Real::from(2), Real::from(3)],
            [Real::from(-3), Real::from(2)],
            [Real::from(-2), Real::from(-3)],
            [Real::from(3), Real::from(-2)],
        ];
        for (quarter_turns, expected) in expected.into_iter().enumerate() {
            let transform =
                RigidTransform2::new([Real::zero(), Real::zero()], quarter_turns as u8, false)
                    .unwrap();
            assert_eq!(transform.apply(point.clone()), expected);
        }
        let mirrored = RigidTransform2::new([Real::from(10), Real::from(20)], 1, true).unwrap();
        assert_eq!(mirrored.apply(point), [Real::from(7), Real::from(18)]);
    }

    /// Require the native frame to validate and reject reversing one axis without updating handedness.
    #[test]
    fn default_frame_is_valid_and_contradictions_fail_loudly() {
        CoordinateFrame2::board_default().validate().unwrap();
        let mut invalid = CoordinateFrame2::board_default();
        invalid.y_direction = AxisDirection::Negative;
        assert_eq!(
            invalid.validate(),
            Err(CoordinateTransformError::ContradictoryHandedness)
        );
    }
}
