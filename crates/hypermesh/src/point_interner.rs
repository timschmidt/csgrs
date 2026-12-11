//! Operation-local indices for exact and policy-compared mesh coordinates.
//! The caller retains the point vector in insertion order. A rational storage
//! key refers to live immutable coordinates in that vector. Equal rationals
//! with independent storage are found by value. General coordinates use
//! certified boxes to exclude candidates before the policy equality decision.
//! Checked reservations cover the index tables. Scalar evaluation and total
//! working memory have separate costs.

use std::collections::HashMap;
use std::hash::{Hash, Hasher};

use hyperlattice::{Point3, Rational, Real};

use crate::context::DecisionContext;
use crate::error::{HypermeshError, HypermeshResult, reserve_more};
use crate::storage_hash::{StorageHashMap, StorageIdentityHasher, reserve_entries};

/// Binary precision requested for the unscaled computable basis of each coordinate enclosure.
const BROAD_PHASE_PRECISION: i32 = -20;
/// Number of integer grid cells per coordinate unit on each axis.
const CELLS_PER_UNIT: i64 = 256;
/// Maximum number of grid memberships for one point. Larger boxes use the unbucketed list.
const MAX_CELLS_PER_POINT: u64 = 64;
/// Public diagnostic label for a refused index reservation or unaddressable table.
const OPERATION: &str = "point interning";

/// Inclusive rational lower and upper bounds for x, y and z, respectively.
type CertifiedPointInterval = [[Rational; 2]; 3];
/// Inclusive integer cell ranges on the three axes of an indexable enclosure.
type CertifiedPointCells = [[i64; 2]; 3];

/// Borrow exact coordinates in the same order for hashing, interval bounds and equality.
pub(crate) trait PointCoordinates {
    /// Expose x, y and z for the lifetime of the point borrow.
    fn coordinates(&self) -> [&Real; 3];

    /// Whether each coordinate exposes its stored rational value without a policy decision.
    fn has_exact_rational_coordinates(&self) -> bool {
        self.coordinates()
            .into_iter()
            .all(|coordinate| coordinate.exact_rational_ref().is_some())
    }
}

impl PointCoordinates for Point3 {
    /// Borrow the native Cartesian coordinates without conversion.
    fn coordinates(&self) -> [&Real; 3] {
        [&self.x, &self.y, &self.z]
    }
}

impl<T> PointCoordinates for &T
where
    T: PointCoordinates + ?Sized,
{
    /// Forward the borrow without cloning coordinates or changing their order.
    fn coordinates(&self) -> [&Real; 3] {
        (*self).coordinates()
    }
}

/// Two routes into the exact-rational lookup tables for one point.
struct ExactPointProfile {
    /// Addresses of the retained immutable rational payloads in coordinate order.
    storage: [usize; 3],
    /// Hash of the rational values. Matching fingerprints require exact equality checks.
    fingerprint: u64,
}

/// Assign compact indices into a caller-owned point vector that grows only through this interner.
/// The caller must keep existing coordinates and their order intact. Explicit construction names
/// are trusted to denote the same point throughout the operation.
pub(crate) struct PointInterner<I> {
    /// Use the rational tables without maintaining a spatial grid until promotion succeeds.
    exact_only: bool,
    /// First index observed for this triple of rational storage identities.
    exact_storage: StorageHashMap<[usize; 3], usize>,
    /// Most recent exact index per fingerprint, including hash collisions.
    exact_heads: StorageHashMap<u64, usize>,
    /// Link to the previous row with this fingerprint, or no link for an unindexed row.
    next_exact: Vec<Option<usize>>,
    /// One optional certified box per point after promotion to general lookup.
    intervals: Vec<Option<CertifiedPointInterval>>,
    /// Point indices whose closed coordinate boxes meet each grid cell.
    cells: StorageHashMap<[i64; 3], Vec<usize>>,
    /// General candidates without a bounded addressable cell range.
    unbucketed: Vec<usize>,
    /// Trusted construction names mapped to point indices when name retention is enabled.
    identities: Option<HashMap<I, usize>>,
    /// Name supplied at insertion, used to reject incompatible named candidates.
    point_identities: Option<Vec<Option<I>>>,
    /// Reusable list of candidate point indices for one general equality search.
    candidates: Vec<usize>,
    /// Last search epoch in which each general point was enqueued.
    candidate_marks: Vec<u32>,
    /// Current deduplication epoch. On wrap, clear all marks and restart at one.
    candidate_epoch: u32,
}

impl<I> PointInterner<I>
where
    I: Clone + Eq + Hash,
{
    /// Create an empty identity-free rational index for an intersection arena.
    pub(crate) fn new_exact_unreserved() -> Self {
        Self::new_unreserved(true, false)
    }

    /// Reserve the selected lookup tables for the expected number of points. The caller
    /// allocates its own point vector. A refused reservation returns a native storage error.
    pub(crate) fn try_with_capacity(
        capacity: usize,
        exact_only: bool,
        retain_identities: bool,
    ) -> HypermeshResult<Self> {
        let mut interner = Self::new_unreserved(exact_only, retain_identities);
        interner.reserve_base(capacity)?;
        Ok(interner)
    }

    /// Choose lookup mode and optional name tables without allocating point rows.
    fn new_unreserved(exact_only: bool, retain_identities: bool) -> Self {
        Self {
            exact_only,
            exact_storage: StorageHashMap::default(),
            exact_heads: StorageHashMap::default(),
            next_exact: Vec::new(),
            intervals: Vec::new(),
            cells: StorageHashMap::default(),
            unbucketed: Vec::new(),
            identities: retain_identities.then(HashMap::new),
            point_identities: retain_identities.then(Vec::new),
            candidates: Vec::new(),
            candidate_marks: Vec::new(),
            candidate_epoch: 0,
        }
    }

    /// Look up a borrowed point and clone it only when a new row is needed.
    #[inline]
    pub(crate) fn intern_cloned<P>(
        &mut self,
        decisions: &DecisionContext,
        points: &mut Vec<P>,
        point: &P,
        identity: Option<I>,
    ) -> HypermeshResult<usize>
    where
        P: Clone + PointCoordinates,
    {
        self.intern_with(decisions, points, point, identity, || point.clone())
    }

    /// Return the index of a matching point or move the input into a new row.
    /// A non-rational coordinate promotes the retained prefix before numeric lookup.
    #[inline]
    pub(crate) fn intern_owned<P>(
        &mut self,
        decisions: &DecisionContext,
        points: &mut Vec<P>,
        point: P,
        identity: Option<I>,
    ) -> HypermeshResult<usize>
    where
        P: PointCoordinates,
    {
        if self.exact_only && identity.is_none() && point.has_exact_rational_coordinates() {
            return Ok(match self.find_exact(points, &point) {
                Some(index) => index,
                None => self.insert_exact(points, point)?,
            });
        }
        if self.exact_only && !point.has_exact_rational_coordinates() {
            self.promote_to_general(points)?;
        }
        if let Some(index) = self.find(decisions, points, &point, identity.as_ref())? {
            self.record_identity(identity, index)?;
            return Ok(index);
        }
        self.insert(points, point, identity)
    }

    /// Interns one exact-rational point pair as a single transaction.
    ///
    /// If either point is not exact rational, both are appended without a new
    /// equality decision. All fallible reservations precede mutation, so an
    /// allocation failure cannot leave a single endpoint behind.
    pub(crate) fn intern_exact_pair_or_append<P>(
        &mut self,
        points: &mut Vec<P>,
        pair: [P; 2],
    ) -> HypermeshResult<[usize; 2]>
    where
        P: PointCoordinates,
    {
        debug_assert!(self.exact_only);
        debug_assert!(self.identities.is_none());
        let [first, second] = pair;
        if first.has_exact_rational_coordinates() && second.has_exact_rational_coordinates() {
            reserve_more(points, 2, OPERATION)?;
            reserve_more(&mut self.next_exact, 2, OPERATION)?;
            reserve_entries(&mut self.exact_storage, 2, OPERATION)?;
            reserve_entries(&mut self.exact_heads, 2, OPERATION)?;
            let first = self.intern_exact_prepared(points, first);
            let second = self.intern_exact_prepared(points, second);
            return Ok([first, second]);
        }

        reserve_more(points, 2, OPERATION)?;
        reserve_more(&mut self.next_exact, 2, OPERATION)?;
        let first_index = points.len();
        points.push(first);
        self.next_exact.push(None);
        let second_index = points.len();
        points.push(second);
        self.next_exact.push(None);
        Ok([first_index, second_index])
    }

    /// Interns one exact-rational point or appends one general `Real` point.
    ///
    /// Exact-only intersection arenas do not introduce a policy-sensitive
    /// equality decision for symbolic points. This mirrors the pair operation
    /// above while avoiding a duplicate symbolic point solely to represent an
    /// isolated intersection event.
    pub(crate) fn intern_exact_or_append<P>(
        &mut self,
        points: &mut Vec<P>,
        point: P,
    ) -> HypermeshResult<usize>
    where
        P: PointCoordinates,
    {
        debug_assert!(self.exact_only);
        debug_assert!(self.identities.is_none());
        if point.has_exact_rational_coordinates() {
            reserve_more(points, 1, OPERATION)?;
            reserve_more(&mut self.next_exact, 1, OPERATION)?;
            reserve_entries(&mut self.exact_storage, 1, OPERATION)?;
            reserve_entries(&mut self.exact_heads, 1, OPERATION)?;
            return Ok(self.intern_exact_prepared(points, point));
        }

        reserve_more(points, 1, OPERATION)?;
        reserve_more(&mut self.next_exact, 1, OPERATION)?;
        let index = points.len();
        points.push(point);
        self.next_exact.push(None);
        Ok(index)
    }

    /// Search using a borrowed coordinate view. On a miss the callback must produce
    /// the same coordinates for the new owned row.
    #[inline]
    pub(crate) fn intern_with<P, Q>(
        &mut self,
        decisions: &DecisionContext,
        points: &mut Vec<P>,
        point: &Q,
        identity: Option<I>,
        make_point: impl FnOnce() -> P,
    ) -> HypermeshResult<usize>
    where
        P: PointCoordinates,
        Q: PointCoordinates + ?Sized,
    {
        if self.exact_only && identity.is_none() && point.has_exact_rational_coordinates() {
            return Ok(match self.find_exact(points, point) {
                Some(index) => index,
                None => self.insert_exact(points, make_point())?,
            });
        }
        if self.exact_only && !point.has_exact_rational_coordinates() {
            self.promote_to_general(points)?;
        }
        if let Some(index) = self.find(decisions, points, point, identity.as_ref())? {
            self.record_identity(identity, index)?;
            return Ok(index);
        }
        self.insert(points, make_point(), identity)
    }

    /// Find a rational triple by shared storage or by value along its fingerprint chain.
    #[inline]
    fn find_exact<P, Q>(&self, points: &[P], point: &Q) -> Option<usize>
    where
        P: PointCoordinates,
        Q: PointCoordinates + ?Sized,
    {
        let exact = exact_rational_coordinates(point)
            .expect("the exact-only interner path requires rational coordinates");
        let storage = exact.map(Rational::storage_identity);
        if let Some(&index) = self.exact_storage.get(&storage) {
            return Some(index);
        }
        let mut candidate = self.exact_heads.get(&exact_fingerprint(exact)).copied();
        while let Some(index) = candidate {
            if exact_coordinates_equal(&points[index], point) {
                return Some(index);
            }
            candidate = self.next_exact[index];
        }
        None
    }

    /// Reserve the point and rational lookup tables, then append a known-new rational row.
    #[inline]
    fn insert_exact<P>(&mut self, points: &mut Vec<P>, point: P) -> HypermeshResult<usize>
    where
        P: PointCoordinates,
    {
        if self.point_identities.is_some() {
            return self.insert(points, point, None);
        }
        self.reserve_exact_point(points)?;
        Ok(self.insert_exact_prepared(points, point))
    }

    /// Resolve an exact-rational point when capacity for one more row is already reserved.
    fn intern_exact_prepared<P>(&mut self, points: &mut Vec<P>, point: P) -> usize
    where
        P: PointCoordinates,
    {
        match self.find_exact(points, &point) {
            Some(index) => index,
            None => self.insert_exact_prepared(points, point),
        }
    }

    /// Append a known-new rational point and link it at the head of its fingerprint chain.
    fn insert_exact_prepared<P>(&mut self, points: &mut Vec<P>, point: P) -> usize
    where
        P: PointCoordinates,
    {
        let index = points.len();
        points.push(point);
        let exact = exact_point_profile(&points[index])
            .expect("the exact-only interner path requires rational coordinates");
        self.exact_storage.entry(exact.storage).or_insert(index);
        self.next_exact
            .push(self.exact_heads.insert(exact.fingerprint, index));
        index
    }

    /// Resolve a trusted name first, then compatible rational matches. In general mode,
    /// scan surviving spatial candidates in insertion order. A later proved match can
    /// resolve an earlier undecided comparison. Other errors propagate immediately.
    fn find<P, Q>(
        &mut self,
        decisions: &DecisionContext,
        points: &[P],
        point: &Q,
        identity: Option<&I>,
    ) -> HypermeshResult<Option<usize>>
    where
        P: PointCoordinates,
        Q: PointCoordinates + ?Sized,
    {
        if let (Some(identity), Some(identities)) = (identity, self.identities.as_ref())
            && let Some(&index) = identities.get(identity)
        {
            return Ok(Some(index));
        }

        let exact = exact_rational_coordinates(point);
        if let Some(exact) = exact {
            let storage = exact.map(Rational::storage_identity);
            if let Some(&index) = self.exact_storage.get(&storage)
                && self.identity_is_compatible(index, identity)
            {
                return Ok(Some(index));
            }

            let fingerprint = exact_fingerprint(exact);
            let mut candidate = self.exact_heads.get(&fingerprint).copied();
            while let Some(index) = candidate {
                if self.identity_is_compatible(index, identity)
                    && exact_coordinates_equal(&points[index], point)
                {
                    return Ok(Some(index));
                }
                candidate = self.next_exact[index];
            }
            if self.exact_only {
                return Ok(None);
            }
        }

        let interval = certified_point_interval(point);
        let cell_range = certified_point_cells(interval.as_ref());
        self.candidates.clear();
        if let Some(cells) = cell_range {
            reserve_more(&mut self.candidates, points.len(), OPERATION)?;
            self.candidate_epoch = self.candidate_epoch.wrapping_add(1);
            if self.candidate_epoch == 0 {
                self.candidate_marks.fill(0);
                self.candidate_epoch = 1;
            }
            for cell in point_cells(cells) {
                if let Some(indices) = self.cells.get(&cell) {
                    for &index in indices {
                        if self.candidate_marks[index] != self.candidate_epoch {
                            self.candidate_marks[index] = self.candidate_epoch;
                            self.candidates.push(index);
                        }
                    }
                }
            }
            for &index in &self.unbucketed {
                if self.candidate_marks[index] != self.candidate_epoch {
                    self.candidate_marks[index] = self.candidate_epoch;
                    self.candidates.push(index);
                }
            }
            self.candidates.sort_unstable();
        } else {
            reserve_more(&mut self.candidates, points.len(), OPERATION)?;
            self.candidates.extend(0..points.len());
        }

        let mut undecided = None;
        for &index in &self.candidates {
            if !self.identity_is_compatible(index, identity)
                || certified_point_intervals_are_disjoint(
                    self.intervals[index].as_ref(),
                    interval.as_ref(),
                )
            {
                continue;
            }
            match crate::predicate::coordinates3_equal(
                decisions,
                points[index].coordinates(),
                point.coordinates(),
            ) {
                Ok(true) => return Ok(Some(index)),
                Ok(false) => {}
                Err(error @ HypermeshError::PredicateUndecided { .. }) => {
                    undecided.get_or_insert(error);
                }
                Err(error) => return Err(error),
            }
        }
        match undecided {
            Some(error) => Err(error),
            None => Ok(None),
        }
    }

    /// Reserve the new row and per-point metadata. Publish the point after registration succeeds.
    fn insert<P>(
        &mut self,
        points: &mut Vec<P>,
        point: P,
        identity: Option<I>,
    ) -> HypermeshResult<usize>
    where
        P: PointCoordinates,
    {
        let index = points.len();
        self.reserve_point(points, identity.is_some())?;
        self.register_point(index, &point, identity)?;
        points.push(point);
        Ok(index)
    }

    /// Index one previously unseen row. The caller reserves the per-point and identity
    /// tables. Cell memberships are the last fallible reservation before publication.
    fn register_point<P>(
        &mut self,
        index: usize,
        point: &P,
        identity: Option<I>,
    ) -> HypermeshResult<()>
    where
        P: PointCoordinates + ?Sized,
    {
        debug_assert_eq!(self.next_exact.len(), index);
        let exact = exact_point_profile(point);
        if !self.exact_only {
            let interval = certified_point_interval(point);
            let cells = certified_point_cells(interval.as_ref());
            self.register_cells(index, cells)?;
            self.intervals.push(interval);
            self.candidate_marks.push(0);
        }
        if let Some(exact) = exact {
            self.exact_storage.entry(exact.storage).or_insert(index);
            self.next_exact
                .push(self.exact_heads.insert(exact.fingerprint, index));
        } else {
            self.next_exact.push(None);
        }
        if let Some(point_identities) = self.point_identities.as_mut() {
            point_identities.push(identity.clone());
        } else {
            debug_assert!(identity.is_none());
        }
        if let (Some(identities), Some(identity)) = (&mut self.identities, identity) {
            identities.insert(identity, index);
        }
        Ok(())
    }

    /// Add one fresh index to each covered bucket, or to the unbucketed list. A refusal
    /// leaves earlier point memberships intact.
    fn register_cells(
        &mut self,
        index: usize,
        cells: Option<CertifiedPointCells>,
    ) -> HypermeshResult<()> {
        if let Some(cells) = cells {
            let cell_count = point_cell_count(cells);
            reserve_entries(&mut self.cells, cell_count, OPERATION)?;
            for cell in point_cells(cells) {
                let candidates = self.cells.entry(cell).or_default();
                if let Err(error) = reserve_more(candidates, 1, OPERATION) {
                    self.discard_cell_memberships(index, cells);
                    return Err(error);
                }
                candidates.push(index);
            }
        } else {
            reserve_more(&mut self.unbucketed, 1, OPERATION)?;
            self.unbucketed.push(index);
        }
        Ok(())
    }

    /// Undo a partially registered new row, including empty buckets created by
    /// its failed append. Visit only its bounded range of grid cells.
    #[cold]
    fn discard_cell_memberships(&mut self, index: usize, cells: CertifiedPointCells) {
        for cell in point_cells(cells) {
            if let Some(members) = self.cells.get_mut(&cell) {
                if members.last() == Some(&index) {
                    members.pop();
                }
                if members.is_empty() {
                    self.cells.remove(&cell);
                }
            }
        }
    }

    /// Build the general search grid over the existing prefix. Switch lookup modes only
    /// after the entire prefix is indexed. On refusal spare capacity can be reused.
    fn promote_to_general<P>(&mut self, points: &[P]) -> HypermeshResult<()>
    where
        P: PointCoordinates,
    {
        debug_assert!(self.exact_only);
        reserve_more(&mut self.candidates, points.len(), OPERATION)?;
        reserve_more(&mut self.intervals, points.len(), OPERATION)?;
        reserve_more(&mut self.candidate_marks, points.len(), OPERATION)?;
        reserve_entries(&mut self.cells, points.len(), OPERATION)?;
        reserve_more(&mut self.unbucketed, points.len(), OPERATION)?;
        for (index, point) in points.iter().enumerate() {
            let interval = certified_point_interval(point);
            let cells = certified_point_cells(interval.as_ref());
            if let Err(error) = self.register_cells(index, cells) {
                self.intervals.clear();
                self.candidate_marks.clear();
                self.cells.clear();
                self.unbucketed.clear();
                return Err(error);
            }
            self.intervals.push(interval);
            self.candidate_marks.push(0);
        }
        self.exact_only = false;
        Ok(())
    }

    /// An unnamed query can match any point. A named query cannot match a point
    /// inserted with a different explicit name.
    fn identity_is_compatible(&self, index: usize, identity: Option<&I>) -> bool {
        !matches!(
            (
                self.point_identities
                    .as_ref()
                    .and_then(|identities| identities[index].as_ref()),
                identity,
            ),
            (Some(existing), Some(incoming)) if existing != incoming
        )
    }

    /// Associate an incoming name with an existing row after a successful match.
    fn record_identity(&mut self, identity: Option<I>, index: usize) -> HypermeshResult<()> {
        let Some(identity) = identity else {
            return Ok(());
        };
        let Some(identities) = self.identities.as_mut() else {
            debug_assert!(false, "identity supplied to identity-free point interner");
            return Ok(());
        };
        reserve_entries(identities, 1, OPERATION)?;
        identities.insert(identity, index);
        Ok(())
    }

    /// Reserve the fixed tables for the chosen mode. Grid buckets allocate their rows on demand.
    fn reserve_base(&mut self, capacity: usize) -> HypermeshResult<()> {
        reserve_entries(&mut self.exact_storage, capacity, OPERATION)?;
        reserve_entries(&mut self.exact_heads, capacity, OPERATION)?;
        reserve_more(&mut self.next_exact, capacity, OPERATION)?;
        if !self.exact_only {
            reserve_more(&mut self.candidates, capacity, OPERATION)?;
            reserve_more(&mut self.intervals, capacity, OPERATION)?;
            reserve_more(&mut self.candidate_marks, capacity, OPERATION)?;
            reserve_entries(&mut self.cells, capacity, OPERATION)?;
            reserve_more(&mut self.unbucketed, capacity, OPERATION)?;
        }
        if let Some(identities) = self.identities.as_mut() {
            reserve_entries(identities, capacity, OPERATION)?;
        }
        if let Some(point_identities) = self.point_identities.as_mut() {
            reserve_more(point_identities, capacity, OPERATION)?;
        }
        Ok(())
    }

    /// Prepare space for one point, its applicable grid and optional construction-name metadata.
    fn reserve_point<P>(&mut self, points: &mut Vec<P>, has_identity: bool) -> HypermeshResult<()> {
        self.reserve_exact_point(points)?;
        if !self.exact_only {
            reserve_more(&mut self.intervals, 1, OPERATION)?;
            reserve_more(&mut self.candidate_marks, 1, OPERATION)?;
        }
        if let Some(point_identities) = self.point_identities.as_mut() {
            reserve_more(point_identities, 1, OPERATION)?;
        }
        if has_identity && let Some(identities) = self.identities.as_mut() {
            reserve_entries(identities, 1, OPERATION)?;
        }
        Ok(())
    }

    /// Prepare the caller’s point vector, fingerprint links and both rational hash tables.
    fn reserve_exact_point<P>(&mut self, points: &mut Vec<P>) -> HypermeshResult<()> {
        reserve_more(points, 1, OPERATION)?;
        reserve_more(&mut self.next_exact, 1, OPERATION)?;
        reserve_entries(&mut self.exact_storage, 1, OPERATION)?;
        reserve_entries(&mut self.exact_heads, 1, OPERATION)?;
        Ok(())
    }
}

/// Compute the storage key and value fingerprint only for three stored rational coordinates.
fn exact_point_profile<P>(point: &P) -> Option<ExactPointProfile>
where
    P: PointCoordinates + ?Sized,
{
    let exact = exact_rational_coordinates(point)?;
    Some(ExactPointProfile {
        storage: exact.map(Rational::storage_identity),
        fingerprint: exact_fingerprint(exact),
    })
}

/// Borrow all three rational values, or decline the rational lookup path.
fn exact_rational_coordinates<P>(point: &P) -> Option<[&Rational; 3]>
where
    P: PointCoordinates + ?Sized,
{
    let exact = point.coordinates().map(Real::exact_rational_ref);
    Some([exact[0]?, exact[1]?, exact[2]?])
}

/// Hash the three rational values in coordinate order for exact candidate lookup.
fn exact_fingerprint(exact: [&Rational; 3]) -> u64 {
    let mut hasher = StorageIdentityHasher::default();
    exact.hash(&mut hasher);
    hasher.finish()
}

/// Compare the stored rational triples of two rational-path candidates by value.
fn exact_coordinates_equal<P, Q>(left: &P, right: &Q) -> bool
where
    P: PointCoordinates + ?Sized,
    Q: PointCoordinates + ?Sized,
{
    left.coordinates()
        .into_iter()
        .zip(right.coordinates())
        .all(|(left, right)| left.exact_rational_ref() == right.exact_rational_ref())
}

/// Request certified scalar enclosures in coordinate order. A missing enclosure
/// leaves the point eligible for the general equality scan.
fn certified_point_interval<P>(point: &P) -> Option<CertifiedPointInterval>
where
    P: PointCoordinates + ?Sized,
{
    let [x, y, z] = point.coordinates();
    Some([
        x.certified_rational_interval(BROAD_PHASE_PRECISION)?,
        y.certified_rational_interval(BROAD_PHASE_PRECISION)?,
        z.certified_rational_interval(BROAD_PHASE_PRECISION)?,
    ])
}

/// Exclude a pair only when one closed coordinate interval lies strictly outside the other.
fn certified_point_intervals_are_disjoint(
    left: Option<&CertifiedPointInterval>,
    right: Option<&CertifiedPointInterval>,
) -> bool {
    let (Some(left), Some(right)) = (left, right) else {
        return false;
    };
    left.iter()
        .zip(right)
        .any(|(left, right)| left[1] < right[0] || right[1] < left[0])
}

/// Return the representable mathematical floor, correcting truncation for negative fractions.
fn rational_floor_i64(value: &Rational) -> Option<i64> {
    let truncated = value.trunc();
    let mut integer = i64::try_from(truncated.clone()).ok()?;
    if value.is_negative() && truncated != *value {
        integer = integer.checked_sub(1)?;
    }
    Some(integer)
}

/// Map both ends of each closed interval to grid cells. Decline on index or count overflow
/// or when the inclusive box would require more than the membership limit.
fn certified_point_cells(interval: Option<&CertifiedPointInterval>) -> Option<CertifiedPointCells> {
    let interval = interval?;
    let scale = Rational::from(CELLS_PER_UNIT);
    let mut cells = [[0; 2]; 3];
    let mut cell_count = 1_u64;
    for axis in 0..3 {
        cells[axis] = [
            rational_floor_i64(&(&interval[axis][0] * &scale))?,
            rational_floor_i64(&(&interval[axis][1] * &scale))?,
        ];
        let axis_count = cells[axis][1].checked_sub(cells[axis][0])?.checked_add(1)?;
        cell_count = cell_count.checked_mul(u64::try_from(axis_count).ok()?)?;
        if cell_count > MAX_CELLS_PER_POINT {
            return None;
        }
    }
    Some(cells)
}

/// Enumerate every cell of an admitted box in x, then y, then z loop order.
fn point_cells(cells: CertifiedPointCells) -> impl Iterator<Item = [i64; 3]> {
    (cells[0][0]..=cells[0][1]).flat_map(move |x| {
        (cells[1][0]..=cells[1][1])
            .flat_map(move |y| (cells[2][0]..=cells[2][1]).map(move |z| [x, y, z]))
    })
}

/// Count the memberships of an already checked nonempty grid range.
fn point_cell_count(cells: CertifiedPointCells) -> usize {
    cells
        .map(|range| {
            usize::try_from(range[1] - range[0] + 1)
                .expect("certified point cell ranges are positive and bounded")
        })
        .into_iter()
        .product()
}

/// Regression witnesses for rational equality, general-mode lookup, allocation refusal and retry.
#[cfg(test)]
mod tests {
    use hyperlattice::{Point3, Rational, Real};
    use hyperlimit::PredicatePolicy;

    use super::PointInterner;
    use crate::context::{DecisionContext, MeshCertainty, MeshContext};
    use crate::error::HypermeshError;

    /// Embed one exact scalar on the x axis.
    fn point(x: Real) -> Point3 {
        Point3::new(x, Real::zero(), Real::zero())
    }

    /// Use the retained trigonometric zero fixture whose equality consumes the approximate terminal.
    fn terminal_zero() -> Real {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        crate::test_uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one())
    }

    /// Index a pre-existing unique sequence directly for tests that control candidate order.
    fn interner_from_unique(points: &[Point3]) -> PointInterner<()> {
        let mut interner = PointInterner::try_with_capacity(points.len(), false, false).unwrap();
        for (index, point) in points.iter().enumerate() {
            interner.register_point(index, point, None).unwrap();
        }
        interner
    }

    /// A refused promotion must leave the rational prefix searchable. On retry
    /// the interval index must contain every row before symbolic lookup begins.
    #[test]
    fn refused_promotion_preserves_the_exact_prefix() {
        let decisions = crate::test_support::approximate_decisions();
        let mut points = Vec::new();
        let mut index = PointInterner::<()>::new_exact_unreserved();
        let zero = point(Real::zero());
        index
            .intern_cloned(&decisions, &mut points, &zero, None)
            .unwrap();
        let failure = crate::test_allocation::refuse(None, 0, || index.promote_to_general(&points));
        assert!(matches!(
            failure,
            Err(HypermeshError::ReservationFailed {
                operation: super::OPERATION,
                ..
            })
        ));
        assert!(index.exact_only);
        assert_eq!(points, [zero]);
        let symbolic = point(terminal_zero());
        assert_eq!(
            index
                .intern_owned(&decisions, &mut points, symbolic, None)
                .unwrap(),
            0
        );
        assert_eq!(points.len(), 1);
        assert_eq!(decisions.certainty(), MeshCertainty::Approximate512Consumed);
    }

    /// A late refusal after indexing part of a dense rational prefix must
    /// discard that prefix's grid entries. Rebuilding indexes each row once.
    #[test]
    fn late_promotion_refusal_retries_without_duplicate_memberships() {
        let decisions = crate::test_support::approximate_decisions();
        let mut points = Vec::new();
        let mut index = PointInterner::<()>::new_exact_unreserved();
        for i in 0..129 {
            let p = point(Real::from(Rational::fraction(i, 65536).unwrap()));
            index
                .intern_owned(&decisions, &mut points, p, None)
                .unwrap();
        }
        let mut bucket: Vec<usize> = (0..128).collect();
        bucket.try_reserve(1).unwrap();
        let layout = std::alloc::Layout::array::<usize>(bucket.capacity()).unwrap();
        let result =
            crate::test_allocation::refuse(Some(layout), 0, || index.promote_to_general(&points));
        assert!(matches!(
            result,
            Err(HypermeshError::ReservationFailed {
                operation: super::OPERATION,
                ..
            })
        ));
        assert!(index.exact_only);
        assert!(index.intervals.is_empty() && index.candidate_marks.is_empty());
        assert!(index.cells.is_empty() && index.unbucketed.is_empty());
        index.promote_to_general(&points).unwrap();
        assert_eq!(index.cells[&[0; 3]], (0..129).collect::<Vec<_>>());
        assert_eq!(index.intervals.len(), points.len());
    }

    /// Refuse the second grid bucket after one bucket has accepted a new
    /// candidate. Previously published memberships survive and retry adds the
    /// new index exactly once to each of its cells.
    #[test]
    fn refused_bucket_growth_preserves_previous_memberships() {
        let mut index = PointInterner::<()>::try_with_capacity(8, false, false).unwrap();
        let cells = [[0, 1], [0, 0], [0, 0]];
        let first = [0, 0, 0];
        let second = [1, 0, 0];
        index.cells.insert(first, Vec::with_capacity(2));
        index.cells.get_mut(&first).unwrap().push(0);
        let failure =
            crate::test_allocation::refuse(None, 0, || index.register_cells(1, Some(cells)));
        assert!(matches!(
            failure,
            Err(HypermeshError::ReservationFailed {
                operation: super::OPERATION,
                ..
            })
        ));
        assert_eq!(index.cells[&first], [0]);
        assert!(!index.cells.contains_key(&second));
        index.register_cells(1, Some(cells)).unwrap();
        assert_eq!(index.cells[&first], [0, 1]);
        assert_eq!(index.cells[&second], [1]);
    }

    /// Fill one certified cell with distinct rational x coordinates. A refused
    /// resize while inserting the next row must publish neither the point nor
    /// its source name. Retry on the same buffers preserves every original ID.
    #[test]
    fn refused_general_insert_keeps_point_and_identity_indices_aligned() {
        use std::alloc::Layout;
        let decisions = crate::test_support::approximate_decisions();
        let mut index = PointInterner::<usize>::try_with_capacity(256, false, true).unwrap();
        let mut points = Vec::with_capacity(256);
        let value = |i: usize| point(Real::from(Rational::fraction(i as i64, 65536).unwrap()));
        for i in 0..128 {
            assert_eq!(
                index
                    .intern_owned(&decisions, &mut points, value(i), Some(i))
                    .unwrap(),
                i
            );
        }
        let bucket = &index.cells[&[0; 3]];
        assert_eq!(bucket.len(), 128);
        let mut probe = Vec::with_capacity(bucket.capacity());
        probe.extend_from_slice(bucket);
        probe.try_reserve(1).unwrap();
        let layout = Layout::array::<usize>(probe.capacity()).unwrap();
        let next = value(128);
        let failure = crate::test_allocation::refuse(Some(layout), 0, || {
            index.intern_cloned(&decisions, &mut points, &next, Some(128))
        });
        assert!(matches!(
            failure,
            Err(HypermeshError::ReservationFailed {
                operation: super::OPERATION,
                ..
            })
        ));
        assert_eq!(points.len(), 128);
        assert_eq!(index.next_exact.len(), 128);
        assert_eq!(index.intervals.len(), 128);
        assert_eq!(index.candidate_marks.len(), 128);
        assert_eq!(index.point_identities.as_ref().unwrap().len(), 128);
        assert!(!index.identities.as_ref().unwrap().contains_key(&128));
        assert_eq!(
            index
                .intern_owned(&decisions, &mut points, next, Some(128))
                .unwrap(),
            128
        );
        for i in 0..=128 {
            assert_eq!(
                index
                    .intern_owned(&decisions, &mut points, value(i), None)
                    .unwrap(),
                i
            );
        }
        assert_eq!(points.len(), 129);
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// Keep two rational coordinates distinct even when both round to the same binary64 value.
    #[test]
    fn exact_fingerprint_separates_values_with_identical_f64_keys() {
        let tiny = Rational::fraction(1, 1_u64 << 60).unwrap();
        let one = point(Real::one());
        let rounded_to_one = point(Real::from(Rational::one() + tiny));
        assert_eq!(
            one.x.to_f64_lossy().map(f64::to_bits),
            rounded_to_one.x.to_f64_lossy().map(f64::to_bits)
        );

        let mut points = Vec::new();
        let mut interner = PointInterner::<()>::try_with_capacity(2, true, false).unwrap();
        let first = interner
            .intern_cloned(
                &crate::test_support::approximate_decisions(),
                &mut points,
                &one,
                None,
            )
            .unwrap();
        let second = interner
            .intern_cloned(
                &crate::test_support::approximate_decisions(),
                &mut points,
                &rounded_to_one,
                None,
            )
            .unwrap();

        assert_eq!(first, 0);
        assert_eq!(second, 1);
        assert_eq!(points.len(), 2);
    }

    /// Resolve independently stored equal rationals to one point index.
    #[test]
    fn exact_fingerprint_merges_equal_values_with_distinct_storage() {
        let first = point(Real::from(Rational::fraction(1, 2).unwrap()));
        let second = point(Real::from(
            Rational::fraction(3, 6).unwrap() + Rational::zero(),
        ));
        assert_ne!(
            first.x.exact_rational_ref().unwrap().storage_identity(),
            second.x.exact_rational_ref().unwrap().storage_identity()
        );

        let mut points = Vec::new();
        let mut interner = PointInterner::<()>::try_with_capacity(2, true, false).unwrap();
        let first = interner
            .intern_cloned(
                &crate::test_support::approximate_decisions(),
                &mut points,
                &first,
                None,
            )
            .unwrap();
        let second = interner
            .intern_cloned(
                &crate::test_support::approximate_decisions(),
                &mut points,
                &second,
                None,
            )
            .unwrap();

        assert_eq!(first, second);
        assert_eq!(points.len(), 1);
    }

    /// Adding a radical after a rational prefix builds the grid for both points.
    #[test]
    fn general_interner_promotes_without_losing_exact_points() {
        let exact = point(Real::from(2));
        let symbolic = point(Real::from(2).sqrt().unwrap());

        let mut points = Vec::new();
        let mut interner = PointInterner::<()>::try_with_capacity(2, true, false).unwrap();
        assert_eq!(interner.candidates.capacity(), 0);
        assert_eq!(interner.intervals.capacity(), 0);
        assert!(interner.cells.is_empty());
        interner
            .intern_cloned(
                &crate::test_support::approximate_decisions(),
                &mut points,
                &exact,
                None,
            )
            .unwrap();
        interner
            .intern_cloned(
                &crate::test_support::approximate_decisions(),
                &mut points,
                &symbolic,
                None,
            )
            .unwrap();

        assert_eq!(points.len(), 2);
        assert!(!interner.exact_only);
        assert!(interner.candidates.capacity() >= 1);
        assert_eq!(interner.intervals.len(), 2);
        assert_eq!(interner.candidate_marks.len(), 2);
    }

    /// Require overlap for equivalent expressions and strict separation for the distinct control.
    #[test]
    fn certified_intervals_only_reject_provably_distinct_points() {
        let left = point(Real::pi() + Real::e());
        let equivalent = point(Real::e() + Real::pi());
        let distinct = point(Real::pi());
        let left_interval = super::certified_point_interval(&left);
        let equivalent_interval = super::certified_point_interval(&equivalent);
        let distinct_interval = super::certified_point_interval(&distinct);

        assert!(!super::certified_point_intervals_are_disjoint(
            left_interval.as_ref(),
            equivalent_interval.as_ref(),
        ));
        assert!(super::certified_point_intervals_are_disjoint(
            left_interval.as_ref(),
            distinct_interval.as_ref(),
        ));
    }

    /// Search beyond an undecided zero comparison to find the retained structural match.
    #[test]
    fn undecided_candidate_does_not_hide_a_later_structural_match() {
        let zero = point(Real::zero());
        let retained = point(terminal_zero());
        let mut points = vec![zero, retained.clone()];
        let mut interner = interner_from_unique(&points);
        let context = MeshContext::new(PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);

        let index = interner
            .intern_cloned(&decisions, &mut points, &retained, None)
            .unwrap();

        assert_eq!(index, 1);
        assert_eq!(points.len(), 2);
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// Reuse an equal construction name and preserve distinct named rows at coincident coordinates.
    #[test]
    fn construction_identity_precedes_policy_aware_numeric_equality() {
        let zero = point(Real::zero());
        let terminal = point(terminal_zero());
        let context = MeshContext::new(PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        let mut points = Vec::new();
        let mut interner = PointInterner::<u8>::try_with_capacity(2, false, true).unwrap();

        assert_eq!(
            interner
                .intern_cloned(&decisions, &mut points, &zero, Some(1))
                .unwrap(),
            0
        );
        assert_eq!(
            interner
                .intern_cloned(&decisions, &mut points, &terminal, Some(1))
                .unwrap(),
            0
        );
        assert_eq!(
            interner
                .intern_cloned(&decisions, &mut points, &zero, Some(2))
                .unwrap(),
            1
        );
        assert_eq!(points.len(), 2);
        assert_eq!(decisions.certainty(), MeshCertainty::Certified);
    }

    /// An unnamed rational row still occupies a slot in the optional name table.
    /// Its first named lookup must find it through either insertion entry point.
    #[test]
    fn named_lookup_after_unnamed_exact_insert() {
        for owned in [false, true] {
            let ctx = MeshContext::new(PredicatePolicy::STRICT);
            let decisions = DecisionContext::new(&ctx);
            let zero = point(Real::zero());
            let mut points = Vec::new();
            let mut index = PointInterner::<u8>::try_with_capacity(2, true, true).unwrap();
            let first = if owned {
                index.intern_owned(&decisions, &mut points, zero.clone(), None)
            } else {
                index.intern_cloned(&decisions, &mut points, &zero, None)
            };
            assert_eq!(first.unwrap(), 0);
            assert_eq!(
                index
                    .intern_cloned(&decisions, &mut points, &zero, Some(7))
                    .unwrap(),
                0
            );
            assert_eq!(points.len(), 1);
            assert_eq!(index.point_identities.as_deref(), Some([None].as_slice()));
            assert_eq!(index.identities.as_ref().unwrap().get(&7), Some(&0));
            assert_eq!(decisions.certainty(), MeshCertainty::Certified);
        }
    }

    /// Exercise the mark reset at epoch wrap with an already indexed symbolic point.
    #[test]
    fn candidate_epoch_wrap_preserves_general_matches() {
        let retained = point(terminal_zero());
        let mut points = vec![retained.clone()];
        let mut interner = interner_from_unique(&points);
        interner.candidate_epoch = u32::MAX;
        interner.candidate_marks.fill(u32::MAX);

        let context = MeshContext::new(PredicatePolicy::STRICT);
        let decisions = DecisionContext::new(&context);
        assert_eq!(
            interner
                .intern_cloned(&decisions, &mut points, &retained, None)
                .unwrap(),
            0
        );
        assert_eq!(interner.candidate_epoch, 1);
        assert_eq!(points.len(), 1);
    }

    /// Compare strict refusal with a terminal merge and its aggregate certainty receipt.
    #[test]
    fn terminal_equality_obeys_policy_and_updates_aggregate_certainty() {
        let zero = point(Real::zero());
        let terminal = point(terminal_zero());

        let strict_context = MeshContext::new(PredicatePolicy::STRICT);
        let strict = DecisionContext::new(&strict_context);
        let mut strict_points = vec![zero.clone()];
        let mut strict_interner = interner_from_unique(&strict_points);
        assert!(matches!(
            strict_interner.intern_cloned(&strict, &mut strict_points, &terminal, None),
            Err(HypermeshError::PredicateUndecided { .. })
        ));
        assert_eq!(strict_points, vec![zero.clone()]);
        assert_eq!(strict.certainty(), MeshCertainty::Certified);

        let approximate_context = MeshContext::new(PredicatePolicy::APPROXIMATE_512);
        let approximate = DecisionContext::new(&approximate_context);
        let mut approximate_points = vec![zero];
        let mut approximate_interner = interner_from_unique(&approximate_points);
        assert_eq!(
            approximate_interner
                .intern_cloned(&approximate, &mut approximate_points, &terminal, None,)
                .unwrap(),
            0
        );
        assert_eq!(approximate_points.len(), 1);
        assert_eq!(
            approximate.certainty(),
            MeshCertainty::Approximate512Consumed
        );
    }

    /// Rebuilding the grid must preserve the caller’s strict or terminal equality policy.
    #[test]
    fn exact_prefix_promotion_preserves_terminal_policy() {
        let zero = point(Real::zero());
        let terminal = point(terminal_zero());

        for (policy, expected) in [
            (PredicatePolicy::STRICT, None),
            (PredicatePolicy::APPROXIMATE_512, Some(0)),
        ] {
            let context = MeshContext::new(policy);
            let decisions = DecisionContext::new(&context);
            let mut points = Vec::new();
            let mut interner = PointInterner::<()>::try_with_capacity(2, true, false).unwrap();
            assert_eq!(
                interner
                    .intern_cloned(&decisions, &mut points, &zero, None)
                    .unwrap(),
                0
            );

            let result = interner.intern_cloned(&decisions, &mut points, &terminal, None);
            match expected {
                None => assert!(matches!(
                    result,
                    Err(HypermeshError::PredicateUndecided { .. })
                )),
                Some(index) => assert_eq!(result.unwrap(), index),
            }
            assert!(!interner.exact_only);
            assert_eq!(points.len(), 1);
            assert_eq!(
                decisions.certainty(),
                if policy == PredicatePolicy::STRICT {
                    MeshCertainty::Certified
                } else {
                    MeshCertainty::Approximate512Consumed
                }
            );
        }
    }
}
