use std::ops::RangeInclusive;

use nalgebra::Point;

use crate::{
    aabb::Aabb,
    bounding_hierarchy::BHValue,
    point_query::PointDistance,
    query::{Coverage, OrderedItem, UnorderedItem},
};

/// A trait that allows composite queries to track and combine the coverage
/// of multiple sub-queries when using [`Coverage`] alone is not sufficient.
pub trait NodeState: Clone {
    /// Initialize to a neutral state.
    fn new_pending() -> Self;

    /// The combined coverage of the internal state.
    fn coverage(&self) -> Coverage;
}

/// A trait that indicates how to traverse a [`BoundingHierarchy`] in an undefined order.
///
/// [`BoundingHierarchy`]: ../../bounding_hierarchy/trait.BoundingHierarchy.html
pub trait UnorderedQuery<'shape, T: BHValue, const D: usize, Shape> {
    /// Any additional information produced by the query.
    type Byproduct;
    /// A state that is passed from parent to child nodes during traversal.
    /// Typically queries will use [`Coverage`] directly as the state type.
    type State: NodeState;

    /// Determines if a node is relevant to the query.
    /// Receives the state of the parent node and the AABB of the current node
    /// to produce a new state that is either passed to child nodes or ends
    /// traversal of the current branch when it evaluates to [`Coverage::Excluded`].
    fn aabb_match(&self, state: Self::State, aabb: &Aabb<T, D>) -> Self::State;

    /// Determines if a shape is relevant to the query.
    /// Receives a shape with the state produced by either its own
    /// AABB test that didn't evaluate to [`Coverage::Excluded`]
    /// or an ancestor node that evaluated to [`Coverage::Included`].
    /// Returns [`Some`] when the shape matches the query.
    fn shape_match(&self, state: Self::State, shape: &'shape Shape) -> Option<Self::Byproduct>;
}

/// A trait that allows collections of matched shapes to be produced from an [`UnorderedQuery`].
pub trait UnorderedCollect<Shape, Byproduct> {
    /// Initializes an empty collection.
    fn new() -> Self;

    /// Inserts an item into the collection and returns true when full to stop traversal.
    fn ingress(&mut self, item: UnorderedItem<Shape, Byproduct>) -> bool;
}

/// A trait that indicates how to traverse a [`BoundingHierarchy`] in an ascending-ordered manner
/// by distance calculated in [`OrderedQuery::aabb_distance`] and [`OrderedQuery::shape_distance`].
pub trait OrderedQuery<'shape, T: BHValue, const D: usize, Shape> {
    /// Any additional information produced by the query.
    type Byproduct;
    /// A state that is passed from parent to child nodes during traversal.
    /// Typically queries will use [`Coverage`] directly as the state type.
    type State: NodeState;

    /// Determines if a node is relevant to the query.
    /// Receives the state of the parent node and the AABB of the current node
    /// to produce a new state that is either passed to child nodes or ends
    /// traversal of the current branch when it evaluates to [`Coverage::Excluded`].
    /// Additionally returns a range for the minimum and maximum possible shape distance.
    fn aabb_distance(
        &self,
        state: Self::State,
        aabb: &Aabb<T, D>,
    ) -> (RangeInclusive<T>, Self::State);

    /// Determines if a shape is relevant to the query.
    /// Receives a shape with the state produced by either its own
    /// AABB test that didn't evaluate to [`Coverage::Excluded`]
    /// or an ancestor node that evaluated to [`Coverage::Included`].
    /// Returns [`Some`] when the shape matches the query.
    fn shape_distance(
        &self,
        state: Self::State,
        shape: &'shape Shape,
    ) -> Option<(T, Self::Byproduct)>;

    /// Modifies distances so they may be accurately compared against distances used during traversal.
    /// The inverse of [`OrderedQuery::external_distance`].
    fn internal_distance(&self, external_distance: T) -> T;

    /// Modifies distances before they are returned, allowing for a different
    /// distance to be used during traversal such as squared or negated.
    /// The inverse of [`OrderedQuery::internal_distance`].
    fn external_distance(&self, internal_distance: T) -> T;
}

/// A trait that allows collections of matched shapes to be produced from an [`OrderedQuery`].
pub trait OrderedCollect<T: BHValue, Shape, Byproduct> {
    /// Initializes an empty collection.
    fn new() -> Self;

    /// Indicates to ordered traversal functions whether the distance
    /// of a node or shape cannot fit in the collection when full.
    fn is_distance_excluded(&self, distance: T) -> bool;

    /// Inserts an item into the collection. The collection may have to be
    /// insertion sorted to keep track of the maximum contained distance,
    /// or lazy sorted in [`OrderedCollect::egress`] for non-limited size collections.
    /// When full it will pop the maximum distance shape befort inserting.
    fn ingress(&mut self, item: OrderedItem<T, Shape, Byproduct>);

    /// Called after traversal is finished and before the collection is returned.
    /// Modifies contained distances with [`OrderedQuery::external_distance`] and sorts if necessary.
    fn egress<'s, const D: usize, S>(&mut self, query: &impl OrderedQuery<'s, T, D, S>);
}

impl<T: BHValue, const D: usize, Shape> OrderedQuery<'_, T, D, Shape> for Point<T, D>
where
    Shape: PointDistance<T, D>,
{
    type Byproduct = ();
    type State = Coverage;

    fn aabb_distance(
        &self,
        _state: Self::State,
        aabb: &Aabb<T, D>,
    ) -> (RangeInclusive<T>, Self::State) {
        let near = aabb.min_distance_squared(*self);

        let center = aabb.center();
        let mut far_arr = [T::zero(); D];
        for i in 0..D {
            far_arr[i] = if self[i] < center[i] {
                aabb.max[i]
            } else {
                aabb.min[i]
            }
        }
        let far_delta = Point::from_slice(&far_arr) - self;
        let far = far_delta.dot(&far_delta);

        (near..=far, Coverage::Included)
    }

    fn shape_distance(
        &self,
        _state: Self::State,
        shape: &'_ Shape,
    ) -> Option<(T, Self::Byproduct)> {
        Some((shape.distance_squared(*self), ()))
    }

    fn internal_distance(&self, external_distance: T) -> T {
        external_distance * external_distance
    }

    fn external_distance(&self, internal_distance: T) -> T {
        internal_distance.sqrt()
    }
}
