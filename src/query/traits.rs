use crate::{aabb::Aabb, bounding_hierarchy::BHValue, query::Coverage};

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
    /// Returns Some when the shape matches the query.
    fn shape_match(&self, state: Self::State, shape: &'shape Shape) -> Option<Self::Byproduct>;
}

/// A trait that allows collections of matched shapes to be produced from an unordered query.
pub trait UnorderedCollect<Shape, Byproduct> {
    /// Initializes an empty collection.
    fn new() -> Self;

    /// Inserts an item into the collection and returns true when full to stop traversal.
    fn ingress(&mut self, shape: Shape, byproduct: Byproduct) -> bool;
}
