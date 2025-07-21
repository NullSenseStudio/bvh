use crate::query::{UnorderedCollect, UnorderedItem};

impl<Shape, Byproduct> UnorderedCollect<Shape, Byproduct>
    for Option<UnorderedItem<Shape, Byproduct>>
{
    #[inline(always)]
    fn new() -> Self {
        None
    }

    #[inline(always)]
    fn ingress(&mut self, shape: Shape, byproduct: Byproduct) -> bool {
        *self = Some(UnorderedItem { shape, byproduct });
        true
    }
}

impl<Shape, Byproduct> UnorderedCollect<Shape, Byproduct> for Vec<UnorderedItem<Shape, Byproduct>> {
    #[inline(always)]
    fn new() -> Self {
        Vec::new()
    }

    #[inline(always)]
    fn ingress(&mut self, shape: Shape, byproduct: Byproduct) -> bool {
        self.push(UnorderedItem { shape, byproduct });
        false
    }
}

impl<Shape, Byproduct, const N: usize> UnorderedCollect<Shape, Byproduct>
    for heapless::Vec<UnorderedItem<Shape, Byproduct>, N>
{
    #[inline(always)]
    fn new() -> Self {
        heapless::Vec::new()
    }

    #[inline(always)]
    fn ingress(&mut self, shape: Shape, byproduct: Byproduct) -> bool {
        let _ = self.push(UnorderedItem { shape, byproduct });
        self.len() == N
    }
}
