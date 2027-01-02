//! The 3D dimensions as they are drawn: each laid out as a flat one ([`DimFrame`]) on a plane of its
//! own through what it measures. The planes are `cad_geom::space_dimension`'s.

use cad_geom::circle_points::onto_plane;
use cad_geom::space_dimension::{angle_plane, foot_on_line, laid_flat, length_plane, middle_on};
use cad_values::{Plane, Vec2};

use super::*;
use crate::dims::DimFrame;
use crate::model::{Constraint, ConstraintKind};
use crate::wire::arc_sweep;

/// A 3D dimension as it is drawn.
#[derive(Clone, Debug)]
pub struct SeenWireDimension {
    /// The planar dimension it is shown as, with its own id, value and parameter. The indices in
    /// its kind are placeholders.
    pub shown: Constraint,
    /// The plane it is laid out on, and what it measures there.
    pub plane: Plane,
    pub frame: DimFrame,
    /// The lines its extension lines may start from, as [`crate::dim_reach`]'s.
    pub reach: [Option<(Vec2, Vec2)>; 2],
    /// The middle of the sketch's drawn 3D curves, which the value keeps clear of.
    pub away: Vec2,
}

impl Sketch {
    /// The 3D dimensions as they are drawn, seen with the eye `towards` them: a length's plane turns
    /// to face it. One whose geometry measures nothing now (an arc pulled straight) is left out.
    pub fn seen_wire_dimensions(&self, towards: Vec3) -> Vec<SeenWireDimension> {
        if !self.wire_constraints.iter().any(|c| c.kind.is_dimension()) {
            return Vec::new();
        }
        let ids = Ids::of(self);
        let drawn: Vec<Vec3> = self.wires.iter().flat_map(|w| w.fit.iter().copied()).collect();
        let seen = |c: &WireConstraint| {
            let (plane, frame, reach) = laid_out(c, &self.operand_positions(&ids, &c.kind)?, towards)?;
            let away = middle_on(&plane, drawn.iter().copied());
            Some(SeenWireDimension { shown: as_planar(c)?, plane, frame, reach, away })
        };
        self.wire_constraints.iter().filter_map(seen).collect()
    }
}

/// The plane a 3D dimension is drawn on and its frame there, its points at `at` (in
/// [`WireConstraintKind::points`] order).
fn laid_out(c: &WireConstraint, at: &[Vec3], towards: Vec3) -> Option<(Plane, DimFrame, [Option<(Vec2, Vec2)>; 2])> {
    use WireConstraintKind as W;
    let p = |i: usize| at.get(i).copied();
    let length = |ends: [Vec3; 2], along: Option<Vec3>| {
        let plane = length_plane(ends, along, towards)?;
        let [p0, p1] = ends.map(|q| plane.to_local(q));
        Some((plane, DimFrame::Linear { p0, p1, dir: Vec2::X }, [None, None]))
    };
    let angle = |a: [Vec3; 2], b: [Vec3; 2]| {
        let (plane, sweep) = angle_plane(a, b)?;
        let on = |l: [Vec3; 2]| Some((plane.to_local(l[0]), plane.to_local(l[1])));
        Some((plane, DimFrame::Angular { vertex: Vec2::ZERO, d0: Vec2::X, sweep }, [on(a), on(b)]))
    };
    let turned = |l: [Vec3; 2], reversed: bool| if reversed { [l[1], l[0]] } else { l };
    match &c.kind {
        W::Distance { .. } => length([p(0)?, p(1)?], None),
        W::AxisDistance { axis, .. } => length([p(0)?, p(1)?], Some(axis.unit())),
        W::LineDistance { .. } => length([p(0)?, foot_on_line(p(0)?, [p(1)?, p(2)?])], None),
        W::PlaneDistance { plane, .. } => {
            let (o, n) = plane.frame()?;
            length([onto_plane(p(0)?, o, n), p(0)?], Some(n))
        }
        W::Angle { a_reversed, b_reversed, .. } => angle(turned([p(0)?, p(1)?], *a_reversed), turned([p(2)?, p(3)?], *b_reversed)),
        W::PlaneAngle { plane, .. } => {
            let line = [p(0)?, p(1)?];
            angle(laid_flat(line, plane.frame()?.1), line)
        }
        W::Radius { .. } | W::Diameter { .. } | W::ArcLength { .. } => {
            let arc = arc_from_3_points(p(0)?, p(1)?, p(2)?)?;
            let plane = Plane::new(arc.center, arc.start - arc.center, arc.normal.cross(arc.start - arc.center))?;
            let (center, radius, sweep) = (Vec2::ZERO, arc.radius, arc_sweep(&arc));
            let frame = match c.kind {
                W::ArcLength { .. } => DimFrame::ArcLength { center, radius, start: 0.0, sweep },
                _ => DimFrame::Radial { center, radius, diameter: matches!(c.kind, W::Diameter { .. }), arc: Some((0.0, sweep)) },
            };
            Some((plane, frame, [None, None]))
        }
        _ => None,
    }
}

/// The planar dimension a 3D one is shown as.
fn as_planar(c: &WireConstraint) -> Option<Constraint> {
    use ConstraintKind as C;
    use WireConstraintKind as W;
    let kind = match c.kind {
        W::Distance { value, .. } | W::AxisDistance { value, .. } | W::LineDistance { value, .. } | W::PlaneDistance { value, .. } => {
            C::Distance { p: 0, q: 0, value }
        }
        W::Angle { value, .. } | W::PlaneAngle { value, .. } => C::Angle { a: 0, b: 0, value, flip: false },
        W::Radius { value, .. } => C::Radius { c: 0, value },
        W::Diameter { value, .. } => C::Diameter { c: 0, value },
        W::ArcLength { value, .. } => C::ArcLength { c: 0, value },
        _ => return None,
    };
    Some(Constraint {
        id: c.id.clone(),
        kind,
        param: c.param.clone(),
        driven: c.driven,
        driven_param: c.driven_param.clone(),
        text: None,
        tolerance: None,
        role: Default::default(),
        count: None,
    })
}
