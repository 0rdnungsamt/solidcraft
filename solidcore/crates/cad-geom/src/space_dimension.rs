//! The plane a dimension between points and lines in space is drawn on, so that it can be laid out
//! there as a flat one: through what it measures, and turned to the eye where that leaves a choice.

use std::f64::consts::TAU;

use cad_values::{Plane, Vec2, Vec3};

use crate::circle_points::SpaceCircle;
use crate::det::DetMath;
use crate::plane_geom::PlaneGeom;
use crate::vec_geom::Vec3Geom;

/// The plane of a length measured from `ends[0]` to `ends[1]`, its x along the measured direction:
/// `along`, or from the one end to the other. It holds both ends. Where they lie along that
/// direction it may still turn about it, and it faces `towards`, the way to the eye.
#[must_use]
pub fn length_plane(ends: [Vec3; 2], along: Option<Vec3>, towards: Vec3) -> Option<Plane> {
    let way = ends[1] - ends[0];
    // Two ends at one place, measured along no direction: any one across the view will do.
    let x = match along {
        Some(along) => along.normalized()?,
        None => way.normalized().unwrap_or_else(|| towards.any_perp()),
    };
    let aside = way - x * way.dot(x);
    let across = towards.cross(x);
    let y = if aside.len() > 1e-9 * way.len().max(1.0) {
        aside
    } else if across.len() > 1e-9 * towards.len() {
        across
    } else {
        x.any_perp()
    };
    let y = if x.cross(y).dot(towards) < 0.0 { -y } else { y };
    Plane::new(ends[0], x, y)
}

/// The angle between two directed lines, each from its first point to its second: the plane it
/// opens in, at the point of the first line nearest the second with x along the first, and how far
/// it opens from there towards the second (radians, 0 to π). Lines that do not meet are measured as
/// if the second were moved to the first.
#[must_use]
pub fn angle_plane(a: [Vec3; 2], b: [Vec3; 2]) -> Option<(Plane, f64)> {
    let (u, v) = ((a[1] - a[0]).normalized()?, (b[1] - b[0]).normalized()?);
    let n = u.cross(v);
    let sweep = n.len().det_atan2(u.dot(v));
    // Parallel lines meet nowhere and open in no one plane.
    if n.len() < 1e-9 {
        return Some((Plane::new(a[0], u, u.any_perp())?, sweep));
    }
    let at = a[0] + u * ((b[0] - a[0]).cross(v).dot(n) / n.len2());
    Some((Plane::new(at, u, n.cross(u))?, sweep))
}

/// The line `line` laid flat on a plane with the unit normal `normal`, from its own start: what its
/// angle to the plane is measured from. One square to the plane is laid along any direction in it.
#[must_use]
pub fn laid_flat([from, to]: [Vec3; 2], normal: Vec3) -> [Vec3; 2] {
    let way = to - from;
    let flat = way - normal * way.dot(normal);
    let flat = if flat.len() > 1e-9 * way.len() {
        flat
    } else {
        normal.any_perp() * way.len()
    };
    [from, from + flat]
}

/// The circular arc from `start` through `through` to `end`: the plane it lies in, at its centre with
/// x towards `start`, its radius, and its sweep from there, counter-clockwise (radians, 0 to 2π).
/// `None` where the three lie on one line, which they do not yet where `through` is only very near
/// an end.
#[must_use]
pub fn arc_plane(start: Vec3, through: Vec3, end: Vec3) -> Option<(Plane, f64, f64)> {
    let circle = SpaceCircle::through_apart(start, through, end, 1e-9)?;
    let out = start - circle.centre;
    let plane = Plane::new(circle.centre, out, circle.normal.cross(out))?;
    let to = plane.to_local(end);
    Some((plane, circle.radius, to.y.det_atan2(to.x).rem_euclid(TAU)))
}

/// The point of the infinite line through `line` nearest `p`; its first point where its two are one.
#[must_use]
pub fn foot_on_line(p: Vec3, [a, b]: [Vec3; 2]) -> Vec3 {
    (b - a).normalized().map_or(a, |u| a + u * (p - a).dot(u))
}

/// The middle of `points` as seen on `plane`, zero for none.
#[must_use]
pub fn middle_on(plane: &Plane, points: impl IntoIterator<Item = Vec3>) -> Vec2 {
    let (sum, n) = points
        .into_iter()
        .fold((Vec3::ZERO, 0.0), |(sum, n), p| (sum + p, n + 1.0));
    if n > 0.0 {
        plane.to_local(sum / n)
    } else {
        Vec2::ZERO
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EYE: Vec3 = Vec3::new(0.3, -0.8, 0.5);

    fn on(plane: &Plane, p: Vec3) -> bool {
        plane.height(p).abs() < 1e-9
    }

    #[test]
    fn a_length_is_measured_along_x_on_a_plane_facing_the_eye() {
        let ends = [Vec3::new(6.0, 9.0, 14.0), Vec3::new(37.0, 28.0, 33.0)];
        let plane = length_plane(ends, None, EYE).unwrap();
        let [a, b] = ends.map(|p| plane.to_local(p));
        assert!(a.x.abs() < 1e-9 && a.y.abs() < 1e-9 && b.y.abs() < 1e-9);
        assert!((b.x - ends[0].dist(ends[1])).abs() < 1e-9);
        // Nothing turned about the measured line looks nearer the eye.
        let most = (EYE - plane.x * EYE.dot(plane.x)).normalized().unwrap();
        assert!((plane.normal().dot(most) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn a_length_along_an_axis_keeps_both_ends_on_its_plane() {
        let ends = [Vec3::new(6.0, 9.0, 14.0), Vec3::new(37.0, 28.0, 33.0)];
        for eye in [EYE, -EYE] {
            let plane = length_plane(ends, Some(Vec3::Z), eye).unwrap();
            assert!(on(&plane, ends[0]) && on(&plane, ends[1]));
            assert!((plane.to_local(ends[1]).x - 19.0).abs() < 1e-9);
            assert!(plane.normal().dot(eye) > 0.0);
        }
    }

    #[test]
    fn a_length_looked_at_end_on_and_one_of_nothing_still_have_a_plane() {
        let a = Vec3::new(1.0, 2.0, 3.0);
        assert!(length_plane([a, a + EYE * 7.0], None, EYE).is_some());
        assert!(length_plane([a, a], None, EYE).is_some());
        assert!(length_plane([a, a], Some(Vec3::ZERO), EYE).is_none());
    }

    #[test]
    fn an_angle_opens_from_the_first_line_to_the_second() {
        let corner = Vec3::new(37.0, 9.0, 14.0);
        let (u, v) = (Vec3::new(-1.0, 0.0, 0.0), Vec3::new(-1.0, 1.0, 1.0));
        // The second line starts away from the corner, and passes it 5 to the side.
        let side = u.cross(v).normalized().unwrap() * 5.0;
        for off in [Vec3::ZERO, side] {
            let (plane, sweep) = angle_plane(
                [corner - u * 4.0, corner + u * 31.0],
                [corner + off + v * 2.0, corner + off + v * 9.0],
            )
            .unwrap();
            assert!(plane.origin.dist(corner) < 1e-9, "{:?}", plane.origin);
            assert!((sweep - 2.0_f64.sqrt().det_atan2(1.0)).abs() < 1e-12);
            let d = plane.dir_to_local(v.normalized().unwrap());
            assert!((d.y.det_atan2(d.x) - sweep).abs() < 1e-12);
        }
        let (_, straight) = angle_plane([corner, corner + u], [corner, corner - u]).unwrap();
        assert!((straight - std::f64::consts::PI).abs() < 1e-12);
        assert!(angle_plane([corner, corner], [corner, corner + u]).is_none());
    }

    #[test]
    fn an_arc_runs_from_x_through_its_middle_point() {
        let c = Vec3::new(4.0, -2.0, 7.0);
        let (x, y) = (Vec3::new(0.6, 0.0, 0.8), Vec3::Y);
        let at =
            |deg: f64| c + (x * deg.to_radians().det_cos() + y * deg.to_radians().det_sin()) * 5.0;
        for (through, end) in [(40.0, 70.0), (100.0, 250.0), (-40.0, -70.0)] {
            let (plane, radius, sweep) = arc_plane(at(0.0), at(through), at(end)).unwrap();
            assert!(plane.origin.dist(c) < 1e-9 && (radius - 5.0).abs() < 1e-9);
            assert!(
                (sweep - end.abs().to_radians()).abs() < 1e-9,
                "{sweep} for {end}"
            );
            assert!(plane.to_world(Vec2::new(5.0, 0.0)).dist(at(0.0)) < 1e-9);
        }
        assert!(arc_plane(c, c + x, c + x * 2.0).is_none());
        // Its middle point pulled almost onto its end: still the half circle it was.
        let end = Vec3::new(-10.0, 0.0, 0.0);
        let (plane, radius, sweep) = arc_plane(-end, end + Vec3::Y * 1e-6, end).unwrap();
        assert!(plane.origin.len() < 1e-6 && (radius - 10.0).abs() < 1e-6);
        assert!((sweep - std::f64::consts::PI).abs() < 1e-6, "{sweep}");
    }

    #[test]
    fn a_line_is_laid_flat_from_its_start() {
        let from = Vec3::new(1.0, 2.0, 3.0);
        assert!(
            laid_flat([from, from + Vec3::new(3.0, 4.0, 7.0)], Vec3::Z)[1]
                .dist(from + Vec3::new(3.0, 4.0, 0.0))
                < 1e-12
        );
        let up = laid_flat([from, from + Vec3::Z * 7.0], Vec3::Z)[1] - from;
        assert!(up.z.abs() < 1e-12 && up.len() > 1.0);
    }

    #[test]
    fn a_foot_lies_square_below_its_point_past_the_lines_end_too() {
        let line = [Vec3::new(0.0, 0.0, 2.0), Vec3::new(5.0, 0.0, 2.0)];
        assert!(
            foot_on_line(Vec3::new(9.0, 3.0, 6.0), line).dist(Vec3::new(9.0, 0.0, 2.0)) < 1e-12
        );
        assert_eq!(foot_on_line(Vec3::X, [line[0], line[0]]), line[0]);
    }

    #[test]
    fn the_middle_is_read_on_the_plane() {
        let m = middle_on(
            &Plane::XY,
            [Vec3::new(1.0, 2.0, 9.0), Vec3::new(3.0, 6.0, 1.0)],
        );
        assert_eq!(m, Vec2::new(2.0, 4.0));
        assert_eq!(middle_on(&Plane::XY, []), Vec2::ZERO);
    }
}
