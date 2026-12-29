//! Changes of support along a rim and at the ends of a fillet.
use std::f64::consts::{FRAC_PI_2, FRAC_PI_8, PI, SQRT_2};

use springrep::{
    blend::{chamfer, fillet, fillet_edges},
    boolean::{difference, union},
    check,
    distance::Nearest,
    geom::Curve,
    math::{Frame, Vec2, Vec3},
    measure,
    profile::{NamedSegment as S, Profile},
    sweep::extrude,
    tol,
    topo::{Brep, EdgeId},
};

fn up(z: f64) -> Frame {
    Frame::new(Vec3::new(0., 0., z), Vec3::Z, Vec3::X).unwrap()
}

fn along_x(x: f64) -> Frame {
    Frame::new(Vec3::new(x, 0., 0.), Vec3::X, Vec3::Y).unwrap()
}

fn between(body: &Brep, on: impl Fn(Vec3) -> bool) -> Vec<EdgeId> {
    body.edge_ids()
        .filter(|&e| {
            let edge = body.edge(e);
            [edge.start, edge.end]
                .into_iter()
                .all(|v| on(body.vertex(v).point))
        })
        .collect()
}

fn setback(body: &Brep, p: Vec3, want: f64) {
    let got = Nearest::boundary(body).unwrap().to(p).unwrap().distance;
    assert!(
        (got - want).abs() <= tol::LINEAR,
        "at {p:?}, got {got}, expected {want}"
    );
}

#[test]
fn a_round_follows_the_chamfer_from_a_straight_wall_onto_a_half_cylinder() {
    let p = Vec2::new;
    let rim = Profile::outline(vec![
        S::line(p(0., -5.), p(12., -5.), "wall"),
        S::arc(p(12., 0.), 5., -FRAC_PI_2, PI, "wall"),
        S::line(p(12., 5.), p(0., 5.), "wall"),
        S::arc(p(0., 0.), 5., FRAC_PI_2, PI, "wall"),
    ]);
    let base = extrude(&rim, &up(0.), 8., "plate").unwrap();
    let bevel = chamfer(&base, &[("plate.end", "plate.wall")], 2., "slope").unwrap();
    let edges = between(&bevel, |p| (p.z - 6.).abs() < tol::LINEAR);
    assert_eq!(edges.len(), 4);
    let round = fillet_edges(&bevel, &edges, 1., "round").unwrap();
    assert!(check::check(&round).is_empty());
    assert!(measure::volume(&round) < measure::volume(&bevel));
    // In a section normal to the rim, the centre stands a unit off each
    // side of a 135 degree corner. Check straight, joint and circular arc.
    for (x, y) in [(6., -5.), (12., -5.), (17., 0.)] {
        setback(&round, Vec3::new(x, y, 6.), FRAC_PI_8.cos().recip() - 1.);
    }
}

#[test]
fn an_inside_round_dies_out_where_a_tangent_cut_meets_a_second_cylinder() {
    let p = Vec2::new;
    let a = extrude(&Profile::rect(p(-1., 0.), 2., 2.), &up(-2.), 5., "wall").unwrap();
    let b = extrude(&Profile::rect(p(0., 0.), 2., 2.), &up(0.), 3., "ledge").unwrap();
    let stock = union(&a, &b).unwrap();
    // Both cuts pass through the origin. Only the upright one is tangent to x = 0.
    let roof = extrude(&Profile::circle(p(-3., 4.), 10.), &along_x(-3.), 5., "roof").unwrap();
    let stock = difference(&stock, &roof).unwrap();
    let cutter = extrude(&Profile::circle(p(1.25, 0.), 2.5), &up(-3.), 7., "cut").unwrap();
    let stock = difference(&stock, &cutter).unwrap();
    let edges = between(&stock, |p| {
        p.x.abs() < tol::LINEAR && p.z.abs() < tol::LINEAR
    });
    assert_eq!(edges.len(), 1);
    let r = 0.2;
    let round = fillet_edges(&stock, &edges, r, "round").unwrap();
    assert!(check::check(&round).is_empty());
    // Less than the complete quarter round carried along the unit edge.
    let added = measure::volume(&round) - measure::volume(&stock);
    assert!(0. < added && added < r * r * (1. - PI / 4.));
    setback(&round, Vec3::new(0., 0.9, 0.), r * (SQRT_2 - 1.));
}

// A hub lying across the top of a base. The straight edges under its
// ends lead onto the rounded rim, where the cuts meet an intersection
// curve of the rim and the hub. Both directions of that curve occur.
fn round_under_hub(base: &Brep, half: f64, height: f64, r: f64) {
    let hub = extrude(
        &Profile::circle(Vec2::new(0., height), 10.),
        &along_x(-half),
        2. * half,
        "hub",
    )
    .unwrap();
    let stock = union(base, &hub).unwrap();
    let edges: Vec<_> = between(&stock, |p| {
        p.z.abs() < tol::LINEAR && (p.x.abs() - half).abs() < tol::LINEAR
    })
    .into_iter()
    .filter(|&e| matches!(stock.edge(e).curve, Some(Curve::Line(_))))
    .collect();
    assert_eq!(edges.len(), 2);
    let round = fillet_edges(&stock, &edges, r, "foot").unwrap();
    assert!(check::check(&round).is_empty());
    assert!(measure::volume(&round) > measure::volume(&stock));
    for x in [-half, half] {
        setback(&round, Vec3::new(x, 0., 0.), r * (SQRT_2 - 1.));
    }
}

#[test]
fn a_round_under_a_crosswise_hub_continues_onto_the_rim_of_a_disc() {
    let disc = extrude(&Profile::circle(Vec2::ZERO, 16.), &up(-5.), 5., "disc").unwrap();
    let disc = fillet(&disc, &[("disc.end", "disc.side")], 2., "rim").unwrap();
    round_under_hub(&disc, 4., 1., 1.);
}

#[test]
fn the_crossing_on_a_rounded_corner_must_lie_on_the_arc() {
    let base = extrude(&Profile::rect(Vec2::ZERO, 20., 12.), &up(-5.), 5., "base").unwrap();
    let uprights: Vec<_> = base
        .edge_ids()
        .filter(|&e| {
            let edge = base.edge(e);
            (base.vertex(edge.start).point.z - base.vertex(edge.end).point.z).abs() > tol::LINEAR
        })
        .collect();
    let base = fillet_edges(&base, &uprights, 5., "corners").unwrap();
    let rim = between(&base, |p| p.z.abs() < tol::LINEAR);
    let base = fillet_edges(&base, &rim, 2., "rim").unwrap();
    // The hub ends just beyond the straight part of the rim. The foot moves
    // from the flat onto the corner round across one quarter of a circle.
    round_under_hub(&base, 6., 2.5, 1.5);
}
