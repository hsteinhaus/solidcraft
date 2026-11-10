//! A fillet along a wall whose chain crosses an existing smaller round (Pixracer_Basis Fillet1):
//! the R1.5 ball doesn't fit the R0.8 round between floor and rib, so, as Fusion does, the round
//! gives way to the wall's fillets and is rolled again against them (its corner with them).

use serde_json::{Value, json};
use solidcore_record::Vec3;
use solidcraft_geom::prelude::*;

use crate::Session;

fn run(s: &mut Session, command: &str, params: Value) -> Value {
    s.execute(command, &params).unwrap_or_else(|e| panic!("{command}: {e}"))
}

/// Pixracer_Basis around (-35, -16.9, 1.35) before Fillet1: walls x = -35 and y = -35, floor z =
/// 1.2, the rib (an R12.7 cylinder on the diagonal, axis through (0, 0, -0.5)) and the R0.8 round
/// between floor and rib.
fn wall_floor_rib_round() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"corner": [-36.2, -36.2, 0], "length": 26.2, "width": 36.2, "height": 20, "body_name": "Basis"}));
    run(&mut s, "solid.box", json!({"corner": [-35, -35, 1.2], "length": 30, "width": 40, "height": 30, "operation": "cut"}));
    run(
        &mut s,
        "solid.cylinder",
        json!({"radius": 12.7, "height": 60, "base": [0, 0, -0.5], "axis": [-1, -1, 0], "operation": "new", "body_name": "Rib"}),
    );
    run(&mut s, "solid.box", json!({"corner": [-35, -35, 1.2], "length": 25, "width": 35, "height": 25, "operation": "new", "body_name": "Clip"}));
    run(&mut s, "solid.combine", json!({"target": "Rib", "tools": ["Clip"], "operation": "intersect"}));
    run(&mut s, "solid.combine", json!({"target": "Basis", "tools": ["Rib"], "operation": "join"}));
    run(&mut s, "solid.fillet", json!({"body": "Basis", "radius": "0.8 mm", "tangent_chain": false, "edges": [[-30, -12.2, 1.2]]}));
    s
}

/// The wall's floor edge, its edge on the R0.8 round and its edge on the rib rounded R1.5 (Fusion's
/// picks): Fusion's result there (its body after Fillet1, at39) — the wall–floor round ends at y =
/// -14.4555, and the R0.8 round, rolled again, ends in an R0.8 circle in x = -33.5 tangent to the
/// floor and to it.
#[test]
fn a_wall_fillet_over_a_smaller_round_rolls_the_round_again_as_fusion_does() {
    let mut s = wall_floor_rib_round();
    let edges = json!([[-35, -8, 1.2], [-35.0, -16.960473707785034, 1.384159712864395], [-35.0, -21.01579825065535, 7.469382078731885]]);
    run(&mut s, "solid.fillet", json!({"body": "Basis", "radius": "1.5 mm", "tangent_chain": false, "edges": edges}));
    let st = s.model.state();
    let body = &st.body("Basis").unwrap().body;
    assert!(body.validity().is_empty(), "{:?}", body.validity());
    let vertices: Vec<Vec3> = body.record().vertices.iter().map(|v| Vec3::new(v.point[0], v.point[1], v.point[2])).collect();
    for want in [Vec3::new(-33.5, -14.4555, 1.2), Vec3::new(-33.5, -15.2275, 1.7899), Vec3::new(-35.0, -13.9347, 2.7)] {
        assert!(vertices.iter().any(|v| v.dist(want) < 1e-3), "no vertex at {want:?}");
    }
    let surfaces: Vec<_> = (0..body.face_count()).filter_map(|f| solidcraft_kernel::face_surface(body, f)).collect();
    let wall_floor = surfaces.iter().any(|s| match s {
        solidcraft_kernel::FaceSurface::Cylinder { origin, axis, radius } => {
            (radius - 1.5).abs() < 1e-6 && axis.cross(Vec3::Y).len() < 1e-9 && (origin.x + 33.5).abs() < 1e-6 && (origin.z - 2.7).abs() < 1e-6
        }
        _ => false,
    });
    assert!(wall_floor, "the wall–floor R1.5 round: {surfaces:?}");
    let circles: Vec<_> = (0..body.edge_count()).filter_map(|e| solidcraft_kernel::edge_circle(body, e)).collect();
    let rolled = circles
        .iter()
        .any(|c| (c.radius - 0.8).abs() < 1e-6 && c.center.dist(Vec3::new(-33.5, -14.4555, 2.0)) < 1e-3 && c.axis.cross(Vec3::X).len() < 1e-9);
    assert!(rolled, "the R0.8 round rolled again ends in x = -33.5: {circles:?}");
}
