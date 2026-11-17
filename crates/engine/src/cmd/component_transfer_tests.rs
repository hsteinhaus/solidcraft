use super::*;

fn run(s: &mut Session, command: &str, params: Value) -> Value {
    s.execute(command, &params).unwrap()
}

fn transferred_profile(revolve: bool) -> (Session, u64, u64, solidcraft_kernel::Body) {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane":if revolve { "XZ" } else { "XY" },"name":"Profile"}));
    run(&mut s, "sketch.rectangle.two_point", json!({"p0":[20,0],"p1":[30,5]}));
    run(&mut s, "sketch.finish", json!({}));
    if revolve {
        run(&mut s, "solid.revolve", json!({"axis":"y","angle":"360 deg","body_name":"Part"}));
    } else {
        run(&mut s, "solid.extrude", json!({"distance":10,"body_name":"Part"}));
    }
    let original = s.world_state().unwrap().body("Part").unwrap().body.clone();
    let created = run(&mut s, "component.from_bodies", json!({"bodies":["Part"]}));
    let component = created["components"][0]["component"].as_u64().unwrap();
    let occurrence = s.doc.occurrences.iter().find(|o| o.component == component).unwrap().id;
    run(&mut s, "component.move_sketches", json!({"sketches":["Profile"],"component":component}));
    run(&mut s, "occurrence.ground", json!({"occurrence":occurrence,"grounded":false}));
    (s, component, occurrence, original)
}

fn check_captured_profile_transfer(revolve: bool) {
    let (mut s, _, occurrence, original) = transferred_profile(revolve);
    let before = s.doc.to_json();
    let matrix = solidcraft_doc::rigid(Vec3::new(40.0, 0.0, 0.0), Vec3::ZERO, Vec3::X, std::f64::consts::FRAC_PI_4);
    let expected = solidcraft_kernel::transform_matrix(&original, matrix).unwrap();
    let expected_bounds = expected.exact_bounds().unwrap();
    let assert_pose = |s: &Session| {
        let state = s.world_state().unwrap();
        let body = &state.body("Part").unwrap().body;
        let bounds = body.exact_bounds().unwrap();
        assert!(bounds.min.dist(expected_bounds.min) < 0.002, "minimum: {bounds:?}, expected {expected_bounds:?}");
        assert!(bounds.max.dist(expected_bounds.max) < 0.002, "maximum: {bounds:?}, expected {expected_bounds:?}");
        let measured = solidcraft_kernel::measure(body).unwrap();
        let expected_measure = solidcraft_kernel::measure(&expected).unwrap();
        assert!((measured.volume - expected_measure.volume).abs() < 1e-5);
        assert!(measured.centroid.dist(expected_measure.centroid) < 1e-5);
    };
    run(&mut s, "occurrence.move", json!({"occurrence":occurrence,"translate":[40,0,0],"axis":[1,0,0],"angle":"45 deg","capture":false}));
    assert_pose(&s);
    let undo = s.undo.len();
    run(&mut s, "component.capture_position", json!({}));
    assert_eq!(s.undo.len(), undo + 1);
    assert!(s.pending_moves.is_empty());
    assert_pose(&s);
    let mut reopened = Session { doc: solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap().into(), ..Session::default() };
    reopened.refresh();
    assert_pose(&reopened);
    run(&mut s, "edit.undo", json!({}));
    assert_eq!(s.doc.to_json(), before);
    run(&mut s, "edit.redo", json!({}));
    assert_pose(&s);
}

#[test]
fn capture_transferred_extrusion_with_its_source_sketch_moves_once() {
    check_captured_profile_transfer(false);
}

#[test]
fn capture_transferred_revolve_with_its_source_sketch_moves_once() {
    check_captured_profile_transfer(true);
}

#[test]
fn transferred_profile_frame_follows_transfer_edits_suppression_and_rollback() {
    let (mut s, component, occurrence, _) = transferred_profile(false);
    let creator = s.model.state().body("Part").unwrap().feature;
    let transfer = s.doc.features.iter().find(|f| matches!(f.kind, FeatureKind::BodyTransfer { .. })).unwrap().id;
    run(&mut s, "occurrence.move", json!({"occurrence":occurrence,"translate":[40,0,0]}));
    let assert_x = |s: &Session, local: f64, owner: u64| {
        let source = s.model.result(creator).unwrap().state.body("Part").unwrap().body.exact_bounds().unwrap();
        assert!((source.min.x - local).abs() < 1e-6, "source frame: {source:?}");
        let state = s.world_state().unwrap();
        let body = state.body("Part").unwrap();
        assert_eq!(body.component, owner);
        assert!((body.body.exact_bounds().unwrap().min.x - 60.0).abs() < 1e-6);
    };
    assert_x(&s, 20.0, component);
    s.doc_mut().feature_mut(transfer).unwrap().suppressed = true;
    s.refresh();
    assert_x(&s, 60.0, 0);
    s.doc_mut().feature_mut(transfer).unwrap().suppressed = false;
    s.refresh();
    assert_x(&s, 20.0, component);
    let boundary = s.doc.feature_index(transfer);
    s.doc_mut().marker = boundary;
    s.refresh();
    assert_x(&s, 60.0, 0);
    s.doc_mut().marker = None;
    s.refresh();
    assert_x(&s, 20.0, component);
    if let FeatureKind::BodyTransfer { transform, .. } = &mut s.doc_mut().feature_mut(transfer).unwrap().kind {
        *transform = solidcraft_doc::rigid(Vec3::new(-7.0, 0.0, 0.0), Vec3::ZERO, Vec3::Z, 0.0);
    }
    s.refresh();
    assert_x(&s, 27.0, component);
    let mut reopened = Session { doc: solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap().into(), ..Session::default() };
    reopened.refresh();
    assert_x(&reopened, 27.0, component);
}

#[test]
fn capturing_one_transferred_profile_instance_keeps_its_peer_in_place() {
    let (mut s, _, occurrence, _) = transferred_profile(false);
    run(&mut s, "occurrence.copy", json!({"occurrence":occurrence,"translate":[100,0,0]}));
    run(&mut s, "occurrence.move", json!({"occurrence":occurrence,"translate":[40,0,0],"capture":false}));
    run(&mut s, "component.capture_position", json!({}));
    let state = s.world_state().unwrap();
    let mut xs: Vec<f64> = state.bodies.iter().map(|body| body.body.exact_bounds().unwrap().min.x).collect();
    xs.sort_by(f64::total_cmp);
    assert_eq!(xs.len(), 2);
    assert!((xs[0] - 60.0).abs() < 1e-6 && (xs[1] - 120.0).abs() < 1e-6, "{xs:?}");
}

/// A sketch's links to another component read through the frame pinned for that component
/// (`link_frames`, set in place on sketch.edit), as Fusion evaluated them when the sketch was
/// made, not through the placements now: the projected point stays where it was in the sketch
/// when the sketch's own component moves, follows an edit of its source, and is kept on reopen.
#[test]
fn a_sketchs_pinned_link_frame_keeps_its_projections_where_they_were_made() {
    let mut s = Session::default();
    run(&mut s, "parameters.add", json!({"name":"X","expression":"5 mm"}));
    run(&mut s, "component.create", json!({"name":"Src","grounded":false}));
    run(&mut s, "sketch.create", json!({"plane":"XY","name":"S"}));
    run(&mut s, "sketch.circle.center", json!({"center":[5,0],"radius":2,"id":"c"}));
    run(&mut s, "sketch.dimension", json!({"entities":["origin","c.center"],"type":"horizontal","value":"X"}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "component.activate", json!({"component":0}));
    let dst = run(&mut s, "component.create", json!({"name":"Dst","grounded":false}))["occurrence"].as_u64().unwrap();
    run(&mut s, "sketch.create", json!({"plane":"XY","name":"T"}));
    let point =
        run(&mut s, "sketch.project", json!({"refs":[{"sketch":"S","point":"c.center"}]}))["links"][0]["points"][0].as_str().unwrap().to_string();
    run(&mut s, "sketch.finish", json!({}));
    // pinned in place, as made: both placements at identity
    run(&mut s, "sketch.edit", json!({"sketch":"T","link_frames":{"Src":[[1,0,0,0],[0,1,0,0],[0,0,1,0]]}}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "component.activate", json!({"component":0}));
    run(&mut s, "occurrence.move", json!({"occurrence":dst,"translate":[7,3,0],"axis":[0,0,1],"angle":"30 deg"}));
    let local = |s: &Session| {
        let st = s.model.state();
        let t = st.sketch(s.doc.find_feature("T").unwrap().id).unwrap();
        t.sketch.point(t.sketch.resolve_point(&point).unwrap()).unwrap()
    };
    let q = local(&s);
    assert!((q.x - 5.0).abs() < 1e-9 && q.y.abs() < 1e-9, "{q:?}");
    run(&mut s, "parameters.change", json!({"name":"X","expression":"8 mm"}));
    let q = local(&s);
    assert!((q.x - 8.0).abs() < 1e-9 && q.y.abs() < 1e-9, "follows its source: {q:?}");
    let reopened = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
    let q = local(&reopened);
    assert!((q.x - 8.0).abs() < 1e-9 && q.y.abs() < 1e-9, "reopened: {q:?}");
}

/// A sketch can pin one placement's frame (`link_frames` keyed by its occurrence path, as
/// joint.inspect prints it): a face projected from a component's second placement stays where
/// it was made when that placement moves, while the unpinned first placement's projection
/// follows its move; the pin is kept on reopen.
#[test]
fn a_sketchs_pinned_placement_frame_keeps_that_placements_projections() {
    let mut s = Session::default();
    let part = run(&mut s, "component.create", json!({"name":"Part","grounded":false}));
    run(&mut s, "solid.box", json!({"length":20,"width":20,"height":10,"body_name":"Block"}));
    run(&mut s, "component.activate", json!({"component":0}));
    run(&mut s, "occurrence.copy", json!({"component":part["component"],"translate":[50,0,0]}));
    let first = part["occurrence"].as_u64().unwrap();
    let copy = s.doc.occurrences.iter().find(|o| o.component == part["component"].as_u64().unwrap() && o.id != first).unwrap().id;
    run(&mut s, "component.create", json!({"name":"Dst","grounded":false}));
    let pin = json!({"Part:2":[[1,0,0,50],[0,1,0,0],[0,0,1,0]]});
    let id = run(&mut s, "sketch.create", json!({"plane":"XY","offset":10,"name":"T","link_frames":pin}))["sketch"].as_u64().unwrap();
    let refs = json!([{"body":"Block","face":[10,10,10]},{"body":"Block (Part:2)","face":[60,10,10]}]);
    let projected = run(&mut s, "sketch.project", json!({"refs":refs}));
    assert_eq!(projected["links"].as_array().map(Vec::len), Some(2), "{projected}");
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "component.activate", json!({"component":0}));
    run(&mut s, "occurrence.move", json!({"occurrence":copy,"translate":[0,15,0],"capture":true}));
    run(&mut s, "occurrence.move", json!({"occurrence":first,"translate":[0,30,0],"capture":true}));
    // Each link's points: (body read, x from, y from), 20 mm squares.
    let check = |s: &Session, what: &str| {
        let state = s.model.state();
        let ss = state.sketch(id).unwrap();
        let sk = &ss.sketch;
        for (body, x, y) in [("Block", 0.0, 30.0), ("Block (Part:2)", 50.0, 0.0)] {
            let l = sk.links.iter().find(|l| l.source.bodies() == [body]).unwrap_or_else(|| panic!("{what}: no link to {body}"));
            assert!(!l.lost, "{what}: {l:?}");
            let points: Vec<_> = sk.link_points(&l.id).into_iter().filter_map(|p| sk.points.get(p)).map(|p| ss.plane.to_world(p.pos)).collect();
            assert!(!points.is_empty());
            assert!(points.iter().all(|p| p.x > x - 0.1 && p.x < x + 20.1 && p.y > y - 0.1 && p.y < y + 20.1), "{what}, {body}: {points:?}");
        }
    };
    check(&s, "moved");
    let reopened = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
    check(&reopened, "reopened");
    // Cleared on sketch.edit, the copy's projection follows its placement again.
    run(&mut s, "sketch.edit", json!({"sketch":"T","link_frames":{}}));
    run(&mut s, "sketch.finish", json!({}));
    let state = s.model.state();
    let ss = state.sketch(id).unwrap();
    let l = ss.sketch.links.iter().find(|l| l.source.bodies() == ["Block (Part:2)"]).unwrap();
    assert!(ss.sketch.link_points(&l.id).into_iter().filter_map(|p| ss.sketch.points.get(p)).all(|p| ss.plane.to_world(p.pos).y > 14.9));
}

/// A pinned placement moved into another component (occurrence.reparent) keeps its pin: the
/// path follows it, the frame stays (the placement stays where it is in the world), and its
/// projection stays when it moves after. A pinned placement deleted fails the sketch.
#[test]
fn a_pinned_placement_moved_into_another_component_keeps_its_pin() {
    let mut s = Session::default();
    let part = run(&mut s, "component.create", json!({"name":"Part","grounded":false}));
    run(&mut s, "solid.box", json!({"length":20,"width":20,"height":10,"body_name":"Block"}));
    run(&mut s, "component.activate", json!({"component":0}));
    run(&mut s, "occurrence.copy", json!({"component":part["component"],"translate":[50,0,0]}));
    run(&mut s, "occurrence.copy", json!({"component":part["component"],"translate":[100,0,0]}));
    let pc = part["component"].as_u64().unwrap();
    let copy = s.doc.occurrences.iter().find(|o| o.component == pc && o.name == "Part:2").unwrap().id;
    let holder = run(&mut s, "component.create", json!({"name":"Holder","grounded":false}));
    let holder_occ = holder["occurrence"].as_u64().unwrap();
    run(&mut s, "component.activate", json!({"component":0}));
    run(&mut s, "occurrence.move", json!({"occurrence":holder_occ,"translate":[5,7,0],"axis":[0,0,1],"angle":"30 deg","capture":true}));
    run(&mut s, "component.create", json!({"name":"Dst","grounded":false}));
    let m2 = json!([[1, 0, 0, 50], [0, 1, 0, 0], [0, 0, 1, 0]]);
    let pins = json!({"Part:2":m2,"Part:3":[[1,0,0,100],[0,1,0,0],[0,0,1,0]]});
    let id = run(&mut s, "sketch.create", json!({"plane":"XY","offset":10,"name":"T","link_frames":pins}))["sketch"].as_u64().unwrap();
    run(&mut s, "sketch.project", json!({"refs":[{"body":"Block (Part:2)","face":[60,10,10]}]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "component.activate", json!({"component":0}));
    let pinned = |s: &Session| s.doc.feature(id).unwrap().link_placement_frames.iter().find(|(path, _)| path.last() == Some(&copy)).cloned().unwrap();
    let before = pinned(&s);
    run(&mut s, "occurrence.reparent", json!({"occurrence":copy,"parent":"Holder"}));
    assert_eq!(pinned(&s), (vec![holder_occ, copy], before.1));
    run(&mut s, "occurrence.move", json!({"occurrence":copy,"path":[holder_occ,copy],"translate":[0,15,0],"capture":true}));
    let check = |s: &Session, what: &str| {
        let state = s.model.state();
        let ss = state.sketch(id).unwrap_or_else(|| panic!("{what}: {:?}", s.model.result(id)));
        let l = &ss.sketch.links[0];
        assert!(!l.lost, "{what}: {l:?}");
        let points: Vec<_> =
            ss.sketch.link_points(&l.id).into_iter().filter_map(|p| ss.sketch.points.get(p)).map(|p| ss.plane.to_world(p.pos)).collect();
        assert!(!points.is_empty());
        assert!(points.iter().all(|p| p.x > 49.9 && p.x < 70.1 && p.y > -0.1 && p.y < 20.1), "{what}: {points:?}");
    };
    check(&s, "reparented and moved");
    check(&Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap()), "reopened");
    // The other pinned placement deleted: the sketch fails, naming the lost pin.
    run(&mut s, "selection.delete", json!({"occurrences":["Part:3"]}));
    let error = s.model.result(id).and_then(|r| r.error.clone()).expect("a lost pin fails the sketch");
    assert!(error.contains("pinned placement"), "{error}");
}

#[test]
fn a_profile_without_a_body_transfer_keeps_its_live_component_frame() {
    let mut s = Session::default();
    let created = run(&mut s, "component.create", json!({"name":"Source","grounded":false}));
    let occurrence = created["occurrence"].as_u64().unwrap();
    run(&mut s, "sketch.create", json!({"plane":"XY","name":"Profile"}));
    run(&mut s, "sketch.rectangle.two_point", json!({"p0":[0,0],"p1":[10,20]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "component.activate", json!({"component":0}));
    run(&mut s, "solid.extrude", json!({"sketch":"Profile","distance":5,"body_name":"Part"}));
    run(&mut s, "occurrence.move", json!({"occurrence":occurrence,"translate":[40,0,0]}));
    let state = s.world_state().unwrap();
    let body = state.body("Part").unwrap();
    assert_eq!(body.component, 0);
    assert!((body.body.exact_bounds().unwrap().min.x - 40.0).abs() < 1e-6);
}

#[test]
fn recorded_assignment_preserves_sample_joined_material_and_timeline() {
    let mut s = Session::default();
    s.run_script(&crate::sample::script()).unwrap();
    let before = s.model.state();
    assert_eq!(before.bodies.len(), 1);
    let volume = solidcraft_kernel::measure(&before.body("Plate").unwrap().body).unwrap().volume;
    let created = run(&mut s, "component.from_bodies", json!({"bodies":["Plate"]}));
    let to = created["components"][0]["component"].as_u64().unwrap();
    let feature = created["components"][0]["feature"].as_u64().unwrap();
    let after = s.model.state();
    assert_eq!(after.bodies.len(), 1);
    let body = after.body("Plate").unwrap();
    assert_eq!(body.component, to);
    assert!(body.transferred);
    assert!((solidcraft_kernel::measure(&body.body).unwrap().volume - volume).abs() < 1e-6);
    assert!(body.mesh().contains(Vec3::new(40.0, 35.0, 12.0)));
    let index = s.doc.feature_index(feature).unwrap();
    s.doc_mut().marker = Some(index);
    s.refresh();
    assert_eq!(s.world_state().unwrap().body("Plate").unwrap().component, 0);
    s.doc_mut().marker = None;
    s.refresh();
    assert_eq!(s.world_state().unwrap().body("Plate").unwrap().component, to);
}

#[test]
fn transformed_pending_destination_repeated_transfer_preserves_world_pose() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":10,"width":10,"height":10,"body_name":"Block"}));
    let created = run(&mut s, "component.create", json!({"name":"Destination","grounded":false}));
    let to = created["component"].as_u64().unwrap();
    let occurrence = created["occurrence"].as_u64().unwrap();
    run(&mut s, "occurrence.move", json!({"occurrence":occurrence,"translate":[30,20,0],"angle":90,"axis":[0,0,1],"capture":false}));
    run(&mut s, "component.move_bodies", json!({"component":to,"bodies":["Block"]}));
    let state = s.world_state().unwrap();
    let bounds = state.body("Block").unwrap().mesh().bounds();
    assert!(bounds.min.dist(Vec3::ZERO) < 1e-6);
    assert!(bounds.max.dist(Vec3::new(10.0, 10.0, 10.0)) < 1e-6);
    assert!(!s.pending_moves.contains_key(&occurrence));
    let mut destination_reopened = Session { doc: solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap().into(), ..Session::default() };
    destination_reopened.refresh();
    assert!(destination_reopened.world_state().unwrap().body("Block").unwrap().mesh().bounds().min.dist(Vec3::ZERO) < 1e-6);
    run(&mut s, "component.move_bodies", json!({"component":0,"bodies":["Block"]}));
    assert!(s.world_state().unwrap().body("Block").unwrap().mesh().bounds().min.dist(Vec3::ZERO) < 1e-6);
    let mut reopened = Session { doc: solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap().into(), ..Session::default() };
    reopened.refresh();
    assert!(reopened.world_state().unwrap().body("Block").unwrap().mesh().bounds().min.dist(Vec3::ZERO) < 1e-6);
}

#[test]
fn shared_destination_refuses_without_mutating_document_or_session() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":10,"width":10,"height":10,"body_name":"Block"}));
    let c = run(&mut s, "component.create", json!({"name":"Shared"}))["component"].as_u64().unwrap();
    run(&mut s, "occurrence.copy", json!({"component":c,"translate":[20,0,0]}));
    // No placement of the shared target is named or active to place the body by.
    run(&mut s, "component.activate", json!({"component":0}));
    let document = s.doc.to_json();
    let active = s.active_component;
    assert!(s.execute("component.move_bodies", &json!({"component":c,"bodies":["Block"]})).is_err());
    assert_eq!(s.doc.to_json(), document);
    assert_eq!(s.active_component, active);
}

#[test]
fn historical_join_cut_and_new_destination_modeling_keep_material() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":10,"width":10,"height":10,"body_name":"Block"}));
    run(&mut s, "solid.box", json!({"corner":[8,0,0],"length":10,"width":10,"height":10,"operation":"join"}));
    run(&mut s, "solid.box", json!({"corner":[2,2,0],"length":2,"width":2,"height":10,"operation":"cut"}));
    let original = s.model.state();
    assert_eq!(original.bodies.len(), 1);
    let v = solidcraft_kernel::measure(&original.body("Block").unwrap().body).unwrap().volume;
    assert!((v - 1760.0).abs() < 1e-6);
    run(&mut s, "material.assign", json!({"bodies":["Block"],"material":"Brass"}));
    run(&mut s, "appearance.assign", json!({"bodies":["Block"],"color":"#bc8537"}));
    let created = run(&mut s, "component.from_bodies", json!({"bodies":["Block"]}));
    let c = created["components"][0]["component"].as_u64().unwrap();
    assert_eq!(s.doc.materials["Block"], "Brass");
    assert_eq!(s.doc.appearances.bodies["Block"].color, [188, 133, 55]);
    run(&mut s, "component.activate", json!({"component":c}));
    run(&mut s, "solid.box", json!({"corner":[18,0,0],"length":2,"width":10,"height":10,"operation":"join"}));
    assert_eq!(s.model.state().bodies.len(), 1);
    assert_eq!(s.model.state().body("Block").unwrap().component, c);
    let final_volume = solidcraft_kernel::measure(&s.model.state().body("Block").unwrap().body).unwrap().volume;
    assert!((final_volume - 1960.0).abs() < 1e-6);
    run(&mut s, "component.move_bodies", json!({"component":0,"bodies":["Block"]}));
    assert_eq!(s.model.state().body("Block").unwrap().component, 0);
    run(&mut s, "edit.undo", json!({}));
    assert_eq!(s.model.state().body("Block").unwrap().component, c);
    let mut reopened = Session { doc: solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap().into(), ..Session::default() };
    reopened.refresh();
    assert!((solidcraft_kernel::measure(&reopened.model.state().body("Block").unwrap().body).unwrap().volume - final_volume).abs() < 1e-6);
}

#[test]
fn ownership_only_boundary_invalidates_old_boolean_cache() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":10,"width":10,"height":10,"body_name":"Block"}));
    run(&mut s, "solid.box", json!({"corner":[8,0,0],"length":10,"width":10,"height":10,"operation":"join"}));
    assert_eq!(s.model.state().bodies.len(), 1);
    let c = s.doc_mut().add_component(Some("Destination"), 0).unwrap();
    let id = s
        .doc_mut()
        .add_feature(FeatureKind::BodyTransfer { bodies: vec!["Block".into()], from: 0, to: c, transform: solidcraft_doc::IDENTITY }, None)
        .unwrap();
    let index = s.doc.feature_index(id).unwrap();
    let transfer = s.doc_mut().features.remove(index);
    s.doc_mut().features.insert(1, transfer);
    s.refresh();
    assert_eq!(s.model.state().bodies.len(), 2);
    assert_eq!(s.model.state().body("Block").unwrap().component, c);
    let mut reopened = Session { doc: solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap().into(), ..Session::default() };
    reopened.refresh();
    assert_eq!(reopened.model.state().bodies.len(), 2);
    assert_eq!(reopened.model.state().body("Block").unwrap().component, c);
}

#[test]
fn failed_transfer_cannot_change_evaluated_world_owner() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":10,"width":10,"height":10,"body_name":"Block"}));
    let c = s.doc_mut().add_component(Some("Destination"), 0).unwrap();
    let id = s
        .doc_mut()
        .add_feature(FeatureKind::BodyTransfer { bodies: vec!["Block".into()], from: c, to: c, transform: solidcraft_doc::IDENTITY }, None)
        .unwrap();
    s.refresh();
    assert!(s.model.result(id).unwrap().error.is_some());
    assert_eq!(s.world_state().unwrap().body("Block").unwrap().component, 0);
}

#[test]
fn transferred_thread_follows_body_frame_without_changing_world_axis() {
    let mut s = Session::default();
    run(&mut s, "solid.cylinder", json!({"radius":4,"height":20,"body_name":"Shaft"}));
    run(&mut s, "solid.thread", json!({"face":[4,0,10],"designation":"M8"}));
    let before = s.world_state().unwrap().threads[0].clone();
    let c = run(&mut s, "component.create", json!({"name":"Threaded","grounded":false}));
    let to = c["component"].as_u64().unwrap();
    let occurrence = c["occurrence"].as_u64().unwrap();
    run(&mut s, "occurrence.move", json!({"occurrence":occurrence,"translate":[30,20,10],"axis":[1,0,0],"angle":90,"capture":true}));
    run(&mut s, "component.move_bodies", json!({"component":to,"bodies":["Shaft"]}));
    let after = s.world_state().unwrap().threads[0].clone();
    assert!(after.axis_point.dist(before.axis_point) < 1e-6);
    assert!(after.axis.dist(*before.axis) < 1e-6);
    let mut reopened = Session { doc: solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap().into(), ..Session::default() };
    reopened.refresh();
    assert!(reopened.world_state().unwrap().threads[0].axis.dist(*before.axis) < 1e-6);
}

#[test]
fn inherited_component_appearance_and_legacy_assignment_survive_transfer() {
    let mut s = Session::default();
    let source = run(&mut s, "component.create", json!({"name":"Source"}))["component"].as_u64().unwrap();
    run(&mut s, "solid.box", json!({"length":10,"width":10,"height":10,"body_name":"Block"}));
    s.doc_mut()
        .appearances
        .components
        .insert(source, solidcraft_doc::appearance::Look { name: "Green".into(), color: [0, 150, 0], opacity: 0.7, pbr: None });
    s.refresh();
    let look = s.doc.model_body_look(s.model.state().body("Block").unwrap()).unwrap();
    run(&mut s, "component.move_bodies", json!({"component":0,"bodies":["Block"]}));
    assert_eq!(s.doc.model_body_look(s.model.state().body("Block").unwrap()), Some(look));
    // An unrecorded legacy assignment retains its established replay policy.
    let mut legacy = Session::default();
    run(&mut legacy, "solid.box", json!({"length":10,"width":10,"height":10,"body_name":"Old"}));
    let c = legacy.doc_mut().add_component(Some("Legacy"), 0).unwrap();
    legacy.doc_mut().body_components.insert("Old".into(), c);
    legacy.doc_mut().body_offsets.insert("Old".into(), solidcraft_doc::rigid(Vec3::new(7.0, 0.0, 0.0), Vec3::ZERO, Vec3::Z, 0.0));
    legacy.refresh();
    assert!(!legacy.model.state().body("Old").unwrap().transferred);
    run(&mut legacy, "component.move_bodies", json!({"component":0,"bodies":["Old"]}));
    assert!((legacy.world_state().unwrap().body("Old").unwrap().mesh().bounds().min.x - 7.0).abs() < 1e-6);
    let mut reopened = Session { doc: solidcraft_doc::Document::from_json(&legacy.doc.to_json()).unwrap().into(), ..Session::default() };
    reopened.refresh();
    assert!((reopened.world_state().unwrap().body("Old").unwrap().mesh().bounds().min.x - 7.0).abs() < 1e-6);
}

#[test]
fn deleting_external_transfer_source_refuses_without_dangling_archive() {
    let mut s = Session::default();
    let a = run(&mut s, "component.create", json!({"name":"Source"}))["component"].as_u64().unwrap();
    run(&mut s, "solid.box", json!({"length":2,"width":2,"height":2,"body_name":"Block"}));
    run(&mut s, "component.activate", json!({"component":0}));
    let b = run(&mut s, "component.create", json!({"name":"Destination"}))["component"].as_u64().unwrap();
    run(&mut s, "component.move_bodies", json!({"component":b,"bodies":["Block"]}));
    let document = s.doc.to_json();
    assert!(s.execute("component.delete", &json!({"component":a})).is_err());
    assert_eq!(s.doc.to_json(), document);
    assert!(solidcraft_doc::Document::from_json(&document).is_ok());
}

#[test]
fn earlier_selected_cylinder_emboss_keeps_source_frame_after_transfer_and_edit() {
    let mut s = Session::default();
    let source = run(&mut s, "component.create", json!({"name":"Source","grounded":false}));
    let occurrence = source["occurrence"].as_u64().unwrap();
    run(&mut s, "solid.cylinder", json!({"radius":10,"height":20,"body_name":"Sleeve"}));
    run(&mut s, "occurrence.move", json!({"occurrence":occurrence,"translate":[30,0,0],"capture":true}));
    run(&mut s, "sketch.create", json!({"name":"Badge","plane":{"origin":[30,10,0],"x_dir":[-1,0,0],"y_dir":[0,0,1]}}));
    run(&mut s, "sketch.rectangle.two_point", json!({"p0":[-2,5],"p1":[2,10]}));
    run(&mut s, "sketch.finish", json!({}));
    let emboss = run(&mut s, "solid.emboss", json!({"sketch":"Badge","face":[30,10,7.5],"depth":1}))["feature"].as_u64().unwrap();
    let before = solidcraft_kernel::measure(&s.world_state().unwrap().body("Sleeve").unwrap().body).unwrap().volume;
    run(&mut s, "component.activate", json!({"component":0}));
    let destination = run(&mut s, "component.create", json!({"name":"Destination"}));
    let to = destination["component"].as_u64().unwrap();
    let destination_occurrence = destination["occurrence"].as_u64().unwrap();
    run(&mut s, "occurrence.move", json!({"occurrence":destination_occurrence,"translate":[0,40,0],"axis":[1,0,0],"angle":90,"capture":true}));
    run(&mut s, "component.move_bodies", json!({"component":to,"bodies":["Sleeve"]}));
    assert!(s.doc.features.iter().all(|feature| s.model.result(feature.id).is_some_and(|result| result.error.is_none())));
    let mut reopened = Session { doc: solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap().into(), ..Session::default() };
    reopened.refresh();
    assert!(reopened.doc.features.iter().all(|feature| reopened.model.result(feature.id).is_some_and(|result| result.error.is_none())));
    assert!((solidcraft_kernel::measure(&reopened.world_state().unwrap().body("Sleeve").unwrap().body).unwrap().volume - before).abs() < 1e-5);
    let depth = reopened.doc.feature(emboss).unwrap().param_names[0].clone();
    run(&mut reopened, "parameters.change", json!({"name":depth,"expression":"2 mm"}));
    assert!(solidcraft_kernel::measure(&reopened.world_state().unwrap().body("Sleeve").unwrap().body).unwrap().volume > before);
}

#[test]
fn transfer_undo_redo_restores_original_pending_source_world_pose() {
    let mut s = Session::default();
    let created = run(&mut s, "component.create", json!({"name":"Source","grounded":false}));
    let source = created["component"].as_u64().unwrap();
    let occurrence = created["occurrence"].as_u64().unwrap();
    run(&mut s, "solid.box", json!({"length":2,"width":2,"height":2,"body_name":"Block"}));
    run(&mut s, "occurrence.move", json!({"occurrence":occurrence,"translate":[10,0,0],"capture":false}));
    let pending = s.pending_moves.clone();
    let before = s.world_state().unwrap().body("Block").unwrap().mesh().bounds();
    run(&mut s, "component.move_bodies", json!({"component":0,"bodies":["Block"]}));
    run(&mut s, "edit.undo", json!({}));
    assert_eq!(s.pending_moves, pending);
    assert_eq!(s.world_state().unwrap().body("Block").unwrap().component, source);
    assert!(s.world_state().unwrap().body("Block").unwrap().mesh().bounds().min.dist(before.min) < 1e-6);
    run(&mut s, "edit.redo", json!({}));
    assert!(s.pending_moves.is_empty());
    assert_eq!(s.world_state().unwrap().body("Block").unwrap().component, 0);
    assert!(s.world_state().unwrap().body("Block").unwrap().mesh().bounds().min.dist(before.min) < 1e-6);
}

#[test]
fn transfer_checkpoint_restores_pending_world_pose_and_history() {
    let mut s = Session::default();
    let created = run(&mut s, "component.create", json!({"name":"Source","grounded":false}));
    let source = created["component"].as_u64().unwrap();
    let occurrence = created["occurrence"].as_u64().unwrap();
    run(&mut s, "solid.box", json!({"length":2,"width":2,"height":2,"body_name":"Block"}));
    run(&mut s, "occurrence.move", json!({"occurrence":occurrence,"translate":[10,0,0],"capture":false}));
    let pending = s.pending_moves.clone();
    let before = s.world_state().unwrap().body("Block").unwrap().mesh().bounds();
    let undo_count = s.undo.len();
    let checkpoint = s.checkpoint();
    run(&mut s, "component.move_bodies", json!({"component":0,"bodies":["Block"]}));
    s.restore_checkpoint(checkpoint).unwrap();
    assert_eq!(s.pending_moves, pending);
    assert_eq!(s.undo.len(), undo_count);
    assert_eq!(s.world_state().unwrap().body("Block").unwrap().component, source);
    assert!(s.world_state().unwrap().body("Block").unwrap().mesh().bounds().min.dist(before.min) < 1e-6);
}

#[test]
fn edited_transfer_destination_updates_history_owner_copy_and_reopen() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length":2,"width":2,"height":2,"body_name":"Block"}));
    let a = run(&mut s, "component.create", json!({"name":"A","parent":0}))["component"].as_u64().unwrap();
    let b = run(&mut s, "component.create", json!({"name":"B","parent":0}))["component"].as_u64().unwrap();
    let transferred = run(&mut s, "component.move_bodies", json!({"component":a,"bodies":["Block"]}));
    let feature = transferred["features"][0].as_u64().unwrap();
    run(&mut s, "timeline.edit", json!({"feature":feature,"set":{"to":b,"component":a}}));
    assert_eq!(s.doc.feature(feature).unwrap().component, b);
    assert_eq!(s.model.state().body("Block").unwrap().component, b);
    let saved = s.doc.to_json();
    let pending = s.pending_moves.clone();
    assert!(s.execute("timeline.edit", &json!({"feature":feature,"set":{"to":u64::MAX}})).is_err());
    assert_eq!(s.doc.to_json(), saved);
    assert_eq!(s.pending_moves, pending);
    let copied = run(&mut s, "component.paste_new", json!({"component":b}))["component"].as_u64().unwrap();
    assert_eq!(s.model.state().body("Block (2)").unwrap().component, copied);
    let mut reopened = Session { doc: solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap().into(), ..Session::default() };
    reopened.refresh();
    assert_eq!(reopened.model.state().body("Block").unwrap().component, b);
    assert_eq!(reopened.model.state().body("Block (2)").unwrap().component, copied);
}

/// A 10 × 10 × 5 block (sketch `S`, extrude `Extrude1`, body `Block`) in the design with a sketch
/// `Top` on its top face, and a component `Part` placed 100 mm along X. The design is active.
fn block_and_part() -> (Session, u64) {
    let mut s = Session::default();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S"}));
    run(&mut s, "sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": [10, 10]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"sketch": "S", "distance": 5, "body_name": "Block"}));
    run(&mut s, "sketch.create", json!({"plane": {"face": [5, 5, 5]}, "name": "Top"}));
    run(&mut s, "sketch.rectangle.two_point", json!({"p0": [2, 2], "p1": [4, 4]}));
    run(&mut s, "sketch.finish", json!({}));
    let part = run(&mut s, "component.create", json!({"name": "Part"}))["component"].as_u64().unwrap();
    let first = s.doc.occurrence_of(part).map(|o| o.id).unwrap();
    run(&mut s, "occurrence.move", json!({"occurrence": first, "translate": [100, 0, 0], "capture": true, "move_grounded": true}));
    run(&mut s, "component.activate", json!({"component": 0}));
    (s, part)
}

/// The lowest corner of every body in the world, rounded.
fn world_corners(s: &Session) -> Vec<Vec<f64>> {
    s.world_state()
        .unwrap()
        .bodies
        .iter()
        .map(|b| {
            let min = b.mesh().bounds().min;
            vec![min.x.round(), min.y.round(), min.z.round()]
        })
        .collect()
}

#[test]
fn move_features_keeps_the_world_and_the_attachment_in_the_active_component() {
    let (mut s, part) = block_and_part();
    let ids: Vec<u64> = s.doc.features.iter().map(|f| f.id).collect();
    let names: Vec<String> = s.doc.features.iter().map(|f| f.name.clone()).collect();
    let corners = world_corners(&s);
    // No `component`: the features go to the active one.
    run(&mut s, "component.activate", json!({"component": part}));
    let r = run(&mut s, "component.move_features", json!({"features": ["S", "Extrude1"]}));
    assert_eq!(r["moved"], json!(["S", "Extrude1"]), "{r}");
    // Nothing was added or renamed.
    assert_eq!(s.doc.features.iter().map(|f| f.id).collect::<Vec<_>>(), ids);
    assert_eq!(s.doc.features.iter().map(|f| f.name.clone()).collect::<Vec<_>>(), names);
    for name in ["S", "Extrude1"] {
        assert_eq!(s.doc.find_feature(name).map(|f| f.component), Some(part));
    }
    assert_eq!(s.doc.find_feature("Top").map(|f| f.component), Some(0));
    assert_eq!(world_corners(&s), corners, "the block is where it was in the world");
    // The sketch left behind follows the body into its new component and still evaluates.
    let top = s.doc.find_feature("Top").unwrap();
    assert!(s.model.result(top.id).is_some_and(|r| r.error.is_none()));
    let anchor = match top.kind.clone() {
        FeatureKind::Sketch { mut plane, .. } => crate::cmd::sketch::face::anchor_mut(&mut plane).cloned(),
        _ => None,
    };
    assert_eq!(anchor.map(|a| (a.component, a.path)), Some((part, s.doc.first_path(part))));
}

/// Moved without its body, or with the body moved from under it, a feature would break: the move
/// is refused and nothing changes.
#[test]
fn move_features_refuses_a_move_that_would_break_a_feature() {
    for moves in [["S2", "Cut1"], ["S1", "Extrude1"]] {
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S1"}));
        run(&mut s, "sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": [20, 20]}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.extrude", json!({"sketch": "S1", "distance": 10, "body_name": "Block"}));
        run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S2"}));
        run(&mut s, "sketch.rectangle.two_point", json!({"p0": [5, 5], "p1": [10, 10]}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.extrude", json!({"sketch": "S2", "distance": 4, "operation": "cut", "name": "Cut1"}));
        let part = run(&mut s, "component.create", json!({"name": "Part", "activate": false}))["component"].as_u64().unwrap();
        let (before, steps) = (s.doc.to_json(), s.undo.len());
        let e = s.execute("component.move_features", &json!({"features": moves, "component": part})).unwrap_err().to_string();
        assert!(e.contains("moving would"), "{moves:?}: {e}");
        assert_eq!((s.doc.to_json(), s.undo.len()), (before, steps), "{moves:?}");
    }
}

#[test]
fn move_features_refusals_change_nothing() {
    let (mut s, part) = block_and_part();
    let refused = |s: &mut Session, params: Value, why: &str| {
        let (before, steps) = (s.doc.to_json(), s.undo.len());
        let e = s.execute("component.move_features", &params).unwrap_err().to_string();
        assert!(e.contains(why), "{e}");
        assert_eq!((s.doc.to_json(), s.undo.len()), (before, steps));
    };
    refused(&mut s, json!({"features": ["S"], "component": 0}), "already in that component");
    refused(&mut s, json!({"features": ["Nope"], "component": part}), "no feature");
    refused(&mut s, json!({"features": [], "component": part}), "1…1000");
    refused(&mut s, json!({"features": ["S"], "component": "Nowhere"}), "no component");
    // A component placed twice.
    run(&mut s, "occurrence.copy", json!({"component": part}));
    refused(&mut s, json!({"features": ["S", "Extrude1"], "component": part}), "more than once");
    // Rolled back.
    run(&mut s, "timeline.roll_to", json!({"position": 1}));
    refused(&mut s, json!({"features": ["S"], "component": part}), "rollback");
}

#[test]
fn move_features_refuses_a_boolean_whose_inputs_would_be_split() {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 10, "width": 10, "height": 10, "body_name": "A", "name": "BoxA"}));
    run(
        &mut s,
        "solid.box",
        json!({"length": 10, "width": 10, "height": 10, "corner": [10, 0, 0], "operation": "new_body", "body_name": "B", "name": "BoxB"}),
    );
    run(&mut s, "solid.combine", json!({"target": "A", "tools": ["B"], "operation": "join", "name": "Joined"}));
    let part = run(&mut s, "component.create", json!({"name": "Part", "activate": false}))["component"].as_u64().unwrap();
    let before = s.doc.to_json();
    let e = s.execute("component.move_features", &json!({"features": ["BoxA"], "component": part})).unwrap_err().to_string();
    assert!(e.contains("split between components"), "{e}");
    assert_eq!(s.doc.to_json(), before);
}

/// Each kind moves by its own step, all or nothing, as one undo step: a block's features without
/// the cut that works on it break, so the first call changes nothing; with it, the second moves
/// the placement, the features and the body that is not made by them, and skips the block they carry.
#[test]
fn reparent_items_moves_each_kind_all_or_nothing() {
    let (mut s, part) = block_and_part();
    run(&mut s, "sketch.create", json!({"plane": "XY", "name": "S2"}));
    run(&mut s, "sketch.rectangle.two_point", json!({"p0": [5, 5], "p1": [10, 10]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"sketch": "S2", "distance": 4, "operation": "cut", "name": "Cut1"}));
    run(
        &mut s,
        "solid.box",
        json!({"length": 10, "width": 10, "height": 10, "corner": [50, 0, 0], "operation": "new_body", "body_name": "Plate", "name": "PlateBox"}),
    );
    let sub = run(&mut s, "component.create", json!({"name": "Sub", "activate": false}));
    let sub_occurrence = sub["occurrence"].as_u64().unwrap();
    let (before, steps, corners) = (s.doc.to_json(), s.undo.len(), world_corners(&s));
    let moves = |features: Value| json!({"occurrences": [sub_occurrence], "features": features, "bodies": ["Block", "Plate"], "component": part});
    // Cut1 would be left without its body: nothing moves, the placement included.
    let e = s.execute("browser.reparent", &moves(json!(["S", "Extrude1"]))).unwrap_err().to_string();
    assert!(e.contains("moving would"), "{e}");
    assert_eq!((s.doc.to_json(), s.undo.len()), (before, steps));
    let r = run(&mut s, "browser.reparent", moves(json!(["S", "Extrude1", "S2", "Cut1"])));
    assert_eq!(r["occurrences"], json!([sub_occurrence]), "{r}");
    assert_eq!(r["features"], json!(["S", "Extrude1", "S2", "Cut1"]), "{r}");
    assert_eq!(r["bodies"], json!(["Plate"]), "Block went with its features: {r}");
    assert_eq!(s.undo.len(), steps + 1, "one undo step");
    assert_eq!(s.doc.occurrences.iter().find(|o| o.id == sub_occurrence).map(|o| o.parent), Some(part));
    assert_eq!(world_corners(&s), corners, "everything is where it was in the world");
}

#[test]
fn reparent_items_leaves_the_contents_of_a_moved_component_alone() {
    let (mut s, part) = block_and_part();
    let dest = run(&mut s, "component.create", json!({"name": "Dest", "activate": false}))["component"].as_u64().unwrap();
    let occurrence = s.doc.occurrence_of(part).map(|o| o.id).unwrap();
    // A feature inside Part is named as well as Part: it travels with Part, not on its own.
    run(&mut s, "component.activate", json!({"component": part}));
    run(&mut s, "solid.box", json!({"length": 5, "width": 5, "height": 5, "body_name": "Inner", "name": "InnerBox"}));
    run(&mut s, "component.activate", json!({"component": 0}));
    let r = run(&mut s, "browser.reparent", json!({"occurrences": [occurrence], "features": ["InnerBox"], "bodies": ["Inner"], "component": dest}));
    assert_eq!(r["features"], json!([]), "{r}");
    assert_eq!(r["bodies"], json!([]), "{r}");
    assert_eq!(s.doc.find_feature("InnerBox").map(|f| f.component), Some(part));
}

#[test]
fn reparent_items_refusals_change_nothing() {
    let (mut s, part) = block_and_part();
    let refused = |s: &mut Session, params: Value, why: &str| {
        let (before, steps) = (s.doc.to_json(), s.undo.len());
        let e = s.execute("browser.reparent", &params).unwrap_err().to_string();
        assert!(e.contains(why), "{e}");
        assert_eq!((s.doc.to_json(), s.undo.len()), (before, steps));
    };
    refused(&mut s, json!({"component": part}), "give `occurrences`");
    refused(&mut s, json!({"features": ["S"], "component": 0}), "already in that component");
    refused(&mut s, json!({"bodies": ["Nope"], "component": part}), "no body");
    refused(&mut s, json!({"occurrences": [9999], "component": part}), "no occurrence");
    refused(&mut s, json!({"occurrences": ["x"], "component": part}), "occurrence ids");
    let many: Vec<u64> = (0..1001).collect();
    refused(&mut s, json!({"occurrences": many, "component": part}), "at most 1000");
    run(&mut s, "timeline.roll_to", json!({"position": 1}));
    refused(&mut s, json!({"features": ["S"], "component": part}), "rollback");
}

/// Placements hidden inside a moved component are still hidden under their new path.
#[test]
fn reparent_items_keeps_hidden_placements_hidden() {
    let (mut s, part) = block_and_part();
    let made = run(&mut s, "component.create", json!({"name": "Dest", "activate": false}));
    let (dest, dest_occurrence) = (made["component"].as_u64().unwrap(), made["occurrence"].as_u64().unwrap());
    let outer = run(&mut s, "component.create", json!({"name": "Outer", "activate": false}));
    let (outer_component, outer_occurrence) = (outer["component"].as_u64().unwrap(), outer["occurrence"].as_u64().unwrap());
    let inner =
        run(&mut s, "component.create", json!({"name": "Inner", "parent": outer_component, "activate": false}))["occurrence"].as_u64().unwrap();
    s.visibility.hidden_occurrences.push(vec![outer_occurrence, inner]);
    run(&mut s, "browser.reparent", json!({"occurrences": [outer_occurrence], "component": dest}));
    assert_eq!(s.visibility.hidden_occurrences, vec![vec![dest_occurrence, outer_occurrence, inner]]);
    assert_eq!(s.doc.occurrences.iter().find(|o| o.id == outer_occurrence).map(|o| o.parent), Some(dest));
    let _ = part;
}

/// A profile of another component read through the frame it was made in (`profile_frame`, the
/// consumer-from-owner matrix the converter takes from Fusion), not the placements now: built
/// where the same profile shifted by that frame builds in the root, after the sketch's
/// component moves, its radius changes, and the design is reopened.
#[test]
fn a_pinned_profile_frame_keeps_the_frame_it_was_made_in() {
    // row-major, as occurrence.move's matrix: a shift of 7 along y
    let pin = json!([[1, 0, 0, 0], [0, 1, 0, 7], [0, 0, 1, 0]]);
    let build = |kind: &str, pinned: bool| {
        let mut s = Session::default();
        run(&mut s, "parameters.add", json!({"name":"R","expression":"5 mm"}));
        run(&mut s, "sketch.create", json!({"plane":"XZ","name":"P"}));
        run(&mut s, "sketch.line", json!({"points":[[20,0],[20,-40]],"ids":["up"]}));
        run(&mut s, "sketch.finish", json!({}));
        let occurrence = pinned.then(|| run(&mut s, "component.create", json!({"name":"Source","grounded":false}))["occurrence"].as_u64().unwrap());
        run(&mut s, "sketch.create", json!({"plane":"XY","name":"Profile"}));
        let y = if pinned { 0 } else { 7 };
        run(&mut s, "sketch.circle.center", json!({"center":[20,y],"radius":5,"id":"c"}));
        run(&mut s, "sketch.dimension", json!({"entities":["c"],"type":"radius","value":"R"}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "component.activate", json!({"component":0}));
        let mut p = match kind {
            "solid.extrude" => json!({"distance":5}),
            "solid.revolve" => json!({"axis":"y","angle":"360 deg"}),
            _ => json!({"path_sketch":"P","path":["up"],"operation":"new"}),
        };
        p["sketch"] = json!("Profile");
        p["body_name"] = json!("Part");
        if pinned {
            p["profile_frame"] = pin.clone();
        }
        run(&mut s, kind, p);
        if let Some(o) = occurrence {
            run(&mut s, "occurrence.move", json!({"occurrence":o,"translate":[40,0,0],"axis":[1,0,0],"angle":"30 deg"}));
        }
        s
    };
    let measure = |s: &Session| solidcraft_kernel::measure(&s.world_state().unwrap().body("Part").unwrap().body).unwrap();
    for kind in ["solid.extrude", "solid.revolve", "solid.sweep"] {
        let (mut s, mut r) = (build(kind, true), build(kind, false));
        for radius in ["5 mm", "3 mm"] {
            run(&mut s, "parameters.change", json!({"name":"R","expression":radius}));
            run(&mut r, "parameters.change", json!({"name":"R","expression":radius}));
            let (got, want) = (measure(&s), measure(&r));
            assert!((got.volume - want.volume).abs() < 1e-6 * want.volume, "{kind} R {radius}: volume {} against {}", got.volume, want.volume);
            assert!(got.centroid.dist(want.centroid) < 1e-6, "{kind} R {radius}: {:?} against {:?}", got.centroid, want.centroid);
        }
        let mut reopened = Session { doc: solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap().into(), ..Session::default() };
        reopened.refresh();
        assert!(measure(&reopened).centroid.dist(measure(&r).centroid) < 1e-6, "{kind} reopened");
    }
}

/// The frame parameters are part of their commands' contracts: a strict parameter check takes
/// `profile_frame` on solid.extrude (also redefined), solid.revolve and solid.sweep, and
/// `link_frames` on sketch.create and sketch.edit.
#[test]
fn a_strict_parameter_check_takes_the_frame_parameters() {
    let mut s = Session { param_check: crate::schema::ParamCheck::Strict, ..Session::default() };
    let pin = json!([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]);
    run(&mut s, "sketch.create", json!({"plane":"XZ","name":"P","link_frames":{}}));
    run(&mut s, "sketch.line", json!({"points":[[20,0],[20,-40]],"ids":["up"]}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "sketch.create", json!({"plane":"XY","name":"S"}));
    run(&mut s, "sketch.circle.center", json!({"center":[20,0],"radius":5}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "sketch.edit", json!({"sketch":"S","link_frames":{"root":pin}}));
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "solid.extrude", json!({"sketch":"S","distance":5,"name":"E","profile_frame":pin}));
    run(&mut s, "timeline.redefine", json!({"feature":"E","command":"solid.extrude","params":{"sketch":"S","distance":6,"profile_frame":pin}}));
    run(&mut s, "solid.revolve", json!({"sketch":"S","axis":"y","profile_frame":pin}));
    run(&mut s, "solid.sweep", json!({"sketch":"S","path_sketch":"P","path":["up"],"operation":"new","profile_frame":pin}));
}

/// A sketch, and an offset plane, on a face of a placement pinned as they were made
/// (`link_frames`) stay where they were made when the placement moves after, as their links
/// do; an unpinned sketch on the same face follows the placement.
#[test]
fn a_sketch_on_a_face_of_a_pinned_placement_stays_when_the_placement_moves() {
    let mut s = Session::default();
    let part = run(&mut s, "component.create", json!({"name":"Part","grounded":false}));
    run(&mut s, "solid.box", json!({"length":20,"width":20,"height":10,"body_name":"Block"}));
    run(&mut s, "component.activate", json!({"component":0}));
    let pin = json!({"Part:1":[[1,0,0,0],[0,1,0,0],[0,0,1,0]]});
    let top = json!({"face":[10,10,10]});
    let pinned = run(&mut s, "sketch.create", json!({"plane":top,"name":"Pinned","link_frames":pin}))["sketch"].as_u64().unwrap();
    run(&mut s, "sketch.finish", json!({}));
    let free = run(&mut s, "sketch.create", json!({"plane":top,"name":"Free"}))["sketch"].as_u64().unwrap();
    run(&mut s, "sketch.finish", json!({}));
    run(&mut s, "construct.plane.offset", json!({"base":top,"offset":"5 mm","name":"Above","link_frames":pin}));
    run(&mut s, "occurrence.move", json!({"occurrence":part["occurrence"],"translate":[0,0,30],"capture":true}));
    let state = s.model.state();
    let z = |id: u64| state.sketch(id).unwrap().plane.origin.z;
    assert!((z(pinned) - 10.0).abs() < 1e-9, "pinned sketch moved: {}", z(pinned));
    assert!((z(free) - 40.0).abs() < 1e-9, "unpinned sketch stayed: {}", z(free));
    let above = state.construct.iter().find(|c| c.name == "Above").unwrap();
    let solidcraft_doc::construct::ConstructGeom::Plane(plane) = &above.geom else { panic!("{:?}", above.geom) };
    assert!((plane.origin.z - 15.0).abs() < 1e-9, "pinned plane moved: {plane:?}");
}
