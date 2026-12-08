use crate::math::{Pose, Real, Rotation, Vector};
use crate::query::details::NormalConstraints;
use crate::query::{ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher};
use crate::shape::{Compound, CompoundFlags, ConvexPolygon, PackedFeatureId, SharedShape};
use alloc::vec::Vec;

fn polygon(points: &[(Real, Real)]) -> SharedShape {
    let vertices = points.iter().map(|&(x, y)| Vector::new(x, y)).collect();
    SharedShape::new(ConvexPolygon::from_convex_polyline_unmodified(vertices).unwrap())
}

fn captured_floor_and_boot() -> (Compound, SharedShape) {
    // Four consecutive parts and the convex boot from the first unsupported Paint Studio frame.
    // Keep the captured coordinates: the adjacent normals round almost identically at f32.
    let parts: &[&[(Real, Real)]] = &[
        &[
            (-2041.7632, -363.72028),
            (-1887.5957, -483.91),
            (-1869.1278, -484.02545),
            (-1849.1783, -484.15015),
        ],
        &[
            (-2050.8052, -346.05353),
            (-2041.7632, -363.72028),
            (-1849.1783, -484.15015),
            (-1827.7917, -484.28387),
            (-1805.012, -484.42624),
        ],
        &[
            (-2050.8052, -346.05353),
            (-1805.012, -484.42624),
            (-1780.884, -484.5771),
            (-2061.3792, -329.5359),
        ],
        &[
            (-2073.374, -314.23914),
            (-2061.3792, -329.5359),
            (-1780.884, -484.5771),
            (-1755.4515, -484.7361),
            (-1728.759, -484.90298),
            (-1700.8508, -485.0774),
        ],
    ];
    let boot = polygon(&[
        (7.95, 7.955),
        (-7.95, 7.955),
        (-7.9125, 6.3775),
        (-7.865, 5.605),
        (-7.615, 3.3625),
        (-7.3625, 1.93825),
        (-7.045, 0.57975),
        (-6.865, -0.0725),
        (-6.67, -0.70575),
        (-6.46, -1.31875),
        (-6.235, -1.91075),
        (-6.0, -2.481),
        (-5.75, -3.0275),
        (-5.4875, -3.5525),
        (-5.215, -4.05),
        (-4.93, -4.525),
        (-4.635, -4.9725),
        (-4.3275, -5.39),
        (-4.0125, -5.7825),
        (-3.685, -6.145),
        (-3.35, -6.475),
        (-3.0075, -6.7775),
        (-2.655, -7.045),
        (-2.295, -7.2825),
        (-1.928, -7.485),
        (-1.55425, -7.6525),
        (-1.174, -7.7825),
        (-0.788, -7.8775),
        (-0.3965, -7.9375),
        (0.0001625, -7.955),
        (0.39675, -7.9375),
        (0.78825, -7.8775),
        (1.17425, -7.7825),
        (1.5545, -7.6525),
        (1.92825, -7.485),
        (2.29525, -7.2825),
        (2.655, -7.045),
        (3.0075, -6.7775),
        (3.35, -6.475),
        (3.685, -6.145),
        (4.0125, -5.7825),
        (4.3275, -5.39),
        (4.635, -4.9725),
        (4.93, -4.525),
        (5.215, -4.05),
        (5.4875, -3.5525),
        (5.75, -3.0275),
        (6.0, -2.481),
        (6.235, -1.91075),
        (6.46, -1.31875),
        (6.67, -0.70575),
        (6.865, -0.0725),
        (7.045, 0.57975),
        (7.3625, 1.93825),
        (7.615, 3.3625),
        (7.865, 5.605),
        (7.9125, 6.3775),
    ]);
    let floor = Compound::with_flags(
        parts
            .iter()
            .map(|part| (Pose::IDENTITY, polygon(part)))
            .collect(),
        CompoundFlags::FIX_INTERNAL_EDGES,
        None,
    );

    (floor, boot)
}

#[test]
fn recovers_exterior_witness_without_restoring_the_shared_cut() {
    let (floor, boot) = captured_floor_and_boot();
    let pose = Pose::from_parts(
        Vector::new(-1814.9446, -486.59244),
        Rotation::from_cos_sin_unchecked(0.71166927, -0.70251465),
    );
    for flipped in [false, true] {
        let inverse = pose.inverse();
        let (relative_pose, shape1, shape2): (
            _,
            &dyn crate::shape::Shape,
            &dyn crate::shape::Shape,
        ) = if flipped {
            (&inverse, boot.as_ref(), &floor)
        } else {
            (&pose, &floor, boot.as_ref())
        };
        let mut manifolds: Vec<ContactManifold<(), ()>> = Vec::new();
        let mut workspace = None;
        // Run cold and then with the same workspace/manifold, as in consecutive solver steps.
        for _ in 0..2 {
            DefaultQueryDispatcher
                .contact_manifolds(
                    relative_pose,
                    shape1,
                    shape2,
                    2.0,
                    &mut manifolds,
                    &mut workspace,
                )
                .unwrap();
            let part = |manifold: &ContactManifold<(), ()>| {
                if flipped {
                    manifold.subshape2
                } else {
                    manifold.subshape1
                }
            };
            assert!(
                manifolds.iter().any(|manifold| {
                    let normal = if flipped {
                        manifold.local_n2
                    } else {
                        manifold.local_n1
                    };
                    part(manifold) == 1
                        && normal.y < -0.99
                        && manifold.points.iter().any(|point| {
                            let witness = if flipped {
                                point.local_p2
                            } else {
                                point.local_p1
                            };
                            let feature = if flipped { point.fid2 } else { point.fid1 };
                            feature == PackedFeatureId::face(7)
                                && witness.x > -1827.7917
                                && witness.x < -1805.012
                                && (point.dist + 9.017448).abs() < 0.01
                        })
                }),
                "the exterior edge lost its support (flipped: {flipped})"
            );
            assert!(
                manifolds
                    .iter()
                    .filter(|manifold| part(manifold) == 2)
                    .all(|manifold| manifold.points.is_empty()),
                "a shared cut generated a contact"
            );
        }
    }
}

#[test]
fn translated_slivers_keep_exterior_face_normals() {
    let offset = 200_000.0;
    let outlines = [
        [(-4.0, -1.0), (0.0, -0.52), (1.0, 0.0), (-4.0, 1.0)],
        [(0.0, -0.52), (4.0, -0.01), (4.0, 0.01), (1.0, 0.0)],
    ];
    let floor = Compound::with_flags(
        outlines
            .iter()
            .map(|part| {
                let points = part.map(|(x, y)| (x + offset, y + offset));
                (Pose::IDENTITY, polygon(&points))
            })
            .collect(),
        CompoundFlags::FIX_INTERNAL_EDGES,
        None,
    );
    let right = floor.part_normal_constraints(1).unwrap();
    let (normal, feature) = right
        .project_witness_feature(Vector::new(offset + 2.0, offset - 0.265625), -Vector::Y)
        .expect("the lower exterior of the right sliver");
    assert_eq!(feature.fid, PackedFeatureId::face(1));
    assert!(normal.y < -0.9, "{normal:?}");
    assert!(right
        .project_witness_feature(Vector::new(offset + 2.0, offset - 0.265625), Vector::Y)
        .is_none());

    // The feature order and the manifold normal must agree even when the shapes' local
    // coordinates are far from their origin.
    let boot = polygon(&[(-1.0, -0.5), (1.0, -0.5), (1.0, 0.5), (-1.0, 0.5)]);
    let mut manifolds: Vec<ContactManifold<(), ()>> = Vec::new();
    let pose = Pose::new(Vector::new(offset - 0.75, offset - 0.375), 0.2);
    DefaultQueryDispatcher
        .contact_manifolds(&pose, &floor, boot.as_ref(), 0.0, &mut manifolds, &mut None)
        .unwrap();
    for manifold in manifolds.iter().filter(|m| m.subshape1 == 1) {
        let polygon = floor.shapes()[1].1.as_convex_polygon().unwrap();
        for point in &manifold.points {
            if let crate::shape::FeatureId::Face(face) = point.fid1.unpack() {
                assert!(
                    manifold
                        .local_n1
                        .dot(polygon.normals()[(face / 2) as usize])
                        > 0.0
                );
            }
        }
    }
}

#[test]
fn endpoint_ties_are_stable_when_cones_are_reordered() {
    let floor = Compound::with_flags(
        alloc::vec![(Pose::IDENTITY, square(0.0, 0.0))],
        CompoundFlags::FIX_INTERNAL_EDGES,
        None,
    );
    let mut cones = floor.part_normal_constraints(0).unwrap().clone();
    let dir = Vector::ONE.normalize();
    for _ in 0..2 {
        let (_, feature) = cones.project_witness_feature(Vector::ONE, dir).unwrap();
        assert_eq!(feature.fid, PackedFeatureId::face(3));
        cones.boundary_edges.reverse();
    }
}

#[test]
fn two_constrained_parts_clip_their_exterior_faces_in_both_orders() {
    let floor = Compound::with_flags(
        alloc::vec![(
            Pose::IDENTITY,
            polygon(&[(-1.0, -0.5), (1.0, -0.5), (1.0, 0.5), (-1.0, 0.5)])
        )],
        CompoundFlags::FIX_INTERNAL_EDGES,
        None,
    );
    let boot = Compound::with_flags(
        alloc::vec![(
            Pose::IDENTITY,
            polygon(&[(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)])
        )],
        CompoundFlags::FIX_INTERNAL_EDGES,
        None,
    );
    let pose = Pose::translation(0.125, 0.8);
    for (pos, a, b, flipped) in [
        (pose, &floor, &boot, false),
        (pose.inverse(), &boot, &floor, true),
    ] {
        let mut manifolds: Vec<ContactManifold<(), ()>> = Vec::new();
        DefaultQueryDispatcher
            .contact_manifolds(&pos, a, b, 0.0, &mut manifolds, &mut None)
            .unwrap();
        let manifold = &manifolds[0];
        assert_eq!(manifold.points.len(), 2);
        assert!(manifold.points.iter().all(|p| {
            let floor_face = if flipped { p.fid2 } else { p.fid1 };
            floor_face == PackedFeatureId::face(5) && (p.dist + 0.2).abs() < 1.0e-5
        }));
    }
}

fn square(x: Real, y: Real) -> SharedShape {
    polygon(&[(x, y), (x + 1.0, y), (x + 1.0, y + 1.0), (x, y + 1.0)])
}

#[cfg(feature = "serde")]
#[test]
fn custom_weld_preserves_its_witness_features_in_bincode() {
    let ulp = 8.0 * Real::EPSILON;
    for (tolerance, gap, count) in [(0.0, ulp, 4), (32.0, 16.0 * ulp, 3)] {
        let floor = Compound::with_flags(
            alloc::vec![
                (Pose::IDENTITY, square(10.0, 10.0)),
                (Pose::IDENTITY, square(11.0 + gap, 10.0))
            ],
            CompoundFlags::FIX_INTERNAL_EDGES,
            Some(tolerance),
        );
        let bytes = bincode::serialize(&floor).unwrap();
        let loaded: Compound = bincode::deserialize(&bytes).unwrap();
        for index in 0..2 {
            let before = floor.part_normal_constraints(index).unwrap();
            let after = loaded.part_normal_constraints(index).unwrap();
            assert_eq!(after.boundary_edges.len(), count);
            for edge in &before.boundary_edges {
                let feature = edge.feature.unwrap();
                let point = (feature.vertices[0] + feature.vertices[1]) * 0.5;
                let (normal, found) = after.project_witness_feature(point, edge.face).unwrap();
                assert_eq!(feature.fid, found.fid);
                assert_eq!(edge.face, normal);
            }
        }
        assert_eq!(bytes, bincode::serialize(&loaded).unwrap());
    }
}

#[test]
fn recovered_boot_cannot_emit_a_separated_witness_at_zero_prediction() {
    let (floor, boot) = captured_floor_and_boot();
    let mut manifolds: Vec<ContactManifold<(), ()>> = Vec::new();
    let pose = Pose::new(Vector::new(-1822.1445, -492.09244), -1.6);
    DefaultQueryDispatcher
        .contact_manifolds(&pose, &floor, boot.as_ref(), 0.0, &mut manifolds, &mut None)
        .unwrap();

    let part = manifolds.iter().find(|m| m.subshape1 == 1).unwrap();
    assert!(part.points.is_empty(), "{:?}", part.points);
}

#[cfg(feature = "serde")]
#[test]
fn corner_only_weld_keeps_its_cones_and_features_in_bincode() {
    let corner = 11.0 + 128.0 * Real::EPSILON;
    let floor = Compound::with_flags(
        alloc::vec![
            (Pose::IDENTITY, square(10.0, 10.0)),
            (Pose::IDENTITY, square(corner, corner))
        ],
        CompoundFlags::FIX_INTERNAL_EDGES,
        Some(32.0),
    );
    let bytes = bincode::serialize(&floor).unwrap();
    let restored: Compound = bincode::deserialize(&bytes).unwrap();
    for compound in [&floor, &restored] {
        let cones = compound.part_normal_constraints(0).unwrap();
        assert_eq!(cones.boundary_edges.len(), 4);
        assert!(cones
            .project_witness_feature(Vector::splat(11.0), Vector::ONE.normalize())
            .is_none());
        let (normal, edge) = cones
            .project_witness_feature(Vector::new(10.5, 10.0), -Vector::Y)
            .unwrap();
        assert_eq!((normal, edge.fid), (-Vector::Y, PackedFeatureId::face(1)));
    }
    assert_eq!(bytes, bincode::serialize(&restored).unwrap());
}
