use crate::math::{Pose, Real, Rotation, Vector};
use crate::query::{ContactManifold, DefaultQueryDispatcher, PersistentQueryDispatcher};
use crate::shape::{Compound, CompoundFlags, ConvexPolygon, SharedShape};
use alloc::vec::Vec;

fn polygon(points: &[(Real, Real)]) -> SharedShape {
    let vertices = points.iter().map(|&(x, y)| Vector::new(x, y)).collect();
    SharedShape::new(ConvexPolygon::from_convex_polyline_unmodified(vertices).unwrap())
}

#[test]
fn recovers_exterior_witness_without_restoring_the_shared_cut() {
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
    let pose = Pose::from_parts(
        Vector::new(-1814.9446, -486.59244),
        Rotation::from_cos_sin_unchecked(0.71166927, -0.70251465),
    );
    let floor = Compound::with_flags(
        parts
            .iter()
            .map(|part| (Pose::IDENTITY, polygon(part)))
            .collect(),
        CompoundFlags::FIX_INTERNAL_EDGES,
        None,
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
                            witness.x > -1827.7917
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
