use crate::math::{Pose, Real, Vector};
use crate::query::contact_manifolds::{NormalConstraints, NormalConstraintsPair};
use crate::query::{
    self,
    gjk::{GJKResult, VoronoiSimplex},
    ContactManifold, TrackedContact,
};
use crate::shape::{PackedFeatureId, PolygonalFeature, PolygonalFeatureMap, Shape};

/// Computes the contact manifold between two convex shapes implementing the `PolygonalSupportMap`
/// trait, both represented as `Shape` trait-objects.
pub fn contact_manifold_pfm_pfm_shapes<ManifoldData, ContactData>(
    pos12: &Pose,
    shape1: &dyn Shape,
    shape2: &dyn Shape,
    normal_constraints1: Option<&dyn NormalConstraints>,
    normal_constraints2: Option<&dyn NormalConstraints>,
    prediction: Real,
    manifold: &mut ContactManifold<ManifoldData, ContactData>,
) where
    ManifoldData: Default,
    ContactData: Default + Copy,
{
    if let (Some((pfm1, border_radius1)), Some((pfm2, border_radius2))) = (
        shape1.as_polygonal_feature_map(),
        shape2.as_polygonal_feature_map(),
    ) {
        contact_manifold_pfm_pfm(
            pos12,
            pfm1,
            border_radius1,
            normal_constraints1,
            pfm2,
            border_radius2,
            normal_constraints2,
            prediction,
            manifold,
        );
    }
}

/// Computes the contact manifold between two convex shapes implementing the `PolygonalSupportMap` trait.
pub fn contact_manifold_pfm_pfm<'a, ManifoldData, ContactData, S1, S2>(
    pos12: &Pose,
    pfm1: &'a S1,
    border_radius1: Real,
    normal_constraints1: Option<&dyn NormalConstraints>,
    pfm2: &'a S2,
    border_radius2: Real,
    normal_constraints2: Option<&dyn NormalConstraints>,
    prediction: Real,
    manifold: &mut ContactManifold<ManifoldData, ContactData>,
) where
    S1: ?Sized + PolygonalFeatureMap,
    S2: ?Sized + PolygonalFeatureMap,
    ManifoldData: Default,
    ContactData: Default + Copy,
{
    // We use very small thresholds for the manifold update because something to high would
    // cause numerical drifts with the effect of introducing bumps in
    // what should have been smooth rolling motions.
    if manifold.try_update_contacts_eps(pos12, crate::utils::COS_1_DEGREES, 1.0e-6) {
        return;
    }

    let init_dir = (manifold.local_n1).try_normalize();
    let total_prediction = prediction + border_radius1 + border_radius2;
    let contact = query::details::contact_support_map_support_map_with_params(
        pos12,
        pfm1,
        pfm2,
        total_prediction,
        &mut VoronoiSimplex::new(),
        init_dir,
    );

    let old_manifold_points = manifold.points.clone();
    manifold.clear();

    match contact {
        GJKResult::ClosestPoints(p1, p2_1, dir) => {
            let mut local_n1 = dir;
            let mut local_n2 = pos12.rotation.inverse() * -dir;
            let dist = (p2_1 - p1).dot(local_n1);

            // Nearly parallel polygon faces can score identically by normal alone. If the
            // compound recognizes the GJK witness, clip the actual exterior edge it belongs to.
            #[cfg(feature = "dim2")]
            let witness = exterior_witness_features(
                pos12,
                normal_constraints1,
                normal_constraints2,
                p1,
                p2_1,
                dir,
            );
            #[cfg(not(feature = "dim2"))]
            let witness: Option<WitnessFeatures> = None;
            let verified_witness = witness.is_some();
            let (edge1, edge2) = if let Some(witness) = witness {
                local_n1 = witness.normal1;
                local_n2 = witness.normal2;
                (witness.feature1, witness.feature2)
            } else {
                if !(normal_constraints1, normal_constraints2).project_local_normals(
                    pos12,
                    &mut local_n1,
                    &mut local_n2,
                ) {
                    return;
                }
                (None, None)
            };

            let feature1 = edge1.unwrap_or_else(|| {
                let mut feature = PolygonalFeature::default();
                pfm1.local_support_feature_toward(local_n1, p1, &mut feature);
                feature
            });
            let feature2 = edge2.unwrap_or_else(|| {
                let mut feature = PolygonalFeature::default();
                pfm2.local_support_feature_toward(
                    local_n2,
                    pos12.inverse_transform_point(p2_1),
                    &mut feature,
                );
                feature
            });

            PolygonalFeature::contacts(
                pos12,
                &pos12.inverse(),
                local_n1,
                local_n2,
                &feature1,
                &feature2,
                manifold,
                false,
            );

            if normal_constraints1.is_some() || normal_constraints2.is_some() {
                // HACK: some normal correction can lead to very incorrect penetration
                //       depth, e.g., if the other object extends very far toward that direction.
                //       This is caused by the locality of the convex/convex check.
                //       I haven’t found a good mathematically robust approach to account for
                //       that locally, so for now, we eliminate points that are large divergence
                //       relative to the unconstrained penetration distance.
                manifold
                    .points
                    .retain(|pt| dist >= 0.0 || pt.dist >= 0.0 || pt.dist >= dist * 5.0);
            }

            let witness_dist = (p2_1 - p1).dot(local_n1);
            let keep_witness = if verified_witness {
                verified_witness_is_needed(manifold, witness_dist, total_prediction)
            } else {
                (cfg!(feature = "dim3") || manifold.points.is_empty()) && local_n1 == dir
            };
            if keep_witness {
                let contact = TrackedContact::new(
                    p1,
                    pos12.inverse_transform_point(p2_1),
                    PackedFeatureId::UNKNOWN, // TODO: We don't know what features are involved.
                    PackedFeatureId::UNKNOWN,
                    witness_dist,
                );
                manifold.points.push(contact);
            }

            // Adjust points to take the radius into account.
            if border_radius1 != 0.0 || border_radius2 != 0.0 {
                for contact in &mut manifold.points {
                    contact.local_p1 += local_n1 * border_radius1;
                    contact.local_p2 += local_n2 * border_radius2;
                    contact.dist -= border_radius1 + border_radius2;
                }
            }

            manifold.local_n1 = local_n1;
            manifold.local_n2 = local_n2;
        }
        GJKResult::NoIntersection(dir) => {
            // Use the manifold normal as a cache.
            manifold.local_n1 = dir;
        }
        _ => {
            // Reset the cached direction.
            manifold.local_n1 = Vector::ZERO;
        }
    }

    // Transfer impulses.
    manifold.match_contacts(&old_manifold_points);
}

// Even a nonempty clip can leave the verified witness as the only usable contact.
fn verified_witness_is_needed<ManifoldData, ContactData: Copy>(
    manifold: &mut ContactManifold<ManifoldData, ContactData>,
    witness_dist: Real,
    total_prediction: Real,
) -> bool {
    manifold
        .points
        .retain(|point| point.dist < total_prediction);
    manifold.points.is_empty() && witness_dist < total_prediction
}

struct WitnessFeatures {
    normal1: Vector,
    normal2: Vector,
    feature1: Option<PolygonalFeature>,
    feature2: Option<PolygonalFeature>,
}

#[cfg(feature = "dim2")]
fn exterior_witness_features(
    pos12: &Pose,
    constraints1: Option<&dyn NormalConstraints>,
    constraints2: Option<&dyn NormalConstraints>,
    p1: Vector,
    p2_1: Vector,
    dir: Vector,
) -> Option<WitnessFeatures> {
    if constraints1.is_none() && constraints2.is_none() {
        return None;
    }

    let p2 = pos12.inverse_transform_point(p2_1);
    let into_shape2 = pos12.rotation.inverse();
    let dir2 = into_shape2 * -dir;
    let witness = match (constraints1, constraints2) {
        (Some(constraint1), Some(constraint2)) => {
            let (n1, _) = constraint1.project_witness_feature(p1, dir)?;
            let (n2, _) = constraint2.project_witness_feature(p2, dir2)?;
            let n2_in_first = pos12.rotation * -n2;

            // With two exterior cones, either side's projection can be the closest shared
            // direction. Check both projections and their midpoint against both features.
            let shared = |normal1: Vector| {
                let normal2 = into_shape2 * -normal1;
                let (corrected1, feature1) = constraint1.project_witness_feature(p1, normal1)?;
                let (corrected2, feature2) = constraint2.project_witness_feature(p2, normal2)?;
                let roundoff = 16.0 * Real::EPSILON * Real::EPSILON;
                ((corrected1 - normal1).length_squared() <= roundoff
                    && (corrected2 - normal2).length_squared() <= roundoff)
                    .then_some(WitnessFeatures {
                        normal1,
                        normal2,
                        feature1: Some(feature1),
                        feature2: Some(feature2),
                    })
            };
            [(n1 + n2_in_first).normalize_or(n1), n1, n2_in_first]
                .into_iter()
                .filter_map(shared)
                .min_by(|a, b| {
                    (a.normal1 - dir)
                        .length_squared()
                        .total_cmp(&(b.normal1 - dir).length_squared())
                })?
        }
        (Some(constraint), None) => {
            let (normal1, feature1) = constraint.project_witness_feature(p1, dir)?;
            WitnessFeatures {
                normal1,
                normal2: into_shape2 * -normal1,
                feature1: Some(feature1),
                feature2: None,
            }
        }
        (None, Some(constraint)) => {
            let (normal2, feature2) = constraint.project_witness_feature(p2, dir2)?;
            WitnessFeatures {
                normal1: pos12.rotation * -normal2,
                normal2,
                feature1: None,
                feature2: Some(feature2),
            }
        }
        (None, None) => return None,
    };

    // The selected normal must still line up with the original anchors. Budget for roundoff in
    // both frames, including a part far from the body's origin.
    let scale = p1.abs().max(p2_1.abs()).max(p2.abs()).max_element();
    let offset = p2_1 - p1;
    let tangential = offset - witness.normal1 * offset.dot(witness.normal1);
    (witness.normal1.dot(dir) > 0.0 && tangential.length() <= 4.0 * Real::EPSILON * scale)
        .then_some(witness)
}

#[cfg(all(test, feature = "dim2", feature = "std"))]
mod test {
    use super::*;
    use crate::math::Rotation;
    use crate::shape::{Compound, CompoundFlags, ConvexPolygon, SharedShape};

    #[test]
    fn verified_witness_is_retained_when_all_clips_are_out_of_range() {
        let mut manifold = clipped_manifold(&[0.75, 1.0]);
        assert!(verified_witness_is_needed(&mut manifold, 0.25, 0.5));
        assert!(manifold.points.is_empty());
    }

    #[test]
    fn verified_witness_at_or_beyond_prediction_is_discarded() {
        for distance in [0.5, 0.75] {
            let mut manifold = clipped_manifold(&[1.0]);
            assert!(!verified_witness_is_needed(&mut manifold, distance, 0.5));
            assert!(manifold.points.is_empty());
        }
    }

    #[test]
    fn clipped_point_at_prediction_cannot_suppress_an_in_range_witness() {
        let mut manifold = clipped_manifold(&[0.5, 1.0]);
        assert!(verified_witness_is_needed(&mut manifold, 0.25, 0.5));
        assert!(manifold.points.is_empty());
    }

    fn clipped_manifold(distances: &[Real]) -> ContactManifold<(), ()> {
        let mut manifold = ContactManifold::new();
        for &distance in distances {
            manifold.points.push(TrackedContact::new(
                Vector::ZERO,
                Vector::Y * distance,
                PackedFeatureId::face(1),
                PackedFeatureId::vertex(0),
                distance,
            ));
        }
        manifold
    }

    #[test]
    fn second_projection_can_supply_the_shared_witness_normal() {
        let square = ConvexPolygon::from_convex_polyline_unmodified(alloc::vec![
            Vector::ZERO,
            Vector::new(2.0, 0.0),
            Vector::splat(2.0),
            Vector::new(0.0, 2.0),
        ])
        .unwrap();
        let compound = Compound::with_flags(
            alloc::vec![(Pose::IDENTITY, SharedShape::new(square))],
            CompoundFlags::FIX_INTERNAL_EDGES,
            None,
        );
        let cones = compound.part_normal_constraints(0).unwrap();
        let p1 = Vector::X;
        let p2 = Vector::new(1.0, 2.0);
        let rotation = Rotation::from_angle(core::f32::consts::FRAC_PI_4 as Real);
        let pose = Pose::from_parts(p1 - rotation * p2, rotation);
        let dir = Vector::new(-0.5, -0.8660254).normalize();
        let (first, _) = cones.project_witness_feature(p1, dir).unwrap();
        let into_second = rotation.inverse();
        let rejected = into_second * -first;
        let (clamped, _) = cones.project_witness_feature(p2, rejected).unwrap();
        assert!((clamped - rejected).length() > 0.1);
        let (second, _) = cones
            .project_witness_feature(p2, into_second * -dir)
            .unwrap();

        let witness = exterior_witness_features(&pose, Some(cones), Some(cones), p1, p1, dir)
            .expect("the second projection is inside both cones");
        assert!((witness.normal1 - rotation * -second).length() < 4.0 * Real::EPSILON);
        assert_eq!(witness.feature1.unwrap().fid, PackedFeatureId::face(1));
        assert_eq!(witness.feature2.unwrap().fid, PackedFeatureId::face(5));
    }
}
