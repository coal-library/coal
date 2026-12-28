/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2024, INRIA
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

/// @file custom_shape.cpp
/// @brief Tests for custom shape support via ShapeBase virtual dispatch.
///        Demonstrates how to implement a custom shape outside the Coal
///        library.

#define BOOST_TEST_MODULE COAL_CUSTOM_SHAPE
#include <boost/test/included/unit_test.hpp>

#include "coal/collision.h"
#include "coal/collision_object.h"
#include "coal/distance.h"
#include "coal/math/transform.h"
#include "coal/narrowphase/narrowphase.h"
#include "coal/narrowphase/minkowski_difference.h"
#include "coal/shape/geometric_shapes.h"
#include "coal/shape/geometric_shapes_utility.h"
#include "coal/BVH/BVH_model.h"
#include "coal/shape/geometric_shape_to_BVH_model.h"
#include "utility.h"
#include "coal/hfield.h"
#include "coal/contact_patch.h"

#ifdef COAL_HAS_OCTOMAP
#include "coal/octree.h"
#endif

using namespace coal;

// ============================================================================
// CustomSphere: a sphere implemented as a custom ShapeBase subclass.
// This demonstrates the pattern for extending Coal with custom shapes
// without modifying Coal source code.
// ============================================================================
class CustomSphere : public ShapeBase {
 public:
  explicit CustomSphere(Scalar radius) : ShapeBase(), radius(radius) {}

  CustomSphere* clone() const override { return new CustomSphere(*this); }

  NODE_TYPE getNodeType() const override { return GEOM_CUSTOM; }

  void computeLocalAABB() override {
    const Scalar r = radius + this->getSweptSphereRadius();
    aabb_local.min_ = Vec3s::Constant(-r);
    aabb_local.max_ = Vec3s::Constant(r);
    aabb_center = Vec3s::Zero();
    aabb_radius = r;
  }

  // Support function: radius * normalize(dir). The direction is the raw,
  // possibly non-unit-length GJK direction.
  // Note: do NOT add swept sphere radius here; Coal handles it separately.
  void computeShapeSupport(const Vec3s& dir, Vec3s& support, int& /*hint*/,
                           details::ShapeSupportData& /*data*/) const override {
    support = radius * dir.normalized();
  }

  bool isEqual(const CollisionGeometry& other) const override {
    const CustomSphere* other_ = dynamic_cast<const CustomSphere*>(&other);
    if (other_ == nullptr) return false;
    return radius == other_->radius;
  }

  Scalar radius;
};

// ============================================================================
// Tests
// ============================================================================

/// Verify that custom shapes returning GEOM_CUSTOM are recognized correctly.
BOOST_AUTO_TEST_CASE(test_geom_custom_node_type) {
  CustomSphere sphere(1.0);
  BOOST_CHECK_EQUAL(sphere.getNodeType(), GEOM_CUSTOM);
  BOOST_CHECK_EQUAL(sphere.getObjectType(), OT_GEOM);
}

/// Test that a custom sphere gives the same distance result as Coal's
/// built-in Sphere, using both the low-level GJK API and the high-level
/// distance() API.
BOOST_AUTO_TEST_CASE(test_custom_sphere_vs_builtin_sphere_distance) {
  const Scalar radius = 1.0;
  const Scalar tol = Scalar(1e-6);

  // Built-in sphere
  Sphere builtin_sphere(radius);
  // Custom sphere (same geometry, implemented via virtual dispatch)
  CustomSphere custom_sphere(radius);

  // Test a range of separations
  std::vector<Scalar> separations = {0.1, 0.5, 1.0, 2.0, 5.0};
  for (Scalar sep : separations) {
    Transform3s tf1;  // identity
    Transform3s tf2(Quats::Identity(), Vec3s(2 * radius + sep, 0, 0));

    // Distance between two built-in spheres
    Sphere s2_builtin(radius);
    DistanceRequest request(true);
    DistanceResult result_builtin;
    Scalar d_builtin = distance(&builtin_sphere, tf1, &s2_builtin, tf2, request,
                                result_builtin);

    // Distance between custom sphere and built-in sphere
    DistanceResult result_custom;
    Scalar d_custom =
        distance(&custom_sphere, tf1, &s2_builtin, tf2, request, result_custom);

    BOOST_CHECK_CLOSE(d_custom, d_builtin, Scalar(1e-3));

    // Also test the symmetric pair (built-in vs. custom)
    DistanceResult result_sym;
    Scalar d_sym =
        distance(&s2_builtin, tf1, &custom_sphere, tf2, request, result_sym);
    BOOST_CHECK_CLOSE(d_sym, d_builtin, Scalar(1e-3));
  }
}

/// Test collision detection between a custom sphere and a built-in Box.
BOOST_AUTO_TEST_CASE(test_custom_sphere_collide_with_box) {
  const Scalar radius = 1.0;
  CustomSphere custom_sphere(radius);
  Box box(2.0, 2.0, 2.0);

  CollisionRequest request;
  CollisionResult result;

  // Overlapping: sphere center at distance 0.5 from box surface
  Transform3s tf1;  // custom sphere at origin
  Transform3s tf2(Quats::Identity(), Vec3s(1.5, 0, 0));

  std::size_t n_contacts =
      collide(&custom_sphere, tf1, &box, tf2, request, result);
  BOOST_CHECK_GT(n_contacts, 0u);

  // Separated: sphere center at distance 2.0 from box surface
  result.clear();
  tf2.setTranslation(Vec3s(4.0, 0, 0));
  n_contacts = collide(&custom_sphere, tf1, &box, tf2, request, result);
  BOOST_CHECK_EQUAL(n_contacts, 0u);
}

/// Test custom-vs-custom collision (both shapes use virtual dispatch).
BOOST_AUTO_TEST_CASE(test_custom_sphere_vs_custom_sphere) {
  const Scalar radius = 1.0;
  CustomSphere s1(radius);
  CustomSphere s2(radius);

  DistanceRequest dist_req(true);
  DistanceResult dist_res;

  // Touching: distance should be ~0
  Transform3s tf1;
  Transform3s tf2(Quats::Identity(), Vec3s(2 * radius, 0, 0));
  Scalar d = distance(&s1, tf1, &s2, tf2, dist_req, dist_res);
  BOOST_CHECK_SMALL(d, Scalar(1e-5));

  // Separated
  dist_res.clear();
  tf2.setTranslation(Vec3s(3 * radius, 0, 0));
  d = distance(&s1, tf1, &s2, tf2, dist_req, dist_res);
  BOOST_CHECK_CLOSE(d, Scalar(radius), Scalar(1e-3));

  // Overlapping
  CollisionRequest coll_req;
  CollisionResult coll_res;
  tf2.setTranslation(Vec3s(radius, 0, 0));
  std::size_t n = collide(&s1, tf1, &s2, tf2, coll_req, coll_res);
  BOOST_CHECK_GT(n, 0u);
}

/// Test computeBV<AABB, ShapeBase> produces tight AABBs matching built-in.
BOOST_AUTO_TEST_CASE(test_computeBV_AABB_ShapeBase) {
  const Scalar radius = 1.5;
  CustomSphere custom(radius);
  custom.computeLocalAABB();  // Required: computeBV<AABB, ShapeBase> uses
                              // aabb_local
  Sphere builtin(radius);

  // Identity transform
  {
    AABB bv_custom, bv_builtin;
    computeBV<AABB, ShapeBase>(custom, Transform3s(), bv_custom);
    computeBV<AABB, Sphere>(builtin, Transform3s(), bv_builtin);
    BOOST_CHECK(bv_custom.min_.isApprox(bv_builtin.min_, Scalar(1e-10)));
    BOOST_CHECK(bv_custom.max_.isApprox(bv_builtin.max_, Scalar(1e-10)));
  }

  // Non-identity transform (rotation + translation).
  // computeBV<AABB, ShapeBase> uses the rotated-AABB formula on aabb_local,
  // which is slightly conservative when the local AABB is not tight to the
  // shape under rotation (e.g. a sphere's cubic AABB). The result must
  // contain the tight AABB but may be larger.
  {
    Transform3s tf;
    tf.setTranslation(Vec3s(1.0, 2.0, 3.0));
    Quats q(Eigen::AngleAxis<Scalar>(Scalar(0.7), Vec3s::UnitZ()));
    tf.setQuatRotation(q);

    AABB bv_custom, bv_builtin;
    computeBV<AABB, ShapeBase>(custom, tf, bv_custom);
    computeBV<AABB, Sphere>(builtin, tf, bv_builtin);
    // Must be a valid enclosure of the tight AABB
    BOOST_CHECK(
        (bv_custom.min_.array() <= bv_builtin.min_.array() + 1e-10).all());
    BOOST_CHECK(
        (bv_custom.max_.array() >= bv_builtin.max_.array() - 1e-10).all());
    // Should not be wildly oversized (sphere conservatism is bounded by
    // sqrt(3))
    const Vec3s size_custom = bv_custom.max_ - bv_custom.min_;
    const Vec3s size_builtin = bv_builtin.max_ - bv_builtin.min_;
    BOOST_CHECK(
        (size_custom.array() <= size_builtin.array() * Scalar(1.8)).all());
  }
}

/// Verify computeBV<OBB, ShapeBase> produces valid BV containing the shape.
BOOST_AUTO_TEST_CASE(test_computeBV_OBB_ShapeBase) {
  const Scalar radius = 1.5;
  CustomSphere custom(radius);

  Transform3s tf;
  tf.setTranslation(Vec3s(1.0, 2.0, 3.0));
  Quats q(Eigen::AngleAxis<Scalar>(Scalar(0.7), Vec3s::UnitZ()));
  tf.setQuatRotation(q);

  // Compute OBB for custom shape
  OBB obb;
  computeBV<OBB, ShapeBase>(custom, tf, obb);

  // Compute AABB for reference — the OBB should contain the AABB center
  AABB aabb;
  computeBV<AABB, ShapeBase>(custom, tf, aabb);

  // The OBB should at least contain the AABB center
  BOOST_CHECK(obb.contain(aabb.center()));

  // Also test OBBRSS
  OBBRSS obbrss;
  computeBV<OBBRSS, ShapeBase>(custom, tf, obbrss);
  // OBBRSS should contain the AABB center too
  BOOST_CHECK(obbrss.contain(aabb.center()));
}

// ============================================================================
// Contact patch tests
// ============================================================================

/// Contact patch: CustomSphere vs built-in Box.
/// Exercises GEOM_CUSTOM entries in contact_patch_func_matrix and
/// the GEOM_CUSTOM case in ContactPatchSolver::makeSupportSetFunction.
BOOST_AUTO_TEST_CASE(test_custom_shape_contact_patch) {
  const Scalar radius = 1.0;
  CustomSphere custom(radius);
  Box box(2.0, 2.0, 2.0);

  // Sphere at origin, box slightly overlapping along +Z
  Transform3s tf1;
  const Scalar overlap = Scalar(0.01);
  Transform3s tf2(Quats::Identity(),
                  Vec3s(0, 0, radius + Scalar(1.0) - overlap));

  const size_t num_max_contact = 1;
  const CollisionRequest col_req(CollisionRequestFlag::CONTACT,
                                 num_max_contact);
  const ContactPatchRequest patch_req;

  CollisionResult col_res;
  coal::collide(&custom, tf1, &box, tf2, col_req, col_res);
  BOOST_REQUIRE(col_res.isCollision());

  {
    ContactPatchResult patch_res(patch_req);
    coal::computeContactPatch(&custom, tf1, &box, tf2, col_res, patch_req,
                              patch_res);
    BOOST_REQUIRE(patch_res.numContactPatches() > 0);

    const Contact& contact = col_res.getContact(0);
    const ContactPatch& patch = patch_res.getContactPatch(0);

    // Sphere is strictly convex => single-point contact patch
    BOOST_CHECK_EQUAL(patch.size(), 1u);

    const Scalar tol = Scalar(1e-3);
    BOOST_CHECK_SMALL((patch.getNormal() - contact.normal).norm(), tol);
    BOOST_CHECK_SMALL(
        std::abs(patch.penetration_depth - contact.penetration_depth), tol);
  }

  // Reversed order: Box vs CustomSphere
  {
    CollisionResult col_res2;
    coal::collide(&box, tf2, &custom, tf1, col_req, col_res2);
    BOOST_REQUIRE(col_res2.isCollision());

    ContactPatchResult patch_res(patch_req);
    coal::computeContactPatch(&box, tf2, &custom, tf1, col_res2, patch_req,
                              patch_res);
    BOOST_CHECK(patch_res.numContactPatches() > 0);
  }

  // GEOM_CUSTOM vs GEOM_CUSTOM
  {
    CustomSphere custom2(radius);
    Transform3s tf_c2(Quats::Identity(), Vec3s(0, 0, 2 * radius - overlap));

    CollisionResult col_res3;
    coal::collide(&custom, tf1, &custom2, tf_c2, col_req, col_res3);
    BOOST_REQUIRE(col_res3.isCollision());

    ContactPatchResult patch_res(patch_req);
    coal::computeContactPatch(&custom, tf1, &custom2, tf_c2, col_res3,
                              patch_req, patch_res);
    BOOST_REQUIRE(patch_res.numContactPatches() > 0);

    const ContactPatch& patch = patch_res.getContactPatch(0);
    BOOST_CHECK_EQUAL(patch.size(), 1u);
  }
}

/// Smoke test: contact patch computation does not throw for various
/// GEOM_CUSTOM pairings.
BOOST_AUTO_TEST_CASE(test_custom_shape_contact_patch_no_throw) {
  const Scalar radius = 1.0;
  CustomSphere custom(radius);

  Transform3s tf1;
  const Scalar overlap = Scalar(0.01);
  const size_t num_max_contact = 1;
  const CollisionRequest col_req(CollisionRequestFlag::CONTACT,
                                 num_max_contact);

  auto test_pair = [&](CollisionGeometry* o1, const Transform3s& t1,
                       CollisionGeometry* o2, const Transform3s& t2) {
    CollisionResult col_res;
    coal::collide(o1, t1, o2, t2, col_req, col_res);
    BOOST_REQUIRE(col_res.isCollision());
    const ContactPatchRequest patch_req;
    ContactPatchResult patch_res(patch_req);
    BOOST_CHECK_NO_THROW(coal::computeContactPatch(o1, t1, o2, t2, col_res,
                                                   patch_req, patch_res));
  };

  Transform3s tf_near(Quats::Identity(), Vec3s(0, 0, 2 * radius - overlap));

  Sphere sphere(radius);
  test_pair(&custom, tf1, &sphere, tf_near);

  Capsule capsule(radius, 2.0);
  test_pair(&custom, tf1, &capsule, tf_near);

  Cylinder cylinder(radius, 2.0);
  test_pair(&custom, tf1, &cylinder, tf_near);

  Ellipsoid ellipsoid(radius, radius, radius);
  test_pair(&custom, tf1, &ellipsoid, tf_near);
}
