"""Shapes defined in Python, deriving from coal.CustomShape.

This is the Python counterpart of test/custom_shape.cpp: Coal calls back the
methods of a CustomShape subclass to get its support points and its contact
patches, exactly as it does with the built-in shapes.
"""

import unittest

import coal
import numpy as np
from test_case import TestCase


class CustomSphere(coal.CustomShape):
    """Sphere implemented in Python, as in test/custom_shape.cpp."""

    def __init__(self, radius):
        super().__init__()
        self.radius = radius

    def computeLocalAABB(self):
        radius = self.radius + self.getSweptSphereRadius()
        self.aabb_local = coal.AABB(np.array([-radius] * 3), np.array([radius] * 3))
        self.aabb_center = np.zeros(3)
        self.aabb_radius = radius

    def computeShapeSupport(self, dir):
        # The support point does not account for the swept-sphere radius, which
        # Coal handles separately.
        return self.radius * dir / np.linalg.norm(dir)

    def computeShapeSupportSet(
        self, support_set, with_swept_sphere, num_sampled_supports, tol
    ):
        # The support set of a sphere is reduced to a single point, the support
        # point in the direction of the support set normal.
        support_set.points().clear()
        support_set.addPoint(self.computeShapeSupport(support_set.getNormal()))

    # Coal expects the distance to a plane and to a halfspace, the two witness
    # points and the normal. These implementations are left as simple as
    # possible: the distance is zero and the points are not computed.
    def computePlaneDistance(self, self_tf, plane, plane_tf):
        return 0.0, np.zeros(3), np.zeros(3), np.zeros(3)

    def computeHalfspaceDistance(self, self_tf, halfspace, halfspace_tf):
        return 0.0, np.zeros(3), np.zeros(3), np.zeros(3)


def run_distance(shape1, shape2, tf1, tf2):
    """Runs a distance query with the nearest points enabled."""
    request = coal.DistanceRequest(True)
    result = coal.DistanceResult()
    result.min_distance = coal.distance(shape1, tf1, shape2, tf2, request, result)
    return result


def run_contact_patch(shape1, shape2, tf1, tf2):
    """Runs a collision query with contact and computes the contact patch."""
    collision_request = coal.CollisionRequest(coal.CollisionRequestFlag.CONTACT, 1)
    collision_result = coal.CollisionResult()
    coal.collide(shape1, tf1, shape2, tf2, collision_request, collision_result)
    assert collision_result.isCollision()

    patch_request = coal.ContactPatchRequest()
    patch_result = coal.ContactPatchResult(patch_request)
    computer = coal.ComputeContactPatch(shape1, shape2)
    computer(tf1, tf2, collision_result, patch_request, patch_result)
    assert patch_result.numContactPatches() == 1
    return patch_result.getContactPatch(0)


class TestCustomShape(TestCase):
    def test_distance_with_sphere(self):
        """CustomSphere and Sphere of same radius give the same distance."""
        radius = 1.0
        tf1 = coal.Transform3s()
        tf2 = coal.Transform3s(np.eye(3), np.array([2.5 * radius, 0.0, 0.0]))

        other = coal.Sphere(radius)
        builtin = run_distance(coal.Sphere(radius), other, tf1, tf2)
        custom = run_distance(CustomSphere(radius), other, tf1, tf2)

        # GJK does not run on the very same geometry: the sphere is a point
        # with a swept-sphere radius for Coal, while CustomSphere has a
        # radius of its own, so the results only match approximately.
        self.assertApprox(custom.min_distance, builtin.min_distance, 1e-4)
        self.assertApprox(custom.normal, builtin.normal, 1e-4)
        self.assertApprox(custom.getNearestPoint1(), builtin.getNearestPoint1(), 1e-4)
        self.assertApprox(custom.getNearestPoint2(), builtin.getNearestPoint2(), 1e-4)

    def test_contact_patch_with_box(self):
        """CustomSphere and Sphere of same radius give the same patch."""
        radius = 1.0
        box = coal.Box(2.0, 2.0, 2.0)
        tf1 = coal.Transform3s()
        tf2 = coal.Transform3s(np.eye(3), np.array([0.0, 0.0, radius + 1.0 - 1e-2]))

        builtin = run_contact_patch(coal.Sphere(radius), box, tf1, tf2)
        custom = run_contact_patch(CustomSphere(radius), box, tf1, tf2)

        self.assertEqual(custom.size(), builtin.size())
        self.assertEqual(custom.size(), 1)
        self.assertApprox(custom.getNormal(), builtin.getNormal(), 1e-3)
        self.assertApprox(custom.penetration_depth, builtin.penetration_depth, 1e-3)
        self.assertTrue(
            np.allclose(custom.getPoint(0), builtin.getPoint(0), rtol=1e-3, atol=1e-4),
            f"{custom.getPoint(0)} !~= {builtin.getPoint(0)}",
        )

    def test_distance_with_plane_and_halfspace(self):
        """The distance to a plane and to a halfspace is the one implemented."""
        plane = coal.Plane(np.array([0.0, 0.0, 1.0]), 0.5)
        halfspace = coal.Halfspace(np.array([0.0, 0.0, 1.0]), 0.5)
        tf1 = coal.Transform3s()
        tf2 = coal.Transform3s(np.eye(3), np.array([1.3, -0.6, 0.9]))

        for other in (plane, halfspace):
            result = run_distance(CustomSphere(1.0), other, tf1, tf2)
            self.assertEqual(result.min_distance, 0.0)


if __name__ == "__main__":
    unittest.main()
