"""Independent rigid-jaw geometry tests for the green 132 mm gripper proxy.

These tests cover the new topology. The former small-gripper regression class
and its previous evidence remain intact. Tolerances: width/depth 1e-12 m and
angles 1e-12 rad. Dimensions define a simulation proxy, not calibration evidence.
"""
import math
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"python"))
from jetmax_core import GearedJawGeometry,GripperGeometry,geometry_from_spec
from dataclasses import asdict


class CoreGearedJawTests(unittest.TestCase):
    def setUp(self):self.g=GearedJawGeometry()

    def test_closed_reference_and_advertised_maximum(self):
        self.assertEqual(self.g.min_joint,0)
        self.assertEqual(self.g.min_width,0)
        self.assertEqual(self.g.joint_to_width(0),0)
        self.assertEqual(self.g.width_to_joint(0),0)
        self.assertEqual(self.g.max_width,.132)
        self.assertEqual(self.g.joint_to_width(self.g.max_joint),.132)
        self.assertEqual(self.g.width_to_joint(.132),self.g.max_joint)
        self.assertAlmostEqual(self.g.max_joint,1.0653480487288793,delta=1e-12)
        self.assertAlmostEqual(self.g.contact_reference_down(0),.082,delta=1e-12)
        self.assertAlmostEqual(self.g.pad_center_down(0),.082,delta=1e-12)

    def test_independent_thirty_degree_rigid_vector_geometry(self):
        # Rotate the right vector (-16,+66) mm by 30 degrees in Y/Z_down.
        # Independent sin30=1/2,cos30=sqrt(3)/2 values set the expected points.
        q=math.pi/6
        right_y=.016-.016*math.sqrt(3)/2+.033
        right_down=.016+.008+.066*math.sqrt(3)/2
        center_down=.016+.0075+.066*math.sqrt(3)/2
        self.assertAlmostEqual(self.g.joint_to_width(q),2*right_y,delta=1e-12)
        self.assertAlmostEqual(self.g.contact_reference_down(q),right_down,delta=1e-12)
        self.assertAlmostEqual(self.g.pad_center_down(q),center_down,delta=1e-12)
        self.assertAlmostEqual(self.g.width_to_joint(2*right_y),q,delta=1e-12)

    def test_independent_rotation_matrix_for_opposing_jaws(self):
        for q in (0,.2,.6,1.0,self.g.max_joint):
            # Right/left joints rotate -q/+q around X in the physical gripper.
            c,s=math.cos(q),math.sin(q)
            right=(.016+(-.016)*c+.066*s,.016-(-.016)*s+.066*c)
            left=(-.016+.016*c-.066*s,.016+.016*s+.066*c)
            self.assertAlmostEqual(right[0],-left[0],delta=1e-12)
            self.assertAlmostEqual(right[1],left[1],delta=1e-12)
            self.assertAlmostEqual(self.g.joint_to_width(q),right[0]-left[0],delta=1e-12)
            self.assertAlmostEqual(self.g.contact_reference_down(q),right[1],delta=1e-12)
            # A rigid jaw preserves the pivot-to-contact radius in every pose.
            self.assertAlmostEqual(math.hypot(right[0]-.016,right[1]-.016),math.hypot(.016,.066),delta=1e-12)

    def test_contact_and_center_depth_are_distinct_and_not_fixed_tcp(self):
        q=.8
        self.assertAlmostEqual(self.g.contact_reference_down(q)-self.g.pad_center_down(q),.001*math.sin(q),delta=1e-12)
        self.assertNotEqual(self.g.contact_reference_down(q),self.g.tcp_down)
        self.assertAlmostEqual(self.g.contact_reference_down(self.g.max_joint),.06195650117230424,delta=1e-12)
        self.assertAlmostEqual(self.g.pad_center_down(self.g.max_joint),.06108154366606901,delta=1e-12)
        # Depth initially grows as the inward tip rotates down, then decreases.
        peak=math.atan2(.016,.066)
        self.assertGreater(self.g.contact_reference_down(peak),self.g.contact_reference_down(0))
        self.assertGreater(self.g.contact_reference_down(peak),self.g.contact_reference_down(self.g.max_joint))

    def test_width_monotonic_and_seeded_inverse(self):
        previous=-1
        for i in range(201):
            q=self.g.max_joint*i/200;width=self.g.joint_to_width(q)
            self.assertGreater(width,previous);previous=width
            self.assertAlmostEqual(self.g.width_to_joint(width),q,delta=1e-12)
        rng=random.Random(13232)
        for _ in range(200):
            width=rng.uniform(0,.132)
            self.assertAlmostEqual(self.g.joint_to_width(self.g.width_to_joint(width)),width,delta=1e-12)

    def test_rejects_nonfinite_boolean_and_outside_boundaries(self):
        for bad in (-1e-12,.132+1e-12,float("nan"),float("inf"),float("-inf"),True,".1"):
            with self.assertRaises(ValueError):self.g.width_to_joint(bad)
        for bad in (-1e-12,self.g.max_joint+1e-12,float("nan"),float("inf"),False):
            for method in (self.g.joint_to_width,self.g.contact_reference_down,self.g.pad_center_down):
                with self.assertRaises(ValueError):method(bad)

    def test_parameterized_nonzero_closed_gap_and_ninety_degree_bound(self):
        g=GearedJawGeometry(pivot_half_span=.02,contact_inward=.01,contact_down=.05,
                            pad_center_inward=.009,max_width=.14)
        self.assertAlmostEqual(g.min_width,.02,delta=1e-12)
        self.assertAlmostEqual(g.max_joint,math.pi/2,delta=1e-12)
        self.assertAlmostEqual(g.joint_to_width(math.pi/4),2*(.02+.04/math.sqrt(2)),delta=1e-12)
        for width in (.02,.07,.14):
            self.assertAlmostEqual(g.joint_to_width(g.width_to_joint(width)),width,delta=1e-12)

    def test_invalid_geometry_is_rejected(self):
        for kwargs in ({"pivot_half_span":0},{"contact_inward":.017},{"contact_down":0},
            {"pad_center_inward":.017},{"max_width":0},{"max_width":.165},
            {"max_width":float("nan")},{"pivot_depth":-.01},{"tcp_down":float("inf")}):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):GearedJawGeometry(**kwargs)

    def test_old_small_gripper_geometry_remains_available(self):
        old=GripperGeometry()
        self.assertEqual(old.max_joint,.8)
        self.assertAlmostEqual(old.max_width,.040107792372498056,delta=1e-12)
        self.assertNotEqual(old.max_width,self.g.max_width)
        self.assertNotEqual(old.pad_center_down(.4),self.g.pad_center_down(.4))

    def test_profile_factory_dispatches_without_changing_legacy_defaults(self):
        old=geometry_from_spec(asdict(GripperGeometry()))
        new=geometry_from_spec({"type":"geared_large",**asdict(self.g)})
        self.assertIsInstance(old,GripperGeometry)
        self.assertIsInstance(new,GearedJawGeometry)
        self.assertEqual(new,self.g)
        explicit_old=geometry_from_spec({"type":"parallel_linkage",**asdict(GripperGeometry())})
        self.assertEqual(explicit_old,old)

    def test_profile_factory_rejects_unknown_or_invalid_fields(self):
        for spec in (None,[],{"type":"unknown"},{"type":None},{"type":True},
                     {"type":"geared_large","max_joint":1.0},
                     {"type":"geared_large","contact_down":float("nan")},
                     {"type":"geared_large","contact_inward":.1},
                     {"max_width":.132},{"type":"parallel_linkage","extra":1}):
            with self.subTest(spec=spec):
                with self.assertRaises(ValueError):geometry_from_spec(spec)

    def test_observed_width_reports_overshoot_without_clamping(self):
        for geometry in (self.g,GripperGeometry()):
            for q in (-1e-7,geometry.max_joint+1e-7):
                sample=geometry.observed_width(q)
                self.assertEqual(sample.joint_rad,q)
                self.assertFalse(sample.in_range)
                self.assertEqual(sample.width_m,geometry.joint_to_width(q,check_limits=False))
                self.assertNotEqual(sample.width_m,geometry.min_width if q<0 else geometry.max_width)
                self.assertEqual((sample.lower_rad,sample.upper_rad),(geometry.min_joint,geometry.max_joint))
                self.assertIn("not_independent_gap_measurement",sample.state_source)
                with self.assertRaises(ValueError):geometry.joint_to_width(q)
            for q in (0,geometry.max_joint):
                self.assertTrue(geometry.observed_width(q).in_range)

    def test_observations_still_reject_nonfinite_and_boolean(self):
        for geometry in (self.g,GripperGeometry()):
            for q in (float("nan"),float("inf"),float("-inf"),True):
                with self.assertRaises(ValueError):geometry.observed_width(q)
                with self.assertRaises(ValueError):geometry.joint_to_width(q,check_limits=False)


if __name__=="__main__":unittest.main()
