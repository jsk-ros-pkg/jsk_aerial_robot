"""Exercise both C++ solvers through the installed bindings without a ROS master."""

import unittest
import numpy as np
import pinocchio as pin
import aerial_robot_dynamics as d


def robot(floating=True, effort=20, offset=0):
    # Two counterrotating rotors on one gimbal. Their external forces must add.
    xml = f"""<robot name="test"><m_f_rate value="0.01"/>
    <link name="base"><inertial><mass value="1"/>
    <inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
    <link name="tilt"><inertial><origin xyz="{offset} 0 0"/><mass value="0.1"/>
    <inertia ixx=".02" ixy="0" ixz="0" iyy=".02" iyz="0" izz=".02"/></inertial></link>
    <joint name="gimbal" type="revolute">
    <parent link="base"/><child link="tilt"/><axis xyz="0 1 0"/>
    <limit lower="-1" upper="1" effort="{effort}" velocity="3"/></joint>"""
    for i, sign in [(1, 1), (2, -1)]:
        xml += f"""<link name="thrust{i}"/><joint name="rotor{i}" type="continuous">
        <parent link="tilt"/><child link="thrust{i}"/><axis xyz="0 0 {sign}"/>
        <limit lower="0" upper="12" effort="1" velocity="5"/></joint>"""
    xml += "</robot>"
    config = d.Config()
    config.verbose = False
    return d.PinocchioRobotModel(xml, d.make_pinocchio_robot_description(xml), floating, config)


def contact(kind):
    c = d.Contact()
    c.frame = "base"
    c.type = kind
    c.half_length = 0.1
    c.half_width = 0.05
    c.radius = 0.1
    return c


class Solvers(unittest.TestCase):
    def test_no_rotors(self):
        xml = """<robot name="body"><link name="base"><inertial>
          <mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/>
          </inertial></link></robot>"""
        config = d.Config()
        config.verbose = False
        r = d.PinocchioRobotModel(xml, xml, True, config)
        s = d.InverseDynamicsSolver(r)
        s.add_contact(contact(d.ContactType.POINT))
        z = s.solve_static(pin.neutral(r.model))
        self.assertTrue(z.solved)
        self.assertEqual(z.thrust.size, 0)
        np.testing.assert_allclose(z.contact_wrenches.reshape(6), [0, 0, 9.81, 0, 0, 0], atol=1e-6)

    def test_line_cone(self):
        c = contact(d.ContactType.ROLLING)
        A = d.contact_wrench_cone(c)
        self.assertEqual(A.shape, (11, 5))
        # Resultant at one endpoint. The yaw moment must equal x*Fy there.
        self.assertLessEqual(max(A @ [0, 2, 10, -1, 0.2]), 1e-10)
        self.assertGreater(max(A @ [0, 2, 10, -1, -0.2]), 0)

    def test_dynamic_contact_and_gimbal(self):
        r = robot()
        opt = d.InverseDynamicsOptions()
        opt.thrust_weight = 0.01
        opt.contact_weight = 1.0
        g = d.GimbalOptions()
        g.joints = ["gimbal"]
        q = pin.neutral(r.model)
        q[-1] = 0.3
        v = np.zeros(r.nv)
        a = v.copy()
        v[-1] = 0.1
        a[-1] = 0.2
        fixed = d.InverseDynamicsSolver(r, opt)
        free = d.GimbalInverseDynamicsSolver(r, g, opt)
        c = contact(d.ContactType.SURFACE)
        for solver in [fixed, free]:
            solver.add_contact(c)
        seed = fixed.solve(q, v, a)
        z = free.solve(q, v, a)
        self.assertTrue(seed.solved and z.solved)
        self.assertLess(z.cost, seed.cost)
        self.assertLess(abs(z.q[-1]), abs(q[-1]))
        force = z.contact_wrenches.reshape(6)
        self.assertLessEqual((d.contact_wrench_cone(c) @ force).max(), opt.tolerance)
        expected = pin.rnea(r.model, r.data, z.q, v, a, r.compute_f_ext_by_thrust(z.thrust)).copy()
        expected[:6] -= force
        np.testing.assert_allclose(z.tau, expected, atol=1e-6)

    def test_caron_yaw(self):
        c = contact(d.ContactType.SURFACE)
        c.inner_approximation = False
        A = d.contact_wrench_cone(c)
        self.assertEqual(A.shape, (17, 6))
        # Friction and CoP separately permit this wrench. The coupled yaw bound rejects it.
        w = np.array([0, 5, 10, 0, 0, 0.6])
        self.assertLessEqual(max(A[:9] @ w), 1e-10)
        self.assertGreater(max(A @ w), 0)
        w[5] = 0.25
        self.assertLessEqual(max(A @ w), 1e-10)
        c.inner_approximation = True
        self.assertGreater(max(d.contact_wrench_cone(c) @ w), 0)

    def test_contacts_without_rotors_enabled(self):
        r = robot()
        opt = d.InverseDynamicsOptions()
        opt.use_thrust = False
        s = d.InverseDynamicsSolver(r, opt)
        q = pin.neutral(r.model)
        self.assertFalse(s.solve_static(q).solved)
        for kind in [d.ContactType.POINT, d.ContactType.SURFACE, d.ContactType.ROLLING]:
            s.add_contact(contact(kind))
            z = s.solve_static(q)
            self.assertTrue(z.solved, z.status)
            np.testing.assert_allclose(z.thrust, 0, atol=1e-6)
            np.testing.assert_allclose(z.contact_wrenches.reshape(6), [0, 0, 1.1 * 9.81, 0, 0, 0], atol=1e-6)
            s.clear_contacts()

    def test_contact_offset(self):
        r = robot()
        q = pin.neutral(r.model)
        opt = d.InverseDynamicsOptions()
        opt.use_thrust = False
        s = d.InverseDynamicsSolver(r, opt)
        c = contact(d.ContactType.SURFACE)
        c.offset = np.array([0.04, 0.0, 0.0])
        s.add_contact(c)
        z = s.solve_static(q)
        self.assertTrue(z.solved)
        self.assertAlmostEqual(z.contact_wrenches.reshape(6)[4], 0.04 * 1.1 * 9.81, places=6)
        s.clear_contacts()
        c.type = d.ContactType.POINT
        s.add_contact(c)
        self.assertFalse(s.solve_static(q).solved)

    def test_dynamic_and_shared_rotor_parent(self):
        r = robot()
        q = pin.neutral(r.model)
        v = np.zeros(r.nv)
        a = v.copy()
        a[2] = 1.5
        z = d.InverseDynamicsSolver(r).solve(q, v, a)
        self.assertTrue(z.solved)
        np.testing.assert_allclose(z.thrust, 1.1 * (9.81 + 1.5) / 2, atol=1e-6)
        tau = pin.rnea(r.model, r.data, q, v, a, r.compute_f_ext_by_thrust(z.thrust))
        np.testing.assert_allclose(tau, z.tau, atol=1e-6)

    def test_recover_tilt(self):
        r = robot()
        q = pin.neutral(r.model)
        q[-1] = 0.35
        self.assertFalse(d.InverseDynamicsSolver(r).solve_static(q).solved)
        g = d.GimbalOptions()
        g.joints = ["gimbal"]
        s = d.GimbalInverseDynamicsSolver(r, g)
        z = s.solve_static(q)
        self.assertTrue(z.solved, z.status)
        self.assertLess(abs(z.q[-1]), 1e-6)
        self.assertGreater(z.iterations, 0)
        np.testing.assert_equal(q[:-1], z.q[:-1])
        np.testing.assert_allclose(z.dynamics_residual, 0, atol=1e-6)
        c = contact(d.ContactType.POINT)
        c.frame = "tilt"
        s.add_contact(c)
        with self.assertRaises(ValueError):
            s.solve_static(q)

    def test_torque_limits_independent_of_angle(self):
        r = robot(False, effort=0.01, offset=0.2)
        q = pin.neutral(r.model)
        self.assertFalse(d.InverseDynamicsSolver(r).solve_static(q).solved)
        opt = d.InverseDynamicsOptions()
        opt.unlimited_torque_joints = ["gimbal"]
        z = d.InverseDynamicsSolver(r, opt).solve_static(q)
        self.assertTrue(z.solved)
        np.testing.assert_equal(q, z.q)
        np.testing.assert_allclose(z.tau, [-0.1962], atol=1e-6)

    def test_net_load_share(self):
        r = robot()
        opt = d.InverseDynamicsOptions()
        self.assertIsNone(opt.thrust_share)
        opt.thrust_share = 0.25
        g = d.GimbalOptions()
        g.joints = ["gimbal"]
        q = pin.neutral(r.model)
        a = np.zeros(r.nv)
        a[2] = 1.0
        load = d.ExternalWrench()
        load.frame = "tilt"
        load.force = np.array([0.0, 0.0, -2.0])
        for s in (
            d.InverseDynamicsSolver(r, opt),
            d.GimbalInverseDynamicsSolver(r, g, opt),
        ):
            self.assertFalse(s.solve_static(q).solved)
            s.add_contact(contact(d.ContactType.SURFACE))
            s.add_external_wrench(load)
            s.add_external_wrench(load)
            z = s.solve(q, np.zeros(r.nv), a)
            self.assertTrue(z.solved, z.status)
            net = 1.1 * 10.81 + 4
            self.assertAlmostEqual(z.thrust.sum(), net / 4, places=6)
            self.assertAlmostEqual(z.contact_wrenches.reshape(6)[2], net * 0.75, places=6)
            self.assertEqual(z.dynamics_residual.size, r.nv)
            s.clear_external_wrenches()
            self.assertAlmostEqual(s.solve_static(q).thrust.sum(), 1.1 * 9.81 / 4, places=6)
        opt.thrust_share = None
        self.assertIsNone(opt.thrust_share)

    def test_world_share_direction_on_tilted_base(self):
        r = robot()
        q = pin.neutral(r.model)
        pitch = 0.35
        R = pin.rpy.rpyToMatrix(0.0, pitch, 0.0)
        q[3:7] = pin.Quaternion(R).coeffs()
        c = contact(d.ContactType.SURFACE)
        c.rotation = R.T.copy()  # contact axes coincide with world axes
        g = d.GimbalOptions()
        g.joints = ["gimbal"]
        g.relative_cost_tolerance = 1.0e-11
        load = d.ExternalWrench()
        load.frame = "base"
        load.force = np.array([-0.7, 0.0, -2.0])
        net = np.array([0.0, 0.0, 1.1 * 9.81]) - load.force
        opt = d.InverseDynamicsOptions()
        opt.thrust_share = 0.3
        opt.contact_weight = 1.0
        np.testing.assert_equal(opt.thrust_share_direction, [0.0, 0.0, 1.0])
        for axis in (None, np.array([1.0, 0.0, 3.0])):
            if axis is not None:
                opt.thrust_share_direction = axis
            direction = opt.thrust_share_direction
            fixed = d.InverseDynamicsSolver(r, opt)
            free = d.GimbalInverseDynamicsSolver(r, g, opt)
            for s in (fixed, free):
                s.add_external_wrench(load)
                s.add_contact(c)
            seed = fixed.solve_static(q)
            z = free.solve_static(q)
            for result in (seed, z):
                self.assertTrue(result.solved, result.status)
                angle = pitch + result.q[-1]
                thrust = result.thrust.sum() * np.array([np.sin(angle), 0.0, np.cos(angle)])
                self.assertAlmostEqual(direction @ thrust, opt.thrust_share * (direction @ net), places=6)
                np.testing.assert_allclose(thrust + result.contact_wrenches.reshape(6)[:3], net, atol=1.0e-6)
            self.assertLess(z.cost, seed.cost)
            delta = np.zeros_like(q)
            delta[-1] = 1.0e-5
            slope = (fixed.solve_static(z.q + delta).cost - fixed.solve_static(z.q - delta).cost) / 2.0e-5
            self.assertLess(abs(slope), 0.01)

    def test_invalid_share_direction(self):
        r = robot()
        opt = d.InverseDynamicsOptions()
        opt.thrust_share = 0.5
        for value in [0.0, np.nan, np.inf]:
            opt.thrust_share_direction = np.array([value, 0.0, 0.0])
            with self.assertRaises(ValueError):
                d.InverseDynamicsSolver(r, opt)

    def test_world_load_on_moving_gimbal(self):
        r = robot()
        opt = d.InverseDynamicsOptions()
        opt.thrust_share = 0.5
        opt.torque_weights = np.array([3.0])
        opt.contact_weight = 1.0
        g = d.GimbalOptions()
        g.joints = ["gimbal"]
        q = pin.neutral(r.model)
        q[-1] = 0.27
        g.relative_cost_tolerance = 1.0e-10
        load = d.ExternalWrench()
        load.frame = "tilt"
        load.offset = np.array([0.04, 0.0, 0.01])
        load.force = np.array([0.2, 0.0, -2.0])
        load.moment = np.array([0.0, 0.02, 0.0])
        fixed = d.InverseDynamicsSolver(r, opt)
        free = d.GimbalInverseDynamicsSolver(r, g, opt)
        for s in (fixed, free):
            s.add_contact(contact(d.ContactType.SURFACE))
            s.add_external_wrench(load)
        seed = fixed.solve_static(q)
        z = free.solve_static(q)
        self.assertTrue(seed.solved and z.solved, z.status)
        self.assertLess(z.cost, seed.cost)
        for result in (seed, z):
            angle = result.q[-1]
            offset = pin.rpy.rpyToMatrix(0.0, angle, 0.0) @ load.offset
            moment = load.moment + np.cross(offset, load.force)
            self.assertAlmostEqual(float(np.ravel(result.tau)[-1]), -moment[1], places=6)
            self.assertAlmostEqual(np.cos(angle) * result.thrust.sum(), (1.1 * 9.81 + 2) / 2, places=6)
            self.assertAlmostEqual(result.contact_wrenches.reshape(6)[4], -moment[1], places=6)
        # Verify stationarity against the original nonlinear allocation cost.
        delta = np.zeros_like(q)
        delta[-1] = 1.0e-5
        slope = (fixed.solve_static(z.q + delta).cost - fixed.solve_static(z.q - delta).cost) / 2.0e-5
        self.assertLess(abs(slope), 0.01)

    def test_force_bounds(self):
        r = robot()
        q = pin.neutral(r.model)
        for kind in [d.ContactType.POINT, d.ContactType.SURFACE, d.ContactType.ROLLING]:
            s = d.InverseDynamicsSolver(r)
            c = contact(kind)
            c.max_force = np.array([np.inf, np.inf, 4.0])
            s.add_contact(c)
            z = s.solve_static(q)
            self.assertTrue(z.solved, z.status)
            self.assertAlmostEqual(z.contact_wrenches.reshape(6)[2], 4.0, places=6)
            s.clear_contacts()
            c.min_force = np.array([-np.inf, -np.inf, 12.0])
            c.max_force = np.array([np.inf, np.inf, 13.0])
            s.add_contact(c)
            self.assertFalse(s.solve_static(q).solved)
        s = d.InverseDynamicsSolver(r)
        c = contact(d.ContactType.POINT)
        c.min_force = c.max_force = np.array([-1.0, 0.0, 6.0])
        s.add_contact(c)
        self.assertFalse(s.solve_static(q).solved)
        load = d.ExternalWrench()
        load.frame = "base"
        load.force = np.array([1.0, 0.0, 0.0])
        s.add_external_wrench(load)
        z = s.solve_static(q)
        self.assertTrue(z.solved)
        np.testing.assert_allclose(z.contact_wrenches.reshape(6)[:3], c.min_force, atol=1e-6)

    def test_diagonal_weights(self):
        r = robot()
        opt = d.InverseDynamicsOptions()
        opt.thrust_weights = np.array([1.0, 3.0])
        opt.thrust_share = 0.5
        s = d.InverseDynamicsSolver(r, opt)
        c = contact(d.ContactType.SURFACE)
        c.wrench_weights = np.ones(6)
        s.add_contact(c)
        c.wrench_weights = np.array([1.0, 1.0, 2.0, 1.0, 1.0, 1.0])
        s.add_contact(c)
        z = s.solve_static(pin.neutral(r.model))
        self.assertTrue(z.solved)
        # The surfaces also balance the counterrotating rotors' drag.
        w = z.contact_wrenches
        self.assertAlmostEqual(w[0, 2], 2 * w[1, 2], places=6)
        self.assertGreater(z.thrust[0], 2.99 * z.thrust[1])
        expected = opt.thrust_weights @ z.thrust**2 + w[0] @ w[0] + c.wrench_weights @ w[1] ** 2
        self.assertAlmostEqual(2 * z.cost, expected, places=6)

    def test_invalid_load_settings(self):
        r = robot()
        s = d.InverseDynamicsSolver(r)
        for field, value in [
            ("thrust_share", -0.1),
            ("thrust_share", 1.1),
            ("thrust_weights", np.ones(3)),
            ("torque_weights", np.zeros(1)),
        ]:
            opt = d.InverseDynamicsOptions()
            setattr(opt, field, value)
            with self.assertRaises(ValueError):
                d.InverseDynamicsSolver(r, opt)
        load = d.ExternalWrench()
        with self.assertRaises(ValueError):
            s.add_external_wrench(load)
        c = contact(d.ContactType.POINT)
        c.max_force = np.array([1.0, 1.0, -1.0])
        with self.assertRaises(ValueError):
            s.add_contact(c)

    def test_invalid(self):
        r = robot()
        s = d.InverseDynamicsSolver(r)
        with self.assertRaises(ValueError):
            s.solve_static(np.zeros(r.nq))
        with self.assertRaises(ValueError):
            s.add_contact(d.Contact())
        g = d.GimbalOptions()
        g.joints = ["missing"]
        with self.assertRaises(ValueError):
            d.GimbalInverseDynamicsSolver(r, g)


class WrenchMargin(unittest.TestCase):
    methods = (d.MarginMethod.ROBUST_LP, d.MarginMethod.DIRECTIONAL_LP)

    def test_contact_and_thrust_share(self):
        r = robot()
        q = pin.neutral(r.model)
        opt = d.InverseDynamicsOptions()
        opt.thrust_share = 0.5
        c = contact(d.ContactType.POINT)
        c.max_force = np.array([np.inf, np.inf, 7.0])
        w = d.ExternalWrench()
        w.frame = "base"
        w.force = np.array([0.0, 0.0, -1.0])
        for method in self.methods:
            mo = d.WrenchMarginOptions()
            mo.method = method
            mo.vertices = np.array([np.eye(6)[2], -np.eye(6)[2]])
            mo.scales = np.array([1.0, 1.0, 2.0, 1.0, 1.0, 1.0])
            s = d.WrenchMarginEvaluator(r, mo, opt)
            s.add_contact(c)
            s.add_external_wrench(w)
            v = np.zeros(r.model.nv)
            a = v.copy()
            a[2] = 0.5
            load = 1.1 * (9.81 + a[2]) + 1
            z = s.evaluate(q, v, a)
            self.assertTrue(z.solved, z.status)
            self.assertAlmostEqual(z.margin, (14 - load) / 2)
            if method == d.MarginMethod.DIRECTIONAL_LP:
                np.testing.assert_allclose(z.directional_margins, [load / 2, (14 - load) / 2])

    def test_threshold_feasibility(self):
        r = robot()
        q = pin.neutral(r.model)
        opt = d.InverseDynamicsOptions()
        opt.use_thrust = False
        s = d.WrenchMarginEvaluator(r, d.WrenchMarginOptions(), opt)
        self.assertFalse(s.feasible_static(q, 0.0))
        c = contact(d.ContactType.SURFACE)
        s.add_contact(c)
        limit = 1.1 * 9.81 * c.half_width
        for threshold in (0.0, limit, limit + 1e-4):
            self.assertEqual(s.feasible_static(q, threshold), threshold <= limit)
        for threshold in (-1.0, np.inf, np.nan):
            with self.assertRaises(ValueError):
                s.feasible_static(q, threshold)

    def test_friction_and_moment(self):
        r = robot()
        q = pin.neutral(r.model)
        opt = d.InverseDynamicsOptions()
        opt.use_thrust = False
        c = contact(d.ContactType.SURFACE)
        weight = 1.1 * 9.81
        for method in self.methods:
            mo = d.WrenchMarginOptions()
            mo.method = method
            s = d.WrenchMarginEvaluator(r, mo, opt)
            s.add_contact(c)
            z = s.evaluate_static(q)
            self.assertTrue(z.solved, z.status)
            self.assertAlmostEqual(z.margin, weight * c.half_width)
            if method == d.MarginMethod.DIRECTIONAL_LP:
                self.assertAlmostEqual(z.directional_margins[0], weight * c.friction / np.sqrt(2))
                self.assertTrue(np.isinf(z.directional_margins[8]))
            s.clear_contacts()
            self.assertEqual(s.evaluate_static(q).status, "nominal_infeasible")

    def test_zero_margin_and_offset_torque(self):
        r = robot(effort=0.2)
        q = pin.neutral(r.model)
        for method in self.methods:
            mo = d.WrenchMarginOptions()
            mo.method = method
            z = d.WrenchMarginEvaluator(r, mo).evaluate_static(q)
            self.assertTrue(z.solved, z.status)
            self.assertAlmostEqual(z.margin, 0)
            mo.frame = "tilt"
            mo.offset = np.array([0.5, 0.0, 0.0])
            mo.vertices = np.eye(6)[2:3]
            s = d.WrenchMarginEvaluator(r, mo)
            s.add_contact(contact(d.ContactType.SURFACE))
            self.assertAlmostEqual(s.evaluate_static(q).margin, 0.4)

    def test_asymmetric_nominal_and_unbounded(self):
        r = robot()
        q = pin.neutral(r.model)
        opt = d.InverseDynamicsOptions()
        opt.use_thrust = False
        for method in self.methods:
            mo = d.WrenchMarginOptions()
            mo.method = method
            mo.vertices = np.eye(6)[2:3]
            # Upward disturbance alone could support the weight, but zero cannot.
            z = d.WrenchMarginEvaluator(r, mo, opt).evaluate_static(q)
            self.assertFalse(z.solved)
            self.assertEqual(z.status, "nominal_infeasible")
            mo.vertices = -np.eye(6)[2:3]
            s = d.WrenchMarginEvaluator(r, mo, opt)
            s.add_contact(contact(d.ContactType.POINT))
            z = s.evaluate_static(q)
            self.assertEqual(z.status, "unbounded")
            self.assertTrue(np.isinf(z.margin))

    def test_invalid_vertices(self):
        mo = d.WrenchMarginOptions()
        mo.vertices = np.zeros((2, 6))
        with self.assertRaises(ValueError):
            d.WrenchMarginEvaluator(robot(), mo)


class GimbalResponse(unittest.TestCase):
    def options(self, t=0.02):
        o = d.WrenchMarginOptions()
        o.gimbal_joints = ["gimbal"]
        o.response_time = t
        o.vertices = np.array([np.eye(6)[0], -np.eye(6)[0]])
        return o

    def test_time_velocity_and_angle_cap(self):
        r = robot()
        q = pin.neutral(r.model)
        weight = 1.1 * 9.81
        for method in WrenchMargin.methods:
            for t in (0.0, 0.01, 0.02, 0.1):
                o = self.options(t)
                o.method = method
                result = d.WrenchMarginEvaluator(r, o).evaluate_static(q)
                self.assertTrue(result.solved and result.verified, result.status)
                self.assertAlmostEqual(result.fixed_margin, 0.0)
                limit = min(t * 3.0, o.angle_cap)
                self.assertAlmostEqual(result.margin, weight * limit, places=6)
                if not t:
                    continue
                angles = result.gimbal_deltas.reshape(2)
                self.assertLessEqual(np.max(abs(angles)), limit + 1e-9)
                # Exact force balance requires tan(theta), not the small-angle approximation.
                np.testing.assert_allclose(weight * np.tan(angles), [-result.margin, result.margin], atol=1e-6)
                for sign, theta in zip([1, -1], angles):
                    trial = q.copy()
                    trial[-1] += theta
                    w = d.ExternalWrench()
                    w.frame = "base"
                    w.force = np.array([sign * result.margin, 0.0, 0.0])
                    check = d.InverseDynamicsSolver(r)
                    check.add_external_wrench(w)
                    self.assertTrue(check.solve_static(trial).solved)

    def test_threshold_response(self):
        r = robot()
        q = pin.neutral(r.model)
        for t in (0.0, 0.02):
            s = d.WrenchMarginEvaluator(r, self.options(t))
            for threshold in (0.0, 0.6, 0.7):
                self.assertEqual(s.feasible_static(q, threshold), threshold <= s.evaluate_static(q).margin)

    def test_linearization_overestimate(self):
        r = robot()
        q = pin.neutral(r.model)
        o = self.options(0.1)
        # An upward component unloads the rotor and reduces its lateral gain.
        o.vertices = np.array([[1.0, 0.0, 1.0, 0.0, 0.0, 0.0]])
        o.verify_gimbal = False
        estimate = d.WrenchMarginEvaluator(r, o).evaluate_static(q)
        self.assertFalse(estimate.verified)
        exact = 1.1 * 9.81 * np.tan(o.angle_cap) / (1 + np.tan(o.angle_cap))
        self.assertGreater(estimate.margin, exact)
        with self.assertRaises(ValueError):
            d.WrenchMarginEvaluator(r, o).feasible_static(q, exact)
        o.verify_gimbal = True
        self.assertFalse(d.WrenchMarginEvaluator(r, o).feasible_static(q, (estimate.margin + exact) / 2))
        z = d.WrenchMarginEvaluator(r, o).evaluate_static(q)
        self.assertTrue(z.verified and z.solved)
        self.assertGreater(z.margin, 0.0)
        self.assertLessEqual(z.margin, exact + 1.0e-6)
        self.assertAlmostEqual(z.linearized_margin, estimate.margin)
        o.backtracking_steps = 0
        z = d.WrenchMarginEvaluator(r, o).evaluate_static(q)
        self.assertEqual(z.status, "fixed_verification_failed")
        self.assertAlmostEqual(z.margin, 0.0)

    def test_position_limit_and_known_load(self):
        r = robot()
        q = pin.neutral(r.model)
        q[-1] = 0.95
        o = self.options(0.1)
        solver = d.WrenchMarginEvaluator(r, o)
        w = d.ExternalWrench()
        w.frame = "base"
        w.force = np.array([-1.1 * 9.81 * np.tan(q[-1]), 0.0, 0.0])
        solver.add_external_wrench(w)
        z = solver.evaluate_static(q)
        self.assertTrue(z.solved, z.status)
        self.assertGreater(z.margin, 0.0)
        self.assertLessEqual(z.gimbal_deltas.max(), 0.05 + 1e-9)
        self.assertLessEqual(z.margin, 1.1 * 9.81 * (np.tan(1.0) - np.tan(0.95)) + 1e-6)

    def test_invalid_response_and_nominal(self):
        r = robot()
        q = pin.neutral(r.model)
        for joints in ([], ["missing"], ["gimbal", "gimbal"]):
            o = self.options()
            o.gimbal_joints = joints
            with self.assertRaises(ValueError):
                d.WrenchMarginEvaluator(r, o)
        for t in [-1.0, np.inf, np.nan]:
            with self.assertRaises(ValueError):
                d.WrenchMarginEvaluator(r, self.options(t))
        s = d.WrenchMarginEvaluator(r, self.options())
        with self.assertRaises(ValueError):
            s.evaluate(q, np.ones(r.model.nv), np.zeros(r.model.nv))
        q[-1] = 0.01
        self.assertFalse(s.evaluate_static(q).solved)
        c = contact(d.ContactType.POINT)
        c.frame = "tilt"
        s.add_contact(c)
        with self.assertRaises(ValueError):
            s.evaluate_static(q)


if __name__ == "__main__":
    unittest.main()
