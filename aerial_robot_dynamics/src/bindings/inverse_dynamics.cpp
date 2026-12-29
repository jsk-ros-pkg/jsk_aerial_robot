#include <aerial_robot_dynamics/stability/wrench_margin.h>
#include <aerial_robot_dynamics/robot_model.h>
#include <aerial_robot_dynamics/inverse_dynamics/gimbal_solver.h>
#include <boost/python.hpp>
#include <boost/python/stl_iterator.hpp>

namespace bp = boost::python;
namespace
{
template <typename T, std::vector<std::string> T::*Member>
bp::list names(const T& obj)
{
  bp::list result;
  for (const auto& s : obj.*Member)
    result.append(s);
  return result;
}
template <typename T, std::vector<std::string> T::*Member>
void setNames(T& obj, bp::list values)
{
  (obj.*Member).assign(bp::stl_input_iterator<std::string>(values), bp::stl_input_iterator<std::string>());
}
template <auto Member, class T>
void vectorProperty(bp::class_<T>& cls, const char* name)
{
  using V = std::decay_t<decltype(std::declval<T>().*Member)>;
  cls.add_property(
      name, +[](const T& obj) { return obj.*Member; }, +[](T& obj, const V& value) { obj.*Member = value; });
}
}  // namespace
void bindInverseDynamics()
{
  using namespace aerial_robot_dynamics;
  using O = InverseDynamicsOptions;
  using G = GimbalOptions;
  using R = InverseDynamicsResult;
  using S = InverseDynamicsSolver;
  using KeepRobot = bp::with_custodian_and_ward<1, 2>;
  bp::enum_<Contact::Type>("ContactType")
      .value("POINT", Contact::Type::Point)
      .value("SURFACE", Contact::Type::Surface)
      .value("ROLLING", Contact::Type::Rolling);
  bp::class_<ExternalWrench> wrench("ExternalWrench");
  wrench.def_readwrite("frame", &ExternalWrench::frame);
  vectorProperty<&ExternalWrench::offset>(wrench, "offset");
  vectorProperty<&ExternalWrench::force>(wrench, "force");
  vectorProperty<&ExternalWrench::moment>(wrench, "moment");
  bp::class_<Contact> contact("Contact");
  vectorProperty<&Contact::min_force>(contact, "min_force");
  vectorProperty<&Contact::max_force>(contact, "max_force");
  vectorProperty<&Contact::wrench_weights>(contact, "wrench_weights");
  contact.def_readwrite("frame", &Contact::frame)
      .def_readwrite("type", &Contact::type)
      .add_property(
          "rotation", +[](const Contact& c) { return c.rotation; },
          +[](Contact& c, const Eigen::Matrix3d& v) { c.rotation = v; })
      .add_property(
          "offset", +[](const Contact& c) { return c.offset; },
          +[](Contact& c, const Eigen::Vector3d& v) { c.offset = v; })
      .def_readwrite("half_length", &Contact::half_length)
      .def_readwrite("half_width", &Contact::half_width)
      .def_readwrite("radius", &Contact::radius)
      .def_readwrite("friction", &Contact::friction)
      .def_readwrite("inner_approximation", &Contact::inner_approximation);
  bp::def("contact_wrench_cone", &contactWrenchCone);
  bp::class_<O> options("InverseDynamicsOptions");
  vectorProperty<&O::thrust_share_direction>(options, "thrust_share_direction");
  vectorProperty<&O::torque_weights>(options, "torque_weights");
  vectorProperty<&O::thrust_weights>(options, "thrust_weights");
  options
      .add_property(
          "thrust_share", +[](const O& o) { return o.thrust_share ? bp::object(*o.thrust_share) : bp::object(); },
          +[](O& o, bp::object value) {
            if (value.is_none())
              o.thrust_share.reset();
            else
              o.thrust_share = bp::extract<double>(value)();
          })
      .def_readwrite("use_thrust", &O::use_thrust)
      .def_readwrite("torque_weight", &O::torque_weight)
      .def_readwrite("thrust_weight", &O::thrust_weight)
      .def_readwrite("contact_weight", &O::contact_weight)
      .def_readwrite("tolerance", &O::tolerance)
      .add_property("unlimited_torque_joints", &names<O, &O::unlimited_torque_joints>,
                    &setNames<O, &O::unlimited_torque_joints>);
  bp::class_<G>("GimbalOptions")
      .add_property("joints", &names<G, &G::joints>, &setNames<G, &G::joints>)
      .def_readwrite("max_iterations", &G::max_iterations)
      .def_readwrite("trust_radius", &G::trust_radius)
      .def_readwrite("relative_cost_tolerance", &G::relative_cost_tolerance)
      .def_readwrite("step_weight", &G::step_weight)
      .def_readwrite("step_tolerance", &G::step_tolerance);
  bp::class_<R>("InverseDynamicsResult", bp::no_init)
      .def_readonly("solved", &R::solved)
      .def_readonly("status", &R::status)
      .add_property(
          "q", +[](const R& r) { return r.q; })
      .add_property(
          "tau", +[](const R& r) { return r.tau; })
      .add_property(
          "thrust", +[](const R& r) { return r.thrust; })
      .add_property(
          "gimbal_angles", +[](const R& r) { return r.gimbal_angles; })
      .add_property(
          "contact_wrenches", +[](const R& r) { return r.contact_wrenches; })
      .add_property(
          "dynamics_residual", +[](const R& r) { return r.dynamics_residual; })
      .def_readonly("cost", &R::cost)
      .def_readonly("iterations", &R::iterations);
  bp::class_<S, boost::noncopyable>("InverseDynamicsSolver", bp::no_init)
      .def(bp::init<PinocchioRobotModel&, bp::optional<O>>()[KeepRobot()])
      .def("add_contact", &S::addContact)
      .def("add_external_wrench", &S::addExternalWrench)
      .def("clear_external_wrenches", &S::clearExternalWrenches)
      .def("clear_contacts", &S::clearContacts)
      .def("solve", &S::solve)
      .def("solve_static", &S::solveStatic);
  bp::class_<GimbalInverseDynamicsSolver, bp::bases<S>, boost::noncopyable>("GimbalInverseDynamicsSolver", bp::no_init)
      .def(bp::init<PinocchioRobotModel&, G, bp::optional<O>>()[KeepRobot()]);
  using M = WrenchMarginOptions;
  using T = WrenchMarginResult;
  using E = WrenchMarginEvaluator;
  bp::enum_<MarginMethod>("MarginMethod")
      .value("ROBUST_LP", MarginMethod::RobustLP)
      .value("DIRECTIONAL_LP", MarginMethod::DirectionalLP);
  bp::class_<M> margin("WrenchMarginOptions");
  margin.def_readwrite("method", &M::method).def_readwrite("frame", &M::frame);
  margin.add_property("gimbal_joints", &names<M, &M::gimbal_joints>, &setNames<M, &M::gimbal_joints>)
      .def_readwrite("response_time", &M::response_time)
      .def_readwrite("angle_cap", &M::angle_cap)
      .def_readwrite("verification_scale", &M::verification_scale)
      .def_readwrite("verify_gimbal", &M::verify_gimbal)
      .def_readwrite("refinement_steps", &M::refinement_steps)
      .def_readwrite("backtracking_steps", &M::backtracking_steps);
  vectorProperty<&M::scales>(margin, "scales");
  vectorProperty<&M::vertices>(margin, "vertices");
  vectorProperty<&M::offset>(margin, "offset");
  bp::class_<T>("WrenchMarginResult", bp::no_init)
      .def_readonly("solved", &T::solved)
      .def_readonly("status", &T::status)
      .def_readonly("margin", &T::margin)
      .def_readonly("fixed_margin", &T::fixed_margin)
      .def_readonly("linearized_margin", &T::linearized_margin)
      .def_readonly("verified", &T::verified)
      .add_property(
          "gimbal_deltas", +[](const T& r) { return r.gimbal_deltas; })
      .add_property(
          "directional_margins", +[](const T& r) { return r.directional_margins; });
  bp::class_<E, bp::bases<S>, boost::noncopyable>("WrenchMarginEvaluator", bp::no_init)
      .def(bp::init<PinocchioRobotModel&, bp::optional<M, O>>()[KeepRobot()])
      .def("evaluate", &E::evaluate)
      .def("evaluate_static", &E::evaluateStatic)
      .def(
          "feasible_static",
          +[](const E& e, const Eigen::VectorXd& q, double minimum) { return e.feasibleStatic(q, minimum); },
          (bp::arg("q"), bp::arg("minimum")));
}
