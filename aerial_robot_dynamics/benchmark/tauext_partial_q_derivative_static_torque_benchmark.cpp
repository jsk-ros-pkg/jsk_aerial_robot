#include <benchmark/benchmark.h>
#include <aerial_robot_dynamics/robot_model.h>
#include <aerial_robot_dynamics/robot_model_ros.h>
#include <aerial_robot_dynamics/math_utils.h>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "test");
  ros::NodeHandle nh;

  aerial_robot_dynamics::PinocchioRobotModelRos pinocchio_robot_model_ros(nh);

  aerial_robot_dynamics::PinocchioRobotModel::Config config;
  config.verbose = false;  // print only the benchmark output
  aerial_robot_dynamics::PinocchioRobotModel pinocchio_robot_model(
      pinocchio_robot_model_ros.getPinocchioRobotModel()->getRobotDescription(),
      pinocchio_robot_model_ros.getPinocchioRobotModel()->getPinocchioRobotDescription(), true, config);

  const int DATA_SIZE = 4096;
  std::vector<Eigen::VectorXd> q_vec(DATA_SIZE);
  std::vector<Eigen::VectorXd> thrust_vec(DATA_SIZE);

  for (int i = 0; i < DATA_SIZE; i++)
  {
    q_vec[i] = pinocchio::randomConfiguration(*(pinocchio_robot_model.getModel()));
    thrust_vec[i] = Eigen::VectorXd::Ones(pinocchio_robot_model.getRotorNum());
    aerial_robot_dynamics::addNoise(thrust_vec[i], 0.1);
  }

  using RobotModel = aerial_robot_dynamics::PinocchioRobotModel;
  auto register_benchmark = [&](const char* name, auto derivative) {
    benchmark::RegisterBenchmark(name, [&, derivative](benchmark::State& state) {
      size_t idx = 0;
      for (auto _ : state)
      {
        const auto& q = q_vec[idx & (DATA_SIZE - 1)];
        const auto& thrust = thrust_vec[idx & (DATA_SIZE - 1)];
        Eigen::MatrixXd dtau_dq = (pinocchio_robot_model.*derivative)(q, thrust);
        benchmark::DoNotOptimize(dtau_dq);
        idx++;
      }
    });
  };

  register_benchmark("ThrustGenforceDqStaticTorqueBenchmark",
                     &RobotModel::computeTauExtByThrustQDerivativeStaticTorque);
  register_benchmark("ThrustGenforceDqStaticTorqueWithGravityBenchmark",
                     &RobotModel::computeTauExtByThrustQDerivativeStaticTorqueWithGravity);

  benchmark::Initialize(&argc, argv);
  benchmark::RunSpecifiedBenchmarks();

  return 0;
}
