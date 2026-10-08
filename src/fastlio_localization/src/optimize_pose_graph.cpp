// Offline 6-DoF pose graph optimization. No ROS initialization or subscriptions.
// Relative-pose formulation follows the Ceres pose_graph_3d example; independently implemented.
#include <ceres/ceres.h>
#include <ceres/version.h>
#include <Eigen/Geometry>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

struct Pose {
  Eigen::Vector3d position;
  Eigen::Quaterniond rotation;
};
struct Edge {
  int from, to, loop;
  Pose measurement;
  std::array<double, 6> sigma;
};

Pose read_pose(std::istream& input) {
  double x, y, z, qx, qy, qz, qw;
  if (!(input >> x >> y >> z >> qx >> qy >> qz >> qw))
    throw std::runtime_error("Truncated pose");
  Pose pose{Eigen::Vector3d(x, y, z), Eigen::Quaterniond(qw, qx, qy, qz)};
  if (!pose.position.allFinite() || !pose.rotation.coeffs().allFinite() ||
      std::abs(pose.rotation.norm() - 1.0) > 1e-5)
    throw std::runtime_error("Nonfinite pose or invalid quaternion");
  pose.rotation.normalize();
  return pose;
}

struct RelativeResidual {
  Edge edge;
  template <typename T>
  bool operator()(const T* p0, const T* q0, const T* p1, const T* q1, T* residual) const {
    const Eigen::Map<const Eigen::Matrix<T, 3, 1>> a(p0), b(p1);
    const Eigen::Map<const Eigen::Quaternion<T>> qa(q0), qb(q1);
    const Eigen::Matrix<T, 3, 1> translation = qa.conjugate() * (b - a);
    const Eigen::Quaternion<T> relative = qa.conjugate() * qb;
    Eigen::Quaternion<T> error = edge.measurement.rotation.template cast<T>() * relative.conjugate();
    if (error.w() < T(0)) error.coeffs() *= T(-1);
    for (int i = 0; i < 3; ++i) {
      residual[i] = (translation[i] - T(edge.measurement.position[i])) / T(edge.sigma[i]);
      residual[i + 3] = T(2) * error.vec()[i] / T(edge.sigma[i + 3]);
    }
    return true;
  }
};

int main(int argc, char** argv) {
  try {
    if (argc != 6) {
      std::cerr << "Usage: optimize_pose_graph INPUT OUTPUT REPORT ITERATIONS ROBUST_SCALE\n";
      return 2;
    }
    const int iterations = std::stoi(argv[4]);
    const double robust_scale = std::stod(argv[5]);
    if (iterations <= 0 || !std::isfinite(robust_scale) || robust_scale <= 0)
      throw std::runtime_error("Invalid solver options");
    std::ifstream input(argv[1]);
    std::string magic;
    int count, edge_count;
    if (!(input >> magic >> count >> edge_count) || magic != "FASTLIO_GRAPH_V1" ||
        count < 2 || edge_count < count - 1)
      throw std::runtime_error("Invalid graph header");
    std::vector<Pose> poses;
    for (int i = 0; i < count; ++i) {
      int index;
      if (!(input >> index) || index != i) throw std::runtime_error("Nonconsecutive vertex IDs");
      poses.push_back(read_pose(input));
    }
    std::vector<Edge> edges;
    std::set<std::tuple<int, int, int>> unique;
    std::vector<bool> chain(count - 1, false);
    int loops = 0;
    for (int i = 0; i < edge_count; ++i) {
      Edge edge;
      if (!(input >> edge.from >> edge.to >> edge.loop) || edge.from < 0 || edge.to >= count ||
          edge.from >= edge.to || (edge.loop != 0 && edge.loop != 1))
        throw std::runtime_error("Invalid edge indices/type");
      if (!unique.emplace(edge.from, edge.to, edge.loop).second)
        throw std::runtime_error("Duplicate graph edge");
      edge.measurement = read_pose(input);
      for (double& sigma : edge.sigma)
        if (!(input >> sigma) || !std::isfinite(sigma) || sigma <= 0)
          throw std::runtime_error("Invalid edge weight");
      if (!edge.loop) {
        if (edge.to != edge.from + 1) throw std::runtime_error("Odometry must connect adjacent vertices");
        chain[edge.from] = true;
      } else ++loops;
      edges.push_back(edge);
    }
    for (bool connected : chain)
      if (!connected) throw std::runtime_error("Incomplete odometry chain");
    if (input >> magic) throw std::runtime_error("Unexpected trailing graph data");

    ceres::Problem problem;
    for (auto& pose : poses) {
      problem.AddParameterBlock(pose.position.data(), 3);
      problem.AddParameterBlock(pose.rotation.coeffs().data(), 4, new ceres::EigenQuaternionManifold);
    }
    for (const auto& edge : edges) {
      auto* cost = new ceres::AutoDiffCostFunction<RelativeResidual, 6, 3, 4, 3, 4>(
        new RelativeResidual{edge});
      problem.AddResidualBlock(cost, edge.loop ? new ceres::HuberLoss(robust_scale) : nullptr,
        poses[edge.from].position.data(), poses[edge.from].rotation.coeffs().data(),
        poses[edge.to].position.data(), poses[edge.to].rotation.coeffs().data());
    }
    problem.SetParameterBlockConstant(poses.front().position.data());
    problem.SetParameterBlockConstant(poses.front().rotation.coeffs().data());
    ceres::Solver::Options options;
    options.max_num_iterations = iterations;
    options.num_threads = 1;
    options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
    options.function_tolerance = 1e-10;
    options.gradient_tolerance = 1e-12;
    options.parameter_tolerance = 1e-10;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    const bool passed = summary.IsSolutionUsable() && std::isfinite(summary.final_cost) &&
      summary.final_cost <= summary.initial_cost + 1e-8;
    std::ofstream report(argv[3]);
    if (!report) throw std::runtime_error("Cannot write solver report");
    report << std::setprecision(17) << "{\n  \"passed\": " << (passed ? "true" : "false")
      << ",\n  \"ceres_version\": \"" << CERES_VERSION_STRING << "\""
      << ",\n  \"nodes\": " << count << ",\n  \"loop_edges\": " << loops
      << ",\n  \"initial_cost\": " << summary.initial_cost
      << ",\n  \"final_cost\": " << summary.final_cost
      << ",\n  \"iterations\": " << summary.iterations.size()
      << ",\n  \"elapsed_s\": " << summary.total_time_in_seconds
      << ",\n  \"first_pose_fixed\": true\n}\n";
    std::cout << summary.BriefReport() << '\n';
    if (!passed) return 1;
    std::ofstream output(argv[2]);
    if (!output) throw std::runtime_error("Cannot write optimized poses");
    output << std::setprecision(17);
    for (int i = 0; i < count; ++i)
      output << i << ' ' << poses[i].position.transpose() << ' '
        << poses[i].rotation.coeffs().transpose() << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Pose graph error: " << error.what() << '\n';
    return 2;
  }
}
