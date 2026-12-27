#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <iostream>
#include <gtsam/geometry/Point3.h>

using gtsam::Point3;
using gtsam::symbol_shorthand::X;   // X(0), X(1), ... name the positions







int main() {
    const auto noise = gtsam::noiseModel::Isotropic::Sigma(3, 0.1);

    // The facts
    gtsam::NonlinearFactorGraph graph;
    graph.emplace_shared<gtsam::PriorFactor<Point3>>(X(0), Point3(0.0, 0, 0), noise);
    graph.emplace_shared<gtsam::BetweenFactor<Point3>>(X(0), X(1), Point3(1.0, 0, 0), noise);
    graph.emplace_shared<gtsam::PriorFactor<Point3>>(X(1), Point3(1.3, 0, 0), noise);

    // A rough first guess
    gtsam::Values guess;
    guess.insert(X(0), Point3(0, 0, 0));
    guess.insert(X(1), Point3(0, 0, 0));

    const gtsam::Values result = gtsam::LevenbergMarquardtOptimizer(graph, guess).optimize();
    std::cout << "x0 north: " << result.at<Point3>(X(0)).x() << "\n"
              << "x1 north: " << result.at<Point3>(X(1)).x() << "\n";
}