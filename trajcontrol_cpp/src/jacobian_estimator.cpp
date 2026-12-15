#include "trajcontrol_cpp/jacobian_estimator.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace trajcontrol_cpp
{

JacobianEstimator::JacobianEstimator(const Jacobian & initial, double alpha)
: initial_(initial), jacobian_(initial), alpha_(alpha)
{
}

const Jacobian & JacobianEstimator::update(const Vector3 & robot, const Vector5 & tip)
{
  if (!has_previous_) {
    previous_robot_ = robot;
    previous_tip_ = tip;
    has_previous_ = true;
  }
  const Vector3 delta_robot = robot - previous_robot_;
  const Vector5 delta_tip = tip - previous_tip_;
  const Vector5 innovation = (delta_tip - jacobian_ * delta_robot) / (delta_robot.dot(delta_robot) + 1e-9);
  jacobian_ += alpha_ * innovation * delta_robot.transpose();
  previous_robot_ = robot;
  previous_tip_ = tip;
  return jacobian_;
}

void JacobianEstimator::reset()
{
  jacobian_ = initial_;
  has_previous_ = false;
}

Jacobian loadJacobianCsv(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("Cannot open Jacobian file " + path);
  }
  Jacobian jacobian;
  std::string line;
  int row = 0;
  while (std::getline(file, line)) {
    const size_t first = line.find_first_not_of(" \t\r");
    if (first == std::string::npos || line[first] == '#') {
      continue;  // blank or comment
    }
    if (row >= 5) {
      throw std::runtime_error("Jacobian file " + path + " has more than 5 rows");
    }
    std::stringstream stream(line);
    std::string value;
    int column = 0;
    while (std::getline(stream, value, ',')) {
      if (column >= 3) {
        throw std::runtime_error("Jacobian file " + path + " has more than 3 columns");
      }
      jacobian(row, column++) = std::stod(value);
    }
    if (column != 3) {
      throw std::runtime_error("Jacobian file " + path + " has a row with fewer than 3 columns");
    }
    ++row;
  }
  if (row != 5) {
    throw std::runtime_error("Jacobian file " + path + " has fewer than 5 rows");
  }
  return jacobian;
}

}  // namespace trajcontrol_cpp
