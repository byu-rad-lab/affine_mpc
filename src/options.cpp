/**
 * @file options.cpp
 * @brief This file was specifically created to implement the operator<<
 *   overload for Options without including the full <ostream> header in
 *   options.hpp.
 */

#include "affine_mpc/options.hpp"

#include <ostream>

namespace affine_mpc {

std::ostream&
print(std::ostream& os, const Options& opts, bool capitalize_bools)
{
  auto boolStr = [&capitalize_bools](const bool value) {
    if (capitalize_bools)
      return value ? "True" : "False";
    return value ? "true" : "false";
  };
  os << "Options(state_cost=" << opts.state_cost
     << ", input_cost=" << opts.input_cost
     << ", use_input_rate_cost=" << boolStr(opts.use_input_rate_cost)
     << ", use_linear_cost=" << boolStr(opts.use_linear_cost)
     << ", output_cost=" << opts.output_cost
     << ", num_outputs=" << opts.num_outputs
     << ", input_bounds=" << opts.input_bounds
     << ", min_refined_intervals=" << opts.min_refined_intervals
     << ", slew_initial_input=" << boolStr(opts.slew_initial_input)
     << ", slew_bounds=" << opts.slew_bounds
     << ", state_bounds=" << opts.state_bounds << ", bounded_states=[";
  for (size_t i{0}; i < opts.bounded_states.size(); ++i)
    os << (i ? ", " : "") << opts.bounded_states[i];
  os << ']';
  return os << ", num_general_constraints_hard="
            << opts.num_general_constraints_hard
            << ", num_general_constraints_soft="
            << opts.num_general_constraints_soft
            << ", num_terminal_constraints_hard="
            << opts.num_terminal_constraints_hard
            << ", num_terminal_constraints_soft="
            << opts.num_terminal_constraints_soft << ", model=" << opts.model
            << ')';
}

std::ostream& operator<<(std::ostream& os, const Options& opts)
{
  const bool capitalize_bools{false};
  return print(os, opts, capitalize_bools);
}

std::ostream& operator<<(std::ostream& os, const StateCostMode mode)
{
  switch (mode) {
  case StateCostMode::Off:
    return os << "Off";
  case StateCostMode::States:
    return os << "States";
  }
  return os << "StateCostMode(" << static_cast<int>(mode) << ')';
}

std::ostream& operator<<(std::ostream& os, const InputCostMode mode)
{
  switch (mode) {
  case InputCostMode::Off:
    return os << "Off";
  case InputCostMode::ControlPoints:
    return os << "ControlPoints";
  case InputCostMode::Trajectory:
    return os << "Trajectory";
  }
  return os << "InputCostMode(" << static_cast<int>(mode) << ')';
}

std::ostream& operator<<(std::ostream& os, const OutputCostMode mode)
{
  switch (mode) {
  case OutputCostMode::Off:
    return os << "Off";
  case OutputCostMode::States:
    return os << "States";
  case OutputCostMode::StatesAndInputs:
    return os << "StatesAndInputs";
  }
  return os << "OutputCostMode(" << static_cast<int>(mode) << ')';
}

std::ostream& operator<<(std::ostream& os, const StateBoundMode mode)
{
  switch (mode) {
  case StateBoundMode::Off:
    return os << "Off";
  case StateBoundMode::Hard:
    return os << "Hard";
  case StateBoundMode::Soft:
    return os << "Soft";
  }
  return os << "StateBoundMode(" << static_cast<int>(mode) << ')';
}

std::ostream& operator<<(std::ostream& os, const InputBoundMode mode)
{
  switch (mode) {
  case InputBoundMode::ControlPoints:
    return os << "ControlPoints";
  case InputBoundMode::Trajectory:
    return os << "Trajectory";
  case InputBoundMode::Refined:
    return os << "Refined";
  }
  return os << "InputBoundMode(" << static_cast<int>(mode) << ')';
}

std::ostream& operator<<(std::ostream& os, const SlewBoundMode mode)
{
  switch (mode) {
  case SlewBoundMode::Off:
    return os << "Off";
  case SlewBoundMode::ControlPoints:
    return os << "ControlPoints";
  case SlewBoundMode::Trajectory:
    return os << "Trajectory";
  }
  return os << "SlewBoundMode(" << static_cast<int>(mode) << ')';
}

std::ostream& operator<<(std::ostream& os, const ModelVariation variation)
{
  switch (variation) {
  case ModelVariation::TimeInvariant:
    return os << "TimeInvariant";
  case ModelVariation::TimeVaryingOffset:
    return os << "TimeVaryingOffset";
  case ModelVariation::TimeVarying:
    return os << "TimeVarying";
  }
  return os << "ModelVariation(" << static_cast<int>(variation) << ')';
}

} // namespace affine_mpc
