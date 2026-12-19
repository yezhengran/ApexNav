#pragma once

namespace apexnav_planner {
// Nominal dimensions in metres. Only use the compact profile when all
// attachments fit within the stock 416 mm wide chassis.
struct TracerFootprint {
  double left, right, allowance;
  static constexpr double half_length=.21375;
};

constexpr TracerFootprint tracerFootprint(bool compact)
{
  return compact ? TracerFootprint{.20,.20,.12} : TracerFootprint{.385,.315,.15};
}
static_assert(tracerFootprint(true).left+tracerFootprint(true).allowance >= .208);
}  // namespace apexnav_planner
