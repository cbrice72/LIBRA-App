/******************************************************************************
 * @file   trajectory_csv.h
 * @brief  Saves/loads user-defined trajectories as CSV; header file.
 *
 * @author Christian Brice
 ******************************************************************************/

#pragma once

// C++ Standard Library Headers
#include <optional>
#include <utility>
#include <vector>

// Other Library Headers
#include <QTextStream>  // Qt::Core

// Project Headers
#include "logger.h"
#include "motion_defs.h"

namespace Motion {

[[nodiscard]] std::optional<std::vector<TrajectoryStep>> ReadTrajectoryCsv(
    QTextStream& in, const std::vector<std::pair<double, double>>& limits,
    Logger& logger);
void WriteTrajectoryCsv(QTextStream& out,
                        const std::vector<TrajectoryStep>& steps);

}  // namespace Motion
