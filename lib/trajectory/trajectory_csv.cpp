/******************************************************************************
 * @file   trajectory_csv.cpp
 * @brief  Saves/loads user-defined trajectories as CSV; implementation file.
 *
 * @author Christian Brice
 ******************************************************************************/

// Related Header
#include "trajectory_csv.h"

// C++ Standard Library Headers
#include <cmath>
#include <string>

// Other Library Headers
#include <QString>      // Qt::Core
#include <QStringList>  // Qt::Core

// Project Headers
#include "joint_defs.h"

/* --- TABLE OF CONTENTS ---
 * !File I/O
 */

// File Format

constexpr int kTrajectoryDecimals = 1;   // saved angle precision, i.e., "0.1"
constexpr const char* kCwAuto = "auto";  // "cw" value for Reactive Only mode

namespace Motion {

//------------------------------------------------------------------------------
// !File I/O
//------------------------------------------------------------------------------

/**
 * @brief Reads trajectory steps from a CSV file.
 *
 * @param in Open CSV file
 * @param limits Allowed joint angles, as {min, max} per `Joint::Name` (deg)
 * @param logger Logger for invalid lines
 *
 * @note Columns are found by header name, in any order. An empty cell in an
 *       optional column keeps the default value.
 *
 * @note Lines starting with '#' are comments. `std::nullopt` if any line is
 *       invalid; every invalid line is logged.
 */
std::optional<std::vector<TrajectoryStep>> ReadTrajectoryCsv(
    QTextStream& in, const std::vector<std::pair<double, double>>& limits,
    Logger& logger) {
    std::vector<TrajectoryStep> steps;
    bool valid = true;
    bool header_checked = false;

    // Columns per line, and where each one is (-1 = none)
    qsizetype n_columns = 0;
    std::vector<qsizetype> joint_columns(kNumJoints, -1);
    qsizetype hold_column = -1;
    qsizetype cw_column = -1;

    for (int line_no = 1; !in.atEnd(); ++line_no) {
        const QString line = in.readLine().trimmed();
        if (line.isEmpty() || line.startsWith('#')) {
            continue;
        }
        const QStringList fields = line.split(',');

        // First line is the header
        if (!header_checked) {
            header_checked = true;

            QStringList header;
            for (const QString& field : fields) {
                header << field.trimmed().toLower();
            }

            // Make list of expected column names based on current build
            QStringList known{"hold_s", "cw"};
            for (std::size_t i = 0; i < kNumJoints; ++i) {
                const QString name = QString::fromStdString(
                                         Joint::NameEnumToString(
                                             static_cast<Joint::Name>(i)))
                                         .toLower()
                                     + "_deg";
                known << name;
                joint_columns[i] = header.indexOf(name);
                if (joint_columns[i] < 0) {
                    logger.Warn("Header: missing column \"" + name.toStdString()
                                + "\"");
                    valid = false;
                }
            }

            // Check file header
            for (const QString& name : header) {
                if (!known.contains(name)) {
                    logger.Warn("Header: unknown column \"" + name.toStdString()
                                + "\"");
                    valid = false;
                } else if (header.count(name) > 1) {
                    logger.Warn("Header: duplicate column \""
                                + name.toStdString() + "\"");
                    valid = false;
                }
            }
            if (!valid) {
                return std::nullopt;  // columns can't be located
            }

            n_columns = header.size();
            hold_column = header.indexOf("hold_s");
            cw_column = header.indexOf("cw");
            continue;
        }

        const std::string where = "Line " + std::to_string(line_no) + ": ";
        if (fields.size() != n_columns) {
            logger.Warn(where + "expected " + std::to_string(n_columns)
                        + " values, found " + std::to_string(fields.size()));
            valid = false;
            continue;
        }

        // Parse each joint angle and check against limits
        bool is_number = false;
        std::vector<double> pose(kNumJoints);
        for (std::size_t i = 0; i < kNumJoints; ++i) {
            const auto joint = static_cast<Joint::Name>(i);
            const QString field = fields[joint_columns[i]].trimmed();
            const double deg = field.toDouble(&is_number);
            is_number &= std::isfinite(deg);  // reject NaN
            const auto& [min, max] = limits.at(i);

            if (!is_number) {
                logger.Warn(where + "\"" + field.toStdString()
                            + "\" not a number");
                valid = false;
            } else if (deg < min || deg > max) {
                logger.Warn(where + Joint::NameEnumToString(joint) + " = "
                            + FormatNum(deg) + " deg outside limits ["
                            + FormatNum(min) + ", " + FormatNum(max) + "]");
                valid = false;
            }
            pose[i] = deg;
        }
        TrajectoryStep step{std::move(pose), std::nullopt, std::nullopt,
                            std::nullopt};

        // Optional: settling/hold time between steps
        const QString hold = (hold_column < 0) ? QString()
                                               : fields[hold_column].trimmed();
        if (!hold.isEmpty()) {
            const double hold_s = hold.toDouble(&is_number);
            is_number &= std::isfinite(hold_s);  // reject inf
            if (!is_number || !(hold_s >= 0.0)) {
                logger.Warn(where + "hold_s \"" + hold.toStdString()
                            + "\" not a time >= 0");
                valid = false;
            }
            step.hold_s = hold_s;
        }

        // Optional: counterweight control (automatic, or a manual command)
        const std::string cw =
            (cw_column < 0)
                ? std::string()
                : fields[cw_column].trimmed().toLower().toStdString();
        if (cw == kCwAuto) {
            step.mode = MotionMode::kReactiveOnly;
        } else if (!cw.empty()) {
            for (const auto command :
                 {CwCommand::kIdle, CwCommand::kFill, CwCommand::kDrain}) {
                if (cw == CwCommandEnumToString(command)) {
                    step.mode = MotionMode::kManual;
                    step.cw = command;
                }
            }
            if (!step.cw) {
                logger.Warn(where + "cw \"" + cw
                            + "\" not auto, fill, drain, or idle");
                valid = false;
            }
        }

        steps.push_back(std::move(step));
    }

    if (!valid) {
        return std::nullopt;
    }
    return steps;
}

/**
 * @brief Writes trajectory steps as a CSV file.
 *
 * @param out Open CSV file
 * @param steps Steps to write
 */
void WriteTrajectoryCsv(QTextStream& out,
                        const std::vector<TrajectoryStep>& steps) {
    // Header: joint names in `Joint::Name` order, then the optional columns
    out << "# LIBRA-" << LIBRA_VERSION
        << " trajectory (columns: see README.md in bin/shared/trajectories)\n";
    QStringList header;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        const auto joint = static_cast<Joint::Name>(i);
        header << QString::fromStdString(Joint::NameEnumToString(joint)).toLower()
                      + "_deg";
    }
    header << "hold_s"
           << "cw";
    out << header.join(',') << '\n';

    // Lines: joint angles in `Joint::Name` order, then the optional columns
    for (const auto& step : steps) {
        QStringList fields;
        for (const double& deg : step.pose) {
            fields << QString::number(deg, 'f', kTrajectoryDecimals);
        }
        QString cw;  // empty = unchanged
        if (step.cw) {
            cw = QString::fromStdString(CwCommandEnumToString(*step.cw));
        } else if (step.mode == MotionMode::kReactiveOnly) {
            cw = kCwAuto;
        }
        fields << (step.hold_s ? QString::number(*step.hold_s) : QString())
               << cw;
        out << fields.join(',') << '\n';
    }
}

}  // namespace Motion
