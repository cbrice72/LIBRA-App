/******************************************************************************
 * @file   water_controller.cpp
 * @brief  Water Arduino (counterweight system) device management;
 *         implementation file.
 *
 * @author Christian Brice
 ******************************************************************************/

// Related Header
#include "water_controller.h"

// C++ Standard Library Headers
#include <algorithm>
#include <bitset>
#include <cmath>

// Other Library Headers
//   (none)

// Project Headers
//   (none)

/* --- TABLE OF CONTENTS ---
 * !Local Helpers
 * !Class Management
 * !Class Helpers
 * !Arduino Commands (slots)
 * !Volume Tracking (slots)
 */

// Bit Positions for water_cmd_

constexpr uint8_t kWaterCmdMask = 0x0F;  // lower 4 bits
constexpr uint8_t kAIn = 0b1000;
constexpr uint8_t kBIn = 0b0100;
constexpr uint8_t kAOut = 0b0010;
constexpr uint8_t kBOut = 0b0001;

// NOLINTBEGIN(readability-identifier-naming)
// Angular Thresholds for Determining Direction of Torque

constexpr double k1_8Pi = M_PI / 8.0;
constexpr double k3_8Pi = M_PI * 3.0 / 8.0;
constexpr double k5_8Pi = M_PI * 5.0 / 8.0;
constexpr double k7_8Pi = M_PI * 7.0 / 8.0;

// NOLINTEND(readability-identifier-naming)

// Volume Tracking

constexpr int kVolumeTrackPeriodMs = 1000 / 30;  // ms (30 Hz)
constexpr double kMlPerL = 1000.0;

// LIBRA-II's inflow solenoid valve sometimes doesn't open when commanded; no
// measured inflow this long after a fill command means it's stuck (arbitrary)
constexpr qint64 kInflowTimeoutMs =
    1000;  // ms (stay above FlowArduino's period)

// Each valve activation jolts the hoses and arm, so Reactive Only holds a state
// for at least this long after it opens
constexpr qint64 kMinValveOpenMs = 3000;  // ms, arbitrary

// If a CW adjustment doesn't lower torque this much within this time, that side
// is closed
constexpr qint64 kTorqueDropTimeoutMs = 5000;  // ms
constexpr double kMinTorqueDrop = 0.75;        // Nm

//------------------------------------------------------------------------------
// !Local Helpers
//------------------------------------------------------------------------------

namespace {

/**
 * @brief Stringifies the lower 4 bits of a byte array for printing (Qt doesn't
 *        seem to support this natively).
 *
 * @param bytes Byte array to convert
 */
std::string BytesToStr(const QByteArray& bytes) {
    std::string str;

    for (auto byte : bytes) {
        str += std::bitset<4>(static_cast<unsigned char>(byte) & kWaterCmdMask)
                   .to_string();
    }

    return str;
}

}  // namespace

//------------------------------------------------------------------------------
// !Class Management
//------------------------------------------------------------------------------

/**
 * @brief Standard constructor.
 *
 * @param parent Owning Qt widget
 * @param debug_mode Whether to output verbose debug text
 */
WaterController::WaterController(QObject* parent, const bool& debug_mode)
    : GenericSerialDevice(parent, debug_mode, "Water"),
      volume_timer_(new QTimer(this)) {
    water_cmd_.resize(1);  // only 4 bits needed, so reserve 1 byte
    ClearCommand();

    // Track CW volumes for the app's whole lifetime (only changes when open)
    volume_timer_->setInterval(kVolumeTrackPeriodMs);
    connect(volume_timer_, &QTimer::timeout,  // integrate flow
            this, &WaterController::TrackVolume);
    volume_clock_.start();
    volume_timer_->start();
}

//------------------------------------------------------------------------------
// !Class Helpers
//------------------------------------------------------------------------------

/**
 * @brief Sends the current command to the WaterArduino.
 */
void WaterController::OnUpdate() {
    // Stuck inflow valve: close it for one update, so the next one reopens it
    QByteArray command = water_cmd_;
    if (InflowStalled()) {
        command[0] = static_cast<char>(static_cast<uint8_t>(command[0])
                                       & ~(kAIn | kBIn));
    }

    if (serial_port_->write(command) == -1) {
        throw std::runtime_error("Failed to write to port");
    }

    SendStatus(Water::Side::kA);  // emits ReportStatus
#if LIBRA_VERSION == 1
    SendStatus(Water::Side::kB);
#endif
    SendPower();
}

/**
 * @brief Clears the current water command.
 *
 * @param side Fluid system side to clear
 */
void WaterController::ClearCommand(const Water::Side& side) {
    switch (side) {
        case Water::Side::kA:
            water_cmd_[0] &= static_cast<uint8_t>(~(kAIn | kAOut));
            break;
        case Water::Side::kB:
            water_cmd_[0] &= static_cast<uint8_t>(~(kBIn | kBOut));
            break;
        case Water::Side::kAll:
        default:
            water_cmd_[0] = 0;
            break;
    }
}

/**
 * @brief Modifies the water command of the given side(s).
 *
 * @param new_bits Bit(s) for the new command(s)
 * @param side Side(s) the command replaces (kAll = entire command)
 *
 * @see kAIn kBIn kAOut kBOut
 */
void WaterController::ModifyCommand(uint8_t new_bits, const Water::Side& side) {
    new_bits &= kWaterCmdMask;  // ensure only lower 4 bits are used

    ClearCommand(side);
    water_cmd_[0] |= static_cast<char>(new_bits);
}

/**
 * @brief Determines counterweight fill/drain command based on direction of
 *        torque acting upon central joint.
 *
 * @param torque_magnitude Arm torque magnitude (Nm); none = arm moving
 * @param torque_dir Direction of torque feedback, in radians (range: [-PI,
 *                   PI]); none = stop
 * @param hold_valves Whether to keep each side in its state for
 *                    `kMinValveOpenMs` after it opens
 *
 * @note While the arm isn't moving, an open side that doesn't lower torque by
 *       `kMinTorqueDrop` within `kTorqueDropTimeoutMs` is closed until no
 *       direction is commanded -- in every mode -- so an incorrect volume
 *       estimate can't overfill or overdrain it.
 *
 * @see HebiThread::run UpdateTorqueFeedback
 */
void WaterController::MapTorqueToCommand(
    const std::optional<double>& torque_magnitude,
    const std::optional<double>& torque_dir, const bool& hold_valves) {
    if (!reactive_cw_en_) {
        // Only allow manual control (see ForceCommand)
        return;
    }

    if (!serial_port_->isOpen()) {
        // NOTE: Unlike other isOpen checks, do NOT log a message here because
        //       this function can be called frequently by HebiThread
        return;
    }

    uint8_t command = 0;

#if LIBRA_VERSION == 1
    // Set command based on radial direction
    if (!torque_dir.has_value()) {
        command = 0;  // stop
    } else if (*torque_dir > k7_8Pi || -k7_8Pi >= *torque_dir) {
        command = kAIn | kBOut;  // 0b1001
    } else if (*torque_dir > k5_8Pi) {
        command = kBOut;  // 0b0001
    } else if (*torque_dir > k3_8Pi) {
        command = kAOut | kBOut;  // 0b0011
    } else if (*torque_dir > k1_8Pi) {
        command = kAOut;  // 0b0010
    } else if (*torque_dir > -k1_8Pi) {
        command = kBIn | kAOut;  // 0b0110
    } else if (*torque_dir > -k3_8Pi) {
        command = kBIn;  // 0b0100
    } else if (*torque_dir > -k5_8Pi) {
        command = kAIn | kBIn;  // 0b1100
    } else {
        command = kAIn;  // 0b1000
    }
#elif LIBRA_VERSION == 2
    // Set command regardless of which fluid system side is connected
    if (!torque_dir.has_value()) {
        command = 0;  // stop
    } else if (*torque_dir == 0) {
        command = kAOut | kBOut;  // 0b0011
    } else {
        command = kAIn | kBIn;  // 0b1100
    }
#endif

    // Disable commands that aren't lowering torque; they remain closed until
    // no direction is commanded
    if (!torque_dir.has_value()) {
        dropped_bits_ = 0;
    }

    const auto open_bits = static_cast<uint8_t>(
        static_cast<uint8_t>(water_cmd_[0]) & kWaterCmdMask);
    if (!torque_magnitude.has_value() || !torque_dir.has_value()
        || open_bits == 0) {
        // Arm moving/no adjustment
        drop_clock_.invalidate();
    } else if (!drop_clock_.isValid()
               || *torque_magnitude < drop_start_torque_ - kMinTorqueDrop) {
        // Adjustment just began or |τ| dropped
        drop_start_torque_ = *torque_magnitude;
        drop_clock_.restart();
    } else if (drop_clock_.elapsed() >= kTorqueDropTimeoutMs) {
        // |τ| didn't drop after some time
        dropped_bits_ |= open_bits;
        drop_clock_.invalidate();
    }

    // Never drain an estimated-empty CW (pulls air into the outflow) or fill
    // a full one; if the estimate is off, override the volume instead
    const uint8_t requested = command;
    std::string blocked_str;  // blocked sides and why, if any
    uint8_t held_mask = 0;    // bits of sides kept at their current state
    uint8_t held_bits = 0;    // ... those "current" bits
    for (std::size_t i = 0; i < Water::kSideCount; ++i) {
#if LIBRA_VERSION == 1
        const uint8_t in = (i == 0) ? kAIn : kBIn;
        const uint8_t out = (i == 0) ? kAOut : kBOut;
#elif LIBRA_VERSION == 2
        const uint8_t in = kAIn | kBIn;  // one CW, both sides' bits
        const uint8_t out = kAOut | kBOut;
#endif
        const auto side = Water::SideEnumToString(static_cast<Water::Side>(i));
        if (tanks_.at(i).volume <= 0.0 && (command & out) != 0) {
            command &= static_cast<uint8_t>(~out);
            blocked_str += (blocked_str.empty() ? "" : ", ") + side + " empty";
        }
        if (tanks_.at(i).volume >= Water::kSideCapacity && (command & in) != 0) {
            command &= static_cast<uint8_t>(~in);
            blocked_str += (blocked_str.empty() ? "" : ", ") + side + " full";
        }
        if ((command & dropped_bits_ & (in | out)) != 0) {
            command &= static_cast<uint8_t>(~(dropped_bits_ & (in | out)));
            blocked_str += (blocked_str.empty() ? "" : ", ") + side
                           + " not lowering torque";
        }

        // Continue commanding a side that opened recently, unless blocked
        auto& tank = tanks_.at(i);
        const auto old_bits = static_cast<uint8_t>(
            static_cast<uint8_t>(water_cmd_[0]) & (in | out));
        const auto limit_bits = static_cast<uint8_t>(
            (tank.volume <= 0.0 ? out : 0)
            | (tank.volume >= Water::kSideCapacity ? in : 0)
            | (dropped_bits_ & (in | out)));
        if ((command & (in | out)) == old_bits) {
            continue;
        }

        if (hold_valves && old_bits != 0 && tank.open_clock.isValid()
            && tank.open_clock.elapsed() < kMinValveOpenMs
            && (old_bits & limit_bits) == 0) {
            // Continue holding
            held_mask |= in | out;
            held_bits |= old_bits;
        } else if ((command & (in | out)) != 0) {
            // Side opens: start hold time
            tank.open_clock.restart();
        } else {
            // Side closes: nothing to hold
            tank.open_clock.invalidate();
        }
    }

    // Say once per change which sides can't act
    const auto blocked_bits = static_cast<uint8_t>(requested & ~command);
    if (blocked_bits != 0 && blocked_bits != blocked_bits_) {
        logger_->Warn("Reactive CW blocked (" + blocked_str + ")");
    }
    blocked_bits_ = blocked_bits;

    // With any part blocked, HebiThread keeps the arm moving slowly while the
    // rest of the command is still sent
    const bool cw_blocked = (blocked_bits != 0);
    if (cw_blocked != cw_blocked_) {
        cw_blocked_ = cw_blocked;
        emit ReportCwBlocked(cw_blocked);
    }

    command = static_cast<uint8_t>((command & ~held_mask) | held_bits);
    if (command == 0) {
        ClearCommand();
        return;
    }

    // If command is unchanged, do nothing
    if (command == (static_cast<uint8_t>(water_cmd_[0]) & kWaterCmdMask)) {
        return;
    }

    ModifyCommand(command);

    logger_->Debug("Set command to " + BytesToStr(water_cmd_)
                   + " (A_IN | B_IN | A_OUT | B_OUT)");
}

/**
 * @brief Clears the block state and reports that the CW can act again, if it
 *        was blocked.
 */
void WaterController::ResetBlocked() {
    blocked_bits_ = 0;
    dropped_bits_ = 0;
    drop_clock_.invalidate();
    if (cw_blocked_) {
        cw_blocked_ = false;
        emit ReportCwBlocked(false);
    }
}

/**
 * @brief Checks whether any valve is currently open.
 */
bool WaterController::IsFlowing() const {
    return serial_port_->isOpen() && !water_cmd_.isEmpty()
           && (static_cast<uint8_t>(water_cmd_[0]) & kWaterCmdMask) != 0;
}

/**
 * @brief Checks whether the inflow valve seems stuck shut: a fill command with
 *        no measured inflow for `kInflowTimeoutMs`. Restarts the wait each time
 *        it returns true.
 *
 * @note Needs FlowArduino; without flow readings, never reports a stall.
 */
bool WaterController::InflowStalled() {
    const bool filling = (static_cast<uint8_t>(water_cmd_[0]) & (kAIn | kBIn))
                         != 0;
    if (!filling || !flow_measured_ || tanks_[0].fill_rate > 0.0) {
        inflow_clock_.invalidate();
        return false;
    }

    if (!inflow_clock_.isValid()) {
        inflow_clock_.start();
        return false;
    }
    if (inflow_clock_.elapsed() < kInflowTimeoutMs) {
        return false;
    }

    logger_->Warn("No inflow " + std::to_string(kInflowTimeoutMs)
                  + " ms after fill command; toggling inflow valve");
    inflow_clock_.restart();
    return true;
}

/**
 * @brief Parses the active water command based on the specified side and
 *        reports its status.
 *
 * @param side Fluid system side to check
 */
void WaterController::SendStatus(const Water::Side& side) {
    auto state = Water::State::kStopped;

    if (serial_port_->isOpen() && !water_cmd_.isEmpty()) {
        // Parse command to get corresponding state
        auto command = static_cast<uint8_t>(water_cmd_[0]);
        switch (side) {
            case Water::Side::kA:
                if ((command & kAIn) != 0) {
                    state = Water::State::kFilling;
                } else if ((command & kAOut) != 0) {
                    state = Water::State::kDraining;
                }
                break;
#if LIBRA_VERSION == 1
            case Water::Side::kB:
                if ((command & kBIn) != 0) {
                    state = Water::State::kFilling;
                } else if ((command & kBOut) != 0) {
                    state = Water::State::kDraining;
                }
                break;
#endif
            default:
                // Do nothing (since state is initialized at the top)
                break;
        }
    }

    // Volume tracking follows valve state
    const auto index = static_cast<std::size_t>(side);
    if (index < Water::kSideCount) {
        tanks_.at(index).state = state;
    }

    emit ReportStatus(side, state);
}

/**
 * @brief Reports the estimated electrical power (W) drawn by the valves and
 *        pumps, based on each side's commanded state.
 */
void WaterController::SendPower() {
    double power = 0.0;

    for (const auto& tank : tanks_) {
        if (tank.state == Water::State::kFilling) {
            power += Water::kValvePower;
        } else if (tank.state == Water::State::kDraining) {
            power += Water::kValvePower + Water::kPumpPower;
        }
    }

    emit ReportPower(power);
}

/**
 * @brief Integrates each CW's flow rate into its volume and reports changes.
 *
 * @note Water only flows while connected, and never below empty.
 * @note CWs can be overfilled (override must be enabled), so volume isn't capped.
 */
void WaterController::TrackVolume() {
    const double dt = volume_clock_.restart() / 1000.0;  // ms -> s

    for (std::size_t i = 0; i < Water::kSideCount; ++i) {
        auto& tank = tanks_.at(i);
        const auto side = static_cast<Water::Side>(i);

        double flow = 0.0;
        if (IsOpen()) {
            if (tank.state == Water::State::kFilling) {
                flow = tank.fill_rate;
            } else if (tank.state == Water::State::kDraining
                       && tank.volume > 0.0) {
                flow = -tank.drain_rate;
            }
        }
        if (flow == 0.0 && tank.flow == 0.0 && !tank.unreported) {
            continue;  // nothing new
        }

        const double old_volume = tank.volume;
        tank.volume = std::max(tank.volume + (flow * dt), 0.0);
        tank.flow = flow;
        tank.unreported = false;
        emit ReportVolume(side, tank.volume, tank.flow);

        // Only report limit reached once
        const bool emptied = tank.volume == 0.0 && old_volume > 0.0;
        const bool filled = tank.volume >= Water::kSideCapacity
                            && old_volume < Water::kSideCapacity;
        if (emptied || filled) {
            emit TankLimitReached(side, filled);
        }
    }
}

//------------------------------------------------------------------------------
// !Arduino Commands (slots)
//------------------------------------------------------------------------------

/**
 * @brief Enables or disables reactive counterweight (fill/drain based on arm
 *        torque).
 *
 * @param enabled Whether to enable auto-compensation
 *
 * @see MapTorqueToCommand
 */
void WaterController::EnableReactiveCw(const bool& enabled) {
    if (reactive_cw_en_ == enabled) {
        return;  // no change, so do nothing
    }

    ClearCommand();  // reset the previous command when switching modes
    ResetBlocked();
    reactive_cw_en_ = enabled;

    logger_->Debug(std::string("Torque-based fill/drain ")
                   + (enabled ? "enabled" : "disabled; manual control only"));
}

/**
 * @brief Automatically updates the water command based on torque feedback.
 *        If no value is provided, the current command is cleared.
 *
 * @param torque_magnitude Arm torque magnitude (Nm); none = arm moving
 * @param torque_dir Direction of torque feedback, in radians (range: [-PI, PI])
 * @param hold_valves Whether to keep each side in its state for
 *                    `kMinValveOpenMs` after it opens
 *
 * @note Only "Reactive Only" sets `hold_valves`, via
 *       `HebiThread::UpdateTrajectoryRate`. LIBRA-II's motion controller never
 *       does, since it already models valve timing.
 *
 * @see MapTorqueToCommand
 */
void WaterController::UpdateTorqueFeedback(
    const std::optional<double>& torque_magnitude,
    const std::optional<double>& torque_dir, const bool& hold_valves) {
    if (!reactive_cw_en_) {
        return;  // don't interfere with manual control
    }

    if (torque_dir.has_value() || hold_valves) {
        MapTorqueToCommand(torque_magnitude, torque_dir, hold_valves);
    } else {
        ClearCommand();
        ResetBlocked();  // torque dropped; warn again if blocked anew
    }
}

/**
 * @brief Forces the state of a specific side of the fluid system.
 *
 * @param side Side to command
 * @param state State to force
 */
void WaterController::ForceCommand(const Water::Side& side,
                                   const Water::State& state) {
    if (!serial_port_->isOpen()) {
        emit ErrorThrown("Water - Can't force command; not connected!");
        return;
    }

    // Force-disable reactive counterweight
    EnableReactiveCw(false);

    // Modify or clear corresponding command bits
    if (state == Water::State::kStopped) {
        ClearCommand(side);
    } else {
        uint8_t mask = 0;

        if (side == Water::Side::kA || side == Water::Side::kAll) {
            mask |= (state == Water::State::kFilling) ? kAIn : kAOut;
        }
        if (side == Water::Side::kB || side == Water::Side::kAll) {
            mask |= (state == Water::State::kFilling) ? kBIn : kBOut;
        }

        ModifyCommand(mask, side);
    }

    logger_->Info("Forced command to " + BytesToStr(water_cmd_)
                  + " (A_IN | B_IN | A_OUT | B_OUT)");
}

//------------------------------------------------------------------------------
// !Volume Tracking (slots)
//------------------------------------------------------------------------------

/**
 * @brief Updates a side's fill/drain rate from measured flow. In case of error,
 *        falls back to hard-coded rates.
 *
 * @param side Fluid system side
 * @param flow Net flow rate (mL/s); positive = inflow, negative = outflow,
 *             zero = idle, -1.0 = error
 */
void WaterController::UpdateFlowRate(const Water::Side& side,
                                     const double& flow) {
    const auto index = static_cast<std::size_t>(side);
    if (index >= Water::kSideCount) {
        logger_->Warn("Ignoring flow rate for unknown fluid system side: "
                      + Water::SideEnumToString(side));
        return;
    }

    flow_measured_ = (flow != -1.0);

    auto& tank = tanks_.at(index);
    tank.fill_rate = 0;   // default: Water::kFillRate;
    tank.drain_rate = 0;  // default: Water::kDrainRate;

    if (flow > 0.0) {
        tank.fill_rate = flow / kMlPerL;
    } else if (flow < 0.0 && flow != -1.0) {
        tank.drain_rate = -flow / kMlPerL;
    }
}

/**
 * @brief Overwrites the tracked volume (WARNING: see note).
 *
 * @param side Fluid system side
 * @param volume New volume (L); clamped to [0, capacity]
 *
 * @note ONLY TO BE USED IF INACCURACIES ARE NOTICED IN REAL TIME!!!
 */
void WaterController::OverrideVolume(const Water::Side& side,
                                     const double& volume) {
    if (!std::isfinite(volume)) {
        logger_->Warn("Ignoring invalid CW volume override");
        return;
    }

    for (std::size_t i = 0; i < Water::kSideCount; ++i) {
        if (side == Water::Side::kAll || static_cast<std::size_t>(side) == i) {
            tanks_.at(i).volume = std::max(volume, 0.0);
            tanks_.at(i).unreported = true;
        }
    }

    logger_->Info("CW volume overridden to "
                  + QString::number(volume, 'f', 1).toStdString() + " L");
}
