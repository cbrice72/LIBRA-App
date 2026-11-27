/******************************************************************************
 * @file   generic_serial_device.cpp
 * @brief  Abstract control class for Arduino serial devices; implementation
 *         file.
 *
 * @author Christian Brice
 ******************************************************************************/

// Related Header
#include "generic_serial_device.h"

// C++ Standard Library Headers
#include <utility>

// Other Library Headers
#include <QSerialPortInfo>  // Qt::SerialPort
#include <QThread>          // Qt::Core

// Project Headers
#include "qt_logger.h"

/* --- TABLE OF CONTENTS ---
 * !Class Management
 * !Device Discovery
 * !Device Commands (slots)
 * !Timer Management
 */

// Thread Timer Intervals

constexpr int kUpdateIntervalMs = 250;      // ms (4 Hz)
constexpr int kReconnectIntervalMs = 3000;  // ms (0.33 Hz)

//------------------------------------------------------------------------------
// !Class Management
//------------------------------------------------------------------------------

/**
 * @brief Standard constructor.
 *
 * @param parent Owning Qt widget
 * @param debug_mode Whether to output verbose debug text
 * @param device_name Logging identifier for this device
 */
GenericSerialDevice::GenericSerialDevice(QObject* parent,
                                         const bool& debug_mode,
                                         std::string device_name)
    : QObject(parent),
      debug_mode_(debug_mode),
      device_name_(std::move(device_name)),
      serial_port_(new QSerialPort(this)),
      update_timer_(new QTimer(this)),
      reconnect_timer_(new QTimer(this)) {
    // Initialize the logger
    logger_ = std::make_unique<QtLogger>(device_name_ + "Controller",
                                         debug_mode_);
    logger_->Debug("Initializing " + device_name_ + "Controller");

    // Configure timers
    update_timer_->setInterval(kUpdateIntervalMs);
    reconnect_timer_->setInterval(kReconnectIntervalMs);

    // Connect timer signals (internal)
    connect(update_timer_, &QTimer::timeout,  // send/receive data
            this, &GenericSerialDevice::Update);
    connect(reconnect_timer_, &QTimer::timeout,  // retry dropped connection
            this, &GenericSerialDevice::TryReconnect);
}

/**
 * @brief Standard destructor.
 */
GenericSerialDevice::~GenericSerialDevice() {
    // Stop all timers
    update_timer_->stop();
    reconnect_timer_->stop();

    // Close the serial port connection
    if (serial_port_->isOpen()) {
        serial_port_->close();
    }

    logger_->Debug("Cleaned up " + device_name_ + "Controller");
}

//------------------------------------------------------------------------------
// !Device Discovery
//------------------------------------------------------------------------------

/**
 * @brief Queries a serial device for its ID by sending a single "?" character.
 *
 * @param port_info Serial port to query
 * @param baud_rate Baud rate to use
 */
QString GenericSerialDevice::QueryDeviceId(const QSerialPortInfo& port_info,
                                           const qint32& baud_rate) {
    constexpr int kMaxRetries = 3;
    constexpr int kRetryDelayMs = 100;

    constexpr int kWriteTimeoutMs = 1000;
    constexpr int kReadTimeoutMs = 500;
    constexpr int kMaxLinesToRead = 3;  // prevent infinite loop on telemetry

    // Open a connection
    QSerialPort port;
    port.setPort(port_info);
    port.setBaudRate(baud_rate);
    port.setDataBits(QSerialPort::Data8);
    port.setParity(QSerialPort::NoParity);
    port.setStopBits(QSerialPort::OneStop);
    port.setFlowControl(QSerialPort::NoFlowControl);

    if (!port.open(QIODevice::ReadWrite)) {
        return {};  // failed to open port
    }

    for (int i = 0; i < kMaxRetries; ++i) {
        // Attempt to query the device ID
        port.write("?");
        if (!port.waitForBytesWritten(kWriteTimeoutMs)) {
            // Failed to write to port, try again after a short delay
            QThread::msleep(kRetryDelayMs);
            continue;
        }

        // Read the response
        int lines_read = 0;
        while (port.waitForReadyRead(kReadTimeoutMs)
               && lines_read < kMaxLinesToRead) {
            while (port.canReadLine()) {
                QByteArray line = port.readLine().trimmed();
                if (line.startsWith('?')) {
                    port.close();
                    return QString(line.mid(1)).trimmed();  // strip leading '?'
                }
                lines_read++;
            }
        }
    }

    port.close();
    return {};
}

//------------------------------------------------------------------------------
// !Device Commands (slots)
//------------------------------------------------------------------------------

/**
 * @brief Attempts to establish a connection to a serial device.
 *
 * @param port_name Serial device address to connect to
 */
void GenericSerialDevice::Connect(const QString& port_name) {
    // If there is already an active connection, gracefully terminate it
    Disconnect();

    // Set port options
    serial_port_->setPortName(port_name);
    serial_port_->setBaudRate(QSerialPort::Baud115200);
    serial_port_->setDataBits(QSerialPort::Data8);
    serial_port_->setParity(QSerialPort::NoParity);
    serial_port_->setStopBits(QSerialPort::OneStop);
    serial_port_->setFlowControl(QSerialPort::NoFlowControl);

    // Only continue if "open" was successful
    if (!serial_port_->open(QIODevice::ReadWrite)) {
        emit ErrorThrown(QString::fromStdString(device_name_)
                         + " - Failed to open port " + port_name + "!\n"
                         + serial_port_->errorString());
        return;
    }

    logger_->Info("Connected to device at " + port_name.toStdString());
    emit Connected(true);

    // Connection successful, resume operations
    reconnect_timer_->stop();
    update_timer_->start();
}

/**
 * @brief Terminates the active connection.
 */
void GenericSerialDevice::Disconnect() {
    // This function is only called intentionally, so don't attempt to reconnect
    reconnect_timer_->stop();
    update_timer_->stop();

    if (serial_port_->isOpen()) {
        serial_port_->close();

        logger_->Info("Disconnected from device");
        ReportDisconnected();
    }
}

/**
 * @brief Whether the serial port is open.
 */
bool GenericSerialDevice::IsOpen() const {
    return serial_port_->isOpen();
}

/**
 * @brief Gets the serial port's device name.
 */
QString GenericSerialDevice::GetPortName() const {
    return serial_port_->portName();
}

/**
 * @brief Tells listeners the device disconnected.
 */
void GenericSerialDevice::ReportDisconnected() {
    emit Connected(false);
    // Related updates
    emit ReportPower(0.0);
}

//------------------------------------------------------------------------------
// !Timer Management
//------------------------------------------------------------------------------

/**
 * @brief Executes device-specific update logic wrapped in reconnection handling.
 */
void GenericSerialDevice::Update() {
    if (!IsOpen()) {
        return;
    }

    try {
        OnUpdate();
    } catch (const std::exception& e) {
        emit ErrorThrown(QString::fromStdString(device_name_)
                         + " - Communication error: " + QString(e.what()));

        // Close the problematic connection
        update_timer_->stop();
        serial_port_->close();
        ReportDisconnected();

        // Periodically try to reconnect
        reconnect_timer_->start();
        logger_->Debug("Started reconnection timer");
    }
}

/**
 * @brief Attempts to reconnect to the device after a dropped connection.
 */
void GenericSerialDevice::TryReconnect() {
    logger_->Debug("Attempting automatic reconnection...");
    Connect(serial_port_->portName());
}
