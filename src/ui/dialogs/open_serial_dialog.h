/******************************************************************************
 * @file   open_serial_dialog.h
 * @brief  Serial (USB) selection dialog box; header file.
 *
 * @author Christian Brice
 ******************************************************************************/

#pragma once

// C++ Standard Library Headers
//   (none)

// Other Library Headers
#include <QDialog>          // Qt::Widgets
#include <QSerialPortInfo>  // Qt::SerialPort

// Project Headers
//   (none)

namespace Ui {  // NOLINT: Qt-generated
class OpenSerialDialog;
}  // namespace Ui

/**
 * @brief A dialog for retrieving the information required for the QtSerialPort
 *        library call `setPortName()` (necessary for `QtSerialPort::open()`).
 */
class OpenSerialDialog : public QDialog {
    // NOLINTBEGIN: required by Qt
    Q_OBJECT
    // NOLINTEND

  public:
    explicit OpenSerialDialog(QWidget* parent = nullptr,
                              const QString& device_to_prompt = "Serial",
                              QString wanted_device_desc = "");
    ~OpenSerialDialog() override;

    QString GetSelectedPortName();  // has to be public so MainWindow can access it

    // --- Device Discovery ---

    static QString FindPortForDevice(const QString& expected_id,
                                     const QString& dialog_label,
                                     QWidget* parent);

    // NOLINTBEGIN: Qt-generated
  private slots:
    // --- Dialog Window ---

    void on_cb_ports_currentIndexChanged(int sel);

  private:
    // NOLINTEND
    // --- Helper Functions ---

    void PopulatePorts();
    void AutoSelectWantedDevice();

    // --- Data Members ---

    Ui::OpenSerialDialog* ui_{nullptr};
    QString wanted_device_desc_;

    QList<QSerialPortInfo> valid_ports_;
};
