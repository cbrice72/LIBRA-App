/******************************************************************************
 * @file   camera_panel.h
 * @brief  Main app window camera panel; header file.
 *
 * @author Christian Brice
 ******************************************************************************/

#pragma once

// C++ Standard Library Headers
#include <memory>
#include <unordered_map>

// Other Library Headers
#include <QString>  // Qt::Core
#include <QWidget>  // Qt::Widgets

// Project Headers
#include "camera_manager.h"
#include "logger.h"

namespace Ui {  // NOLINT: Qt-generated
class CameraPanel;
}  // namespace Ui

/**
 * @brief Camera selection, live feed, and capture controls.
 */
class CameraPanel : public QWidget {
    // NOLINTBEGIN: required by Qt
    Q_OBJECT
    // NOLINTEND

  public:
    explicit CameraPanel(QWidget* parent = nullptr);
    ~CameraPanel() override;

    // Delete copy constructor
    CameraPanel(const CameraPanel&) = delete;
    CameraPanel& operator=(const CameraPanel&) = delete;

    void SelectFirst();

  public slots:
    void SetDebugMode(const bool& enabled);

    void RefreshList();

  signals:
    void ReportInfo(const QString& text);

    // NOLINTBEGIN: Qt-generated
  private slots:
    void on_cb_camera_name_currentTextChanged(const QString& sel);
    void on_pb_camera_capture_clicked();
    void on_pb_camera_record_clicked();
    void on_pb_camera_flip_h_clicked();
    void on_pb_camera_flip_v_clicked();

  private:
    // NOLINTEND

    // --- Data Members ---

    Ui::CameraPanel* ui_{nullptr};

    std::unique_ptr<Logger> logger_;
    bool debug_mode_{true};

    std::unique_ptr<CameraManager> camera_manager_;  // media device control
    std::unordered_map<QString, QString> available_cameras_;  // name, path
};
