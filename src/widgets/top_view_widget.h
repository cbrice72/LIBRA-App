/******************************************************************************
 * @file   top_view_widget.h
 * @brief  Top-down view of the robot model (URDF); header file.
 *
 * @author Christian Brice
 ******************************************************************************/

#pragma once

// C++ Standard Library Headers
#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// Other Library Headers
#include <QColor>                        // Qt::Gui
#include <QPointF>                       // Qt::Core
#include <QPolygonF>                     // Qt::Gui
#include <QRectF>                        // Qt::Core
#include <QString>                       // Qt::Core
#include <QTimer>                        // Qt::Core
#include <QWidget>                       // Qt::Widgets
#include <rclcpp/rclcpp.hpp>             // ROS2 Core
#include <std_msgs/msg/string.hpp>       // ROS2 Messages
#include <tf2/LinearMath/Vector3.h>      // ROS2 TF
#include <tf2_ros/buffer.h>              // ROS2 TF
#include <tf2_ros/transform_listener.h>  // ROS2 TF

// Project Headers
//   (none)

/**
 * @brief Draws the robot from above, bounded to the robot's workspace.
 *
 * @note Model from `/robot_description` and link poses from `/tf`, both
 *       published by robot_state_publisher (libra_essentials). Each link's
 *       model is drawn as the outline of its convex hull.
 */
class TopViewWidget : public QWidget,
                      public rclcpp::Node {
    // NOLINTBEGIN: required by Qt
    Q_OBJECT
    // NOLINTEND

  public:
    explicit TopViewWidget(QWidget* parent = nullptr);
    ~TopViewWidget() override = default;

    // Delete copy constructor
    TopViewWidget(const TopViewWidget&) = delete;
    TopViewWidget& operator=(const TopViewWidget&) = delete;

  public slots:
    void ShowTipTrail(const bool& enabled);

  protected:
    // --- QWidget Overrides ---

    void paintEvent(QPaintEvent* event) override;

  private:
    /**
     * @brief A URDF model as its convex hull vertices.
     */
    struct Outline {
        std::string link;
        std::vector<tf2::Vector3> points;  // hull vertices (m)
        QColor color;
    };

    // --- Helper Functions ---

    void LoadModel(const std_msgs::msg::String& msg);
    void Update();

    // --- Data Members ---

    QRectF bounds_;   // view area (m)
    QString status_;  // shown as overlay; empty = OK

    bool tip_trail_en_{false};
    std::deque<std::pair<double, QPointF>> trail_;  // time (s) and point (m)

    QTimer* update_timer_{nullptr};

    std::string root_link_;
    std::vector<Outline> outlines_;

    // Latest drawing, in view x-y (m), sorted bottom to top
    std::vector<std::pair<QPolygonF, QColor>> polygons_;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_desc_sub_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};
