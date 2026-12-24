/******************************************************************************
 * @file   top_view_widget.cpp
 * @brief  Top-down view of the robot model (URDF); implementation file.
 *
 * @author Christian Brice
 ******************************************************************************/

// Related Header
#include "top_view_widget.h"

// C++ Standard Library Headers
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <unordered_map>

// Other Library Headers
#include <ament_index_cpp/get_package_share_directory.hpp>  // ROS2 Core
#include <libqhullcpp/Qhull.h>                              // Qhull
#include <libqhullcpp/QhullError.h>                         // Qhull
#include <libqhullcpp/QhullVertex.h>                        // Qhull
#include <QFile>                                            // Qt::Core
#include <QJsonDocument>                                    // Qt::Core
#include <QJsonObject>                                      // Qt::Core
#include <QLineF>                                           // Qt::Core
#include <QPainter>                                         // Qt::Gui
#include <QTransform>                                       // Qt::Gui
#include <tf2/LinearMath/Transform.h>                       // ROS2 TF
#include <urdf/model.h>                                     // ROS2 URDF

// Project Headers
#include "colors.h"

/* --- TABLE OF CONTENTS ---
 * !Local Helpers
 * !Class Management
 * !Slots
 * !Class Helpers
 * !QWidget Overrides
 */

// Files

constexpr const char* kBoundsFile = "./bin/shared/top_view_bounds.json";

// Model

constexpr const char* kTipLink = "manip_out_link";
constexpr int kCylinderSegments = 16;  // arbitrary
constexpr std::size_t kStlHeaderSize = 84;
constexpr std::size_t kStlTriangleSize = 50;

// Appearance

constexpr int kUpdatePeriodMs = 50;  // 20 Hz (same as diagnostics graphs)

constexpr double kGridSpacing = 1.0;  // m
constexpr double kGridOpacity = 0.15;
constexpr double kBorderOpacity = 0.4;
constexpr double kEdgeOpacity = 0.5;  // link outlines
constexpr double kLineWidth = 1.0;    // px

constexpr double kTrailLength_s = 60.0;  // arbitrary
constexpr double kTrailWidth = 2.0;      // px

//------------------------------------------------------------------------------
// !Local Helpers
//------------------------------------------------------------------------------

namespace {

/**
 * @brief Converts a point in the root link frame to XY view (m).
 *
 * @note X = right, Y = back; forward is up on screen.
 */
QPointF ToView(const tf2::Vector3& point) {
    return {-point.y(), -point.x()};
}

/**
 * @brief Gets a link's latest pose in the root link frame.
 *
 * @param buffer Transforms received from `/tf` and `/tf_static`
 * @param root Root link name
 * @param link Target link name
 *
 * @note Throws `tf2::TransformException` if a link has no pose.
 */
tf2::Transform GetLinkPose(const tf2_ros::Buffer& buffer,
                           const std::string& root, const std::string& link) {
    const auto transform =
        buffer.lookupTransform(root, link, tf2::TimePointZero).transform;
    const auto& t = transform.translation;
    const auto& r = transform.rotation;

    return tf2::Transform(tf2::Quaternion(r.x, r.y, r.z, r.w),
                          tf2::Vector3(t.x, t.y, t.z));
}

/**
 * @brief Reads an STL file's vertices as flat XYZ coordinates, in file units.
 *
 * @param path Mesh file path (`package://` and `file://` URIs allowed)
 */
std::vector<double> ReadStlVertices(std::string path) {
    // Resolve URIs
    const std::string package_prefix = "package://";
    const std::string file_prefix = "file://";
    if (path.rfind(package_prefix, 0) == 0) {
        const std::string rest = path.substr(package_prefix.size());
        const std::size_t slash = rest.find('/');
        try {
            path = ament_index_cpp::get_package_share_directory(
                       rest.substr(0, slash))
                   + rest.substr(slash);
        } catch (const std::exception& /*e*/) {
            return {};  // silently fail if URDF references a non-existent package
        }
    } else if (path.rfind(file_prefix, 0) == 0) {
        path = path.substr(file_prefix.size());
    }

    // Load URDF mesh
    QFile file(QString::fromStdString(path));
    if (!file.open(QIODevice::ReadOnly)) {
        return {};
    }
    const QByteArray data = file.readAll();

    if (static_cast<std::size_t>(data.size()) < kStlHeaderSize) {
        return {};
    }
    std::uint32_t count = 0;
    std::memcpy(&count, data.constData() + kStlHeaderSize - sizeof(count),
                sizeof(count));
    if (static_cast<std::size_t>(data.size())
        != kStlHeaderSize + kStlTriangleSize * count) {
        return {};
    }

    // Read all vertices, skipping normals and duplicates
    std::vector<double> coords;
    coords.reserve(9 * static_cast<std::size_t>(count));
    for (std::size_t i = 0; i < count; ++i) {
        const char* triangle = data.constData() + kStlHeaderSize
                               + kStlTriangleSize * i;
        std::array<float, 9> vertices{};
        std::memcpy(vertices.data(), triangle + 12,  // skip normal
                    sizeof(vertices));
        coords.insert(coords.end(), vertices.begin(), vertices.end());
    }

    return coords;
}

/**
 * @brief Gets the 2D convex hull of a set of points, CCW (monotone chain).
 *
 * @note See
 * https://en.wikibooks.org/wiki/Algorithm_Implementation/Geometry/Convex_hull/Monotone_chain
 */
QPolygonF GetConvexHull(std::vector<QPointF> points) {
    // Sort points lexicographically (X, then Y)
    std::sort(points.begin(), points.end(),
              [](const QPointF& a, const QPointF& b) {
                  return (a.x() < b.x()) || (a.x() == b.x() && a.y() < b.y());
              });
    if (points.size() < 3) {
        return QPolygonF(points.begin(), points.end());
    }

    // Z of "(b - a) * (c - a)", where positive means CCW
    auto cross = [](const QPointF& a, const QPointF& b, const QPointF& c) {
        return (b.x() - a.x()) * (c.y() - a.y())
               - (b.y() - a.y()) * (c.x() - a.x());
    };

    // Build it CCW: lower half left -> right, then upper half right -> left
    std::vector<QPointF> hull(2 * points.size());
    std::size_t k = 0;
    for (const QPointF& point : points) {
        while (k >= 2 && cross(hull[k - 2], hull[k - 1], point) <= 0.0) {
            --k;
        }
        hull[k++] = point;
    }

    const std::size_t lower_size = k + 1;
    for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
        while (k >= lower_size && cross(hull[k - 2], hull[k - 1], *it) <= 0.0) {
            --k;
        }
        hull[k++] = *it;
    }

    hull.resize(k - 1);  // last point repeats the first

    return QPolygonF(hull.begin(), hull.end());
}

}  // namespace

//------------------------------------------------------------------------------
// !Class Management
//------------------------------------------------------------------------------

/**
 * @brief Standard constructor.
 *
 * @param parent Owning Qt widget
 */
TopViewWidget::TopViewWidget(QWidget* parent)
    : QWidget(parent), rclcpp::Node("top_view_node") {
    setMinimumSize(100, 70);

    // Set view area from runtime config
    QFile file(QString::fromLatin1(kBoundsFile));
    const QJsonObject bounds = file.open(QIODevice::ReadOnly)
                                   ? QJsonDocument::fromJson(file.readAll())
                                         .object()
                                   : QJsonObject();
    const double left = bounds.value("left_m").toDouble();
    const double forward = bounds.value("forward_m").toDouble();
    const double right = bounds.value("right_m").toDouble();
    const double back = bounds.value("back_m").toDouble();

    if (left + right <= 0.0 || forward + back <= 0.0) {
        status_ = QStringLiteral("No view bounds (%1)").arg(kBoundsFile);
        qWarning("TopViewWidget: no view bounds in %s", kBoundsFile);
        return;
    }

    bounds_ = QRectF(-left, -forward, left + right, forward + back);

    status_ = QStringLiteral("No robot model\n(/robot_description)");

    // ========== ROS2 ==========

    // Load robot model from robot_state_publisher (transient local)
    robot_desc_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/robot_description", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::String& msg) { LoadModel(msg); });

    // Spin up listener for link poses
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    update_timer_ = new QTimer(this);
    update_timer_->setInterval(kUpdatePeriodMs);
    connect(update_timer_, &QTimer::timeout,  // every update period,
            this, &TopViewWidget::Update);    // redraw at latest poses
    update_timer_->start();
}

//------------------------------------------------------------------------------
// !Slots
//------------------------------------------------------------------------------

/**
 * @brief Shows or hides the tip's path over the last `kTrailLength_s`.
 *
 * @param enabled Whether to record and draw the trail
 */
void TopViewWidget::ShowTipTrail(const bool& enabled) {
    tip_trail_en_ = enabled;
    trail_.clear();
    update();
}

//------------------------------------------------------------------------------
// !Class Helpers
//------------------------------------------------------------------------------

/**
 * @brief Reduces each URDF visual to its convex hull vertices for improved
 *        performance.
 *
 * @param msg URDF XML from robot_state_publisher
 */
void TopViewWidget::LoadModel(const std_msgs::msg::String& msg) {
    urdf::Model model;
    if (!model.initString(msg.data) || model.getRoot() == nullptr) {
        RCLCPP_WARN(get_logger(), "Invalid robot model");
        return;
    }

    std::vector<Outline> outlines;
    std::size_t skipped = 0;
    for (const auto& [name, link] : model.links_) {
        for (const auto& visual : link->visual_array) {
            // Get vertices in visual frame
            std::vector<double> coords;
            if (const auto mesh = std::dynamic_pointer_cast<urdf::Mesh>(
                    visual->geometry)) {
                // STL mesh
                coords = ReadStlVertices(mesh->filename);
                for (std::size_t i = 0; i < coords.size(); i += 3) {
                    coords[i] *= mesh->scale.x;
                    coords[i + 1] *= mesh->scale.y;
                    coords[i + 2] *= mesh->scale.z;
                }
            } else if (const auto cylinder =
                           std::dynamic_pointer_cast<urdf::Cylinder>(
                               visual->geometry)) {
                // Closed cylinder
                for (int i = 0; i < kCylinderSegments; ++i) {
                    const double angle = 2.0 * M_PI * i / kCylinderSegments;
                    for (const double z :
                         {-cylinder->length / 2.0, cylinder->length / 2.0}) {
                        coords.insert(coords.end(),
                                      {cylinder->radius * std::cos(angle),
                                       cylinder->radius * std::sin(angle), z});
                    }
                }
            }
            if (coords.empty()) {
                ++skipped;
                continue;
            }

            // Transform vertices to link frame
            const auto& pos = visual->origin.position;
            const auto& rot = visual->origin.rotation;
            const tf2::Transform to_link(tf2::Quaternion(rot.x, rot.y, rot.z,
                                                         rot.w),
                                         tf2::Vector3(pos.x, pos.y, pos.z));

            Outline outline{name, {}, QColor(Qt::gray)};
            try {
                // Use Qt's Qhull to compute convex hull of the vertices in 3D
                const orgQhull::Qhull qhull("", 3,
                                            static_cast<int>(coords.size() / 3),
                                            coords.data(), "QJ");
                for (const orgQhull::QhullVertex& vertex : qhull.vertexList()) {
                    const double* c = vertex.point().coordinates();
                    outline.points.push_back(to_link
                                             * tf2::Vector3(c[0], c[1], c[2]));
                }
            } catch (const orgQhull::QhullError& /*e*/) {
                ++skipped;
                continue;
            }

            // Get color from material, if any
            if (visual->material != nullptr) {
                const auto& color = visual->material->color;
                outline.color = QColor::fromRgbF(color.r, color.g, color.b,
                                                 color.a);
            }

            outlines.push_back(std::move(outline));
        }
    }

    // Store model data
    root_link_ = model.getRoot()->name;
    outlines_ = std::move(outlines);

    if (skipped > 0) {
        RCLCPP_WARN(get_logger(), "Skipped unreadable visuals (%zu)", skipped);
    }
    RCLCPP_INFO(get_logger(), "Loaded robot model (%zu visuals)",
                outlines_.size());
}

/**
 * @brief Redraws every visual's outline at the latest link poses and records
 *        the tip position.
 */
void TopViewWidget::Update() {
    rclcpp::spin_some(this->get_node_base_interface());  // model updates
    if (outlines_.empty()) {
        return;
    }

    try {
        // Sort each polygon by mean height (Qt doesn't support Z-buffering, so
        // polygons must be drawn from bottom to top)
        std::vector<std::pair<double, std::pair<QPolygonF, QColor>>> layers;
        std::unordered_map<std::string, tf2::Transform> link_poses;
        for (const Outline& outline : outlines_) {
            auto it = link_poses.find(outline.link);
            if (it == link_poses.end()) {
                it = link_poses
                         .emplace(outline.link,
                                  GetLinkPose(*tf_buffer_, root_link_,
                                              outline.link))
                         .first;
            }

            // Transform outline vertices to root link frame
            std::vector<QPointF> points;
            double height = 0.0;
            for (const tf2::Vector3& point : outline.points) {
                const tf2::Vector3 placed = it->second * point;
                points.push_back(ToView(placed));
                height += placed.z();
            }

            // Sort by mean height
            height /= static_cast<double>(outline.points.size());
            layers.push_back({
                height,
                {GetConvexHull(points), outline.color}
            });
        }
        std::sort(layers.begin(), layers.end(),
                  [](const auto& a, const auto& b) {
                      return a.first < b.first;
                  });

        // Save sorted polygons
        polygons_.clear();
        for (auto& layer : layers) {
            polygons_.push_back(std::move(layer.second));
        }

        // Disappearing tip trail
        if (tip_trail_en_) {
            const double now = this->now().seconds();
            const tf2::Transform tip = GetLinkPose(*tf_buffer_, root_link_,
                                                   kTipLink);
            trail_.emplace_back(now, ToView(tip.getOrigin()));

            while (now - trail_.front().first > kTrailLength_s) {
                trail_.pop_front();
            }
        }

        status_.clear();
    } catch (const tf2::TransformException& /*e*/) {
        polygons_.clear();
        status_ = QStringLiteral("No link poses (/tf)");
    }

    update();
}

//------------------------------------------------------------------------------
// !QWidget Overrides
//------------------------------------------------------------------------------

/**
 * @brief Overrides `paintEvent()` to draw the grid, robot, tip trail, and any
 *        status text; scaled to the view area.
 */
void TopViewWidget::paintEvent(QPaintEvent* /*event*/) {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    const QColor text_color = palette().color(QPalette::WindowText);
    auto faded = [&text_color](const double& opacity) {
        QColor color = text_color;
        color.setAlphaF(opacity);
        return color;
    };

    if (!bounds_.isValid()) {
        painter.drawText(rect(), Qt::AlignCenter | Qt::TextWordWrap, status_);
        return;
    }

    // Fit view area to widget
    const double px_per_m = std::min(width() / bounds_.width(),
                                     height() / bounds_.height());
    QTransform view_to_px;

    view_to_px.translate((width() - bounds_.width() * px_per_m) / 2.0,
                         (height() - bounds_.height() * px_per_m) / 2.0);
    view_to_px.scale(px_per_m, px_per_m);
    view_to_px.translate(-bounds_.left(),
                         -bounds_.top());  // origin at top-left

    // Grid, on whole meters from the root link
    painter.setPen(QPen(faded(kGridOpacity), kLineWidth));
    for (double x = std::ceil(bounds_.left() / kGridSpacing) * kGridSpacing;
         x <= bounds_.right(); x += kGridSpacing) {
        painter.drawLine(
            view_to_px.map(QLineF(x, bounds_.top(), x, bounds_.bottom())));
    }
    for (double y = std::ceil(bounds_.top() / kGridSpacing) * kGridSpacing;
         y <= bounds_.bottom(); y += kGridSpacing) {
        painter.drawLine(
            view_to_px.map(QLineF(bounds_.left(), y, bounds_.right(), y)));
    }

    painter.setPen(QPen(faded(kBorderOpacity), kLineWidth));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(view_to_px.mapRect(bounds_));

    // Robot model
    painter.setPen(QPen(faded(kEdgeOpacity), kLineWidth));
    for (const auto& [polygon, color] : polygons_) {
        painter.setBrush(color);
        painter.drawPolygon(view_to_px.map(polygon));
    }

    // Tip trail
    if (tip_trail_en_ && trail_.size() > 1) {
        QPolygonF path;
        for (const auto& sample : trail_) {
            path << sample.second;
        }
        painter.setPen(QPen(Color::ToQColor(Color::kOrange), kTrailWidth));
        painter.setBrush(Qt::NoBrush);
        painter.drawPolyline(view_to_px.map(path));
    }

    // Status text
    if (!status_.isEmpty()) {
        painter.setPen(text_color);
        painter.drawText(rect(), Qt::AlignCenter | Qt::TextWordWrap, status_);
    }
}
