#include "amr_fms_qt/map_canvas.hpp"

#include <cmath>
#include <filesystem>

#include <yaml-cpp/yaml.h>

#include <QBrush>
#include <QFont>
#include <QGraphicsEllipseItem>
#include <QGraphicsLineItem>
#include <QGraphicsRectItem>
#include <QGraphicsSimpleTextItem>
#include <QImage>
#include <QPainter>
#include <QPainterPath>
#include <QPen>

namespace fs = std::filesystem;

namespace amr_fms_qt
{

namespace
{

QColor modeColor(uint8_t mode, bool connected, bool estop)
{
  if (!connected) {
    return QColor(120, 130, 145);
  }
  if (estop || mode == 9) {
    return QColor(239, 68, 68);
  }
  switch (mode) {
    case 0: return QColor(16, 185, 129);   // IDLE emerald
    case 1:
    case 2:
    case 3:
    case 4: return QColor(56, 189, 248);   // Active delivery sky
    case 5:
    case 6: return QColor(245, 158, 11);   // Elevator amber
    case 7: return QColor(167, 139, 250);  // Charging purple
    case 8: return QColor(251, 191, 36);   // Paused yellow
    default: return QColor(148, 163, 184);
  }
}

QColor stationColor(const QString & kind)
{
  if (kind == "pharmacy") {return QColor(16, 185, 129);}
  if (kind == "icu") {return QColor(244, 63, 94);}
  if (kind == "lab") {return QColor(168, 85, 247);}
  if (kind == "charger") {return QColor(250, 204, 21);}
  if (kind == "lift") {return QColor(245, 158, 11);}
  if (kind == "nurse") {return QColor(56, 189, 248);}
  return QColor(45, 212, 191);
}

}  // namespace

MapCanvas::MapCanvas(QWidget * parent)
: QGraphicsView(parent),
  scene_(new QGraphicsScene(this))
{
  setScene(scene_);
  setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform);
  setDragMode(QGraphicsView::ScrollHandDrag);
  setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
  setBackgroundBrush(QColor(15, 20, 27));
  setFrameShape(QFrame::NoFrame);
}

void MapCanvas::loadFloorMap(int floor, const QString & yaml_path)
{
  if (!fs::exists(yaml_path.toStdString())) {
    return;
  }
  YAML::Node meta = YAML::LoadFile(yaml_path.toStdString());
  const fs::path base_dir = fs::path(yaml_path.toStdString()).parent_path();
  const fs::path img_path = base_dir / meta["image"].as<std::string>();

  QImage img(QString::fromStdString(img_path.string()));
  if (img.isNull()) {
    return;
  }

  // Tint occupancy grid softly for crisp dark-mode contrast
  QImage rgb = img.convertToFormat(QImage::Format_RGB32);
  for (int y = 0; y < rgb.height(); ++y) {
    QRgb * line = reinterpret_cast<QRgb *>(rgb.scanLine(y));
    for (int x = 0; x < rgb.width(); ++x) {
      const int v = qGray(line[x]);
      if (v < 80) {
        line[x] = qRgb(95, 116, 140);     // Walls (cool slate)
      } else if (v > 235) {
        line[x] = qRgb(30, 39, 50);       // Free navigable space
      } else {
        line[x] = qRgb(19, 24, 32);       // Unknown space
      }
    }
  }

  FloorMapData fm;
  fm.floor = floor;
  fm.pixmap = QPixmap::fromImage(rgb);
  fm.width = rgb.width();
  fm.height = rgb.height();
  fm.resolution = meta["resolution"].as<double>();
  fm.origin_x = meta["origin"][0].as<double>();
  fm.origin_y = meta["origin"][1].as<double>();
  maps_[floor] = fm;

  if (floor == active_floor_) {
    setActiveFloor(floor);
  }
}

void MapCanvas::setTopology(const std::vector<StationInfo> & stations, const LiftInfo & lift)
{
  stations_ = stations;
  lift_ = lift;
  redrawOverlay();
}

void MapCanvas::setActiveFloor(int floor)
{
  active_floor_ = floor;
  auto it = maps_.find(floor);
  if (it != maps_.end()) {
    if (!map_item_) {
      map_item_ = scene_->addPixmap(it->second.pixmap);
      map_item_->setZValue(0);
    } else {
      map_item_->setPixmap(it->second.pixmap);
    }
    scene_->setSceneRect(it->second.pixmap.rect());
  }
  redrawOverlay();
}

void MapCanvas::fitMapToView()
{
  if (map_item_) {
    fitInView(scene_->sceneRect().adjusted(40, 40, -40, -40), Qt::KeepAspectRatio);
  }
}

void MapCanvas::setPickMode(MapPickMode mode)
{
  pick_mode_ = mode;
  if (mode == MapPickMode::None) {
    setDragMode(QGraphicsView::ScrollHandDrag);
    viewport()->setCursor(Qt::ArrowCursor);
  } else {
    setDragMode(QGraphicsView::NoDrag);
    viewport()->setCursor(Qt::CrossCursor);
  }
}

void MapCanvas::setPickedMarkers(
  bool has_pickup, int p_floor, double px, double py,
  bool has_dropoff, int d_floor, double dx, double dy)
{
  has_pickup_ = has_pickup;
  pickup_floor_ = p_floor;
  pickup_x_ = px;
  pickup_y_ = py;
  has_dropoff_ = has_dropoff;
  dropoff_floor_ = d_floor;
  dropoff_x_ = dx;
  dropoff_y_ = dy;
  redrawOverlay();
}

void MapCanvas::updateSnapshot(const FleetViewSnapshot & snapshot)
{
  last_snapshot_ = snapshot;
  redrawOverlay();
}

void MapCanvas::updateRobotPath(const QString & robot_id, const PathPoints & pts)
{
  robot_paths_[robot_id] = pts;
  redrawOverlay();
}

QPointF MapCanvas::worldToScene(const FloorMapData & fm, double wx, double wy) const
{
  const double px = (wx - fm.origin_x) / fm.resolution;
  const double py = static_cast<double>(fm.height - 1) - (wy - fm.origin_y) / fm.resolution;
  return QPointF(px, py);
}

QPointF MapCanvas::sceneToWorld(const FloorMapData & fm, const QPointF & pt) const
{
  const double wx = fm.origin_x + pt.x() * fm.resolution;
  const double wy = fm.origin_y + (static_cast<double>(fm.height - 1) - pt.y()) * fm.resolution;
  return QPointF(wx, wy);
}

void MapCanvas::wheelEvent(QWheelEvent * event)
{
  const double factor = event->angleDelta().y() > 0 ? 1.15 : 1.0 / 1.15;
  scale(factor, factor);
}

void MapCanvas::mousePressEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton && pick_mode_ != MapPickMode::None) {
    auto it = maps_.find(active_floor_);
    if (it != maps_.end()) {
      const QPointF spt = mapToScene(event->pos());
      const QPointF wpt = sceneToWorld(it->second, spt);
      emit mapPointPicked(active_floor_, wpt.x(), wpt.y());
      return;
    }
  }
  QGraphicsView::mousePressEvent(event);
}

void MapCanvas::redrawOverlay()
{
  for (QGraphicsItem * item : overlay_items_) {
    scene_->removeItem(item);
    delete item;
  }
  overlay_items_.clear();

  auto mit = maps_.find(active_floor_);
  if (mit == maps_.end()) {
    return;
  }
  const FloorMapData & fm = mit->second;

  auto addItemTracked = [this](QGraphicsItem * item, double z) {
    item->setZValue(z);
    scene_->addItem(item);
    overlay_items_.append(item);
  };

  QFont label_font("DejaVu Sans", 8, QFont::Bold);

  // 1. Lift1 cabin status box
  {
    const QPointF c = worldToScene(fm, lift_.cabin_x, lift_.cabin_y);
    const double hw = 1.25 / fm.resolution;
    const double hh = 1.15 / fm.resolution;
    const bool locked = !last_snapshot_.lift_holder.isEmpty();
    const bool lift_here = (last_snapshot_.lift_floor == active_floor_);
    QColor border = locked ? QColor(249, 115, 22) : (lift_here ? QColor(34, 197, 94) : QColor(148, 163, 184));
    QColor fill = border;
    fill.setAlpha(locked ? 60 : 30);

    auto * rect = new QGraphicsRectItem(c.x() - hw, c.y() - hh, 2 * hw, 2 * hh);
    rect->setPen(QPen(border, 2.0, Qt::DashLine));
    rect->setBrush(fill);
    addItemTracked(rect, 2);

    QString tag = locked ?
      QString("%1 [%2]").arg(lift_.name, last_snapshot_.lift_holder) :
      QString("%1 (L%2 %3)").arg(lift_.name).arg(last_snapshot_.lift_floor).arg(last_snapshot_.lift_door);
    auto * txt = new QGraphicsSimpleTextItem(tag);
    txt->setFont(label_font);
    txt->setBrush(border.lighter(120));
    txt->setPos(c.x() - hw, c.y() - hh - 16);
    addItemTracked(txt, 5);
  }

  // 2. Hospital stations on active floor
  for (const auto & st : stations_) {
    if (st.floor != active_floor_) {
      continue;
    }
    const QPointF p = worldToScene(fm, st.x, st.y);
    const QColor col = stationColor(st.kind);
    auto * dot = new QGraphicsEllipseItem(p.x() - 6, p.y() - 6, 12, 12);
    dot->setPen(QPen(QColor(15, 20, 27), 1.5));
    dot->setBrush(col);
    addItemTracked(dot, 3);

    auto * txt = new QGraphicsSimpleTextItem(st.label);
    txt->setFont(QFont("DejaVu Sans", 7, QFont::DemiBold));
    txt->setBrush(QColor(226, 232, 240));
    txt->setPos(p.x() + 9, p.y() - 7);
    addItemTracked(txt, 4);
  }

  // 3. Active order pickup->dropoff dashed lines on this floor
  for (const auto & ord : last_snapshot_.orders) {
    if (ord.status == 4 || ord.status == 5 || ord.status == 6) {
      continue;
    }
    if (ord.pickup_floor == active_floor_ && ord.dropoff_floor == active_floor_) {
      const QPointF p0 = worldToScene(fm, ord.pickup_x, ord.pickup_y);
      const QPointF p1 = worldToScene(fm, ord.dropoff_x, ord.dropoff_y);
      auto * line = new QGraphicsLineItem(QLineF(p0, p1));
      QColor col = ord.priority >= 10 ? QColor(244, 63, 94, 200) : QColor(56, 189, 248, 170);
      line->setPen(QPen(col, 2.0, Qt::DotLine));
      addItemTracked(line, 2.5);
    }
  }

  // 4. Nav2 active planned paths
  for (const auto & r : last_snapshot_.robots) {
    if (r.floor != active_floor_) {
      continue;
    }
    auto pit = robot_paths_.find(r.id);
    if (pit == robot_paths_.end() || pit->second.size() < 2) {
      continue;
    }
    QPainterPath path;
    bool first = true;
    for (const auto & wp : pit->second) {
      const QPointF sp = worldToScene(fm, wp.x(), wp.y());
      if (first) {
        path.moveTo(sp);
        first = false;
      } else {
        path.lineTo(sp);
      }
    }
    auto * item = new QGraphicsPathItem(path);
    item->setPen(QPen(QColor(56, 189, 248, 190), 2.2));
    addItemTracked(item, 4.5);
  }

  // 5. Custom picked Pickup / Dropoff crosshairs
  auto drawMarker = [&](double wx, double wy, const QColor & col, const QString & lbl) {
    const QPointF p = worldToScene(fm, wx, wy);
    auto * ring = new QGraphicsEllipseItem(p.x() - 10, p.y() - 10, 20, 20);
    ring->setPen(QPen(col, 2.5));
    ring->setBrush(Qt::NoBrush);
    addItemTracked(ring, 7);
    auto * lx = new QGraphicsLineItem(p.x() - 14, p.y(), p.x() + 14, p.y());
    lx->setPen(QPen(col, 2.0));
    addItemTracked(lx, 7);
    auto * ly = new QGraphicsLineItem(p.x(), p.y() - 14, p.x(), p.y() + 14);
    ly->setPen(QPen(col, 2.0));
    addItemTracked(ly, 7);
    auto * txt = new QGraphicsSimpleTextItem(lbl);
    txt->setFont(label_font);
    txt->setBrush(col);
    txt->setPos(p.x() + 12, p.y() + 6);
    addItemTracked(txt, 7);
  };
  if (has_pickup_ && pickup_floor_ == active_floor_) {
    drawMarker(pickup_x_, pickup_y_, QColor(52, 211, 153), "PICKUP");
  }
  if (has_dropoff_ && dropoff_floor_ == active_floor_) {
    drawMarker(dropoff_x_, dropoff_y_, QColor(232, 121, 249), "DROPOFF");
  }

  // 6. Live robot footprints & headings
  for (const auto & r : last_snapshot_.robots) {
    if (r.floor != active_floor_) {
      continue;
    }
    const QPointF p = worldToScene(fm, r.x, r.y);
    const QColor col = modeColor(r.mode, r.connected, r.estop_active);
    const double len_px = 0.72 / fm.resolution;
    const double wid_px = 0.54 / fm.resolution;

    QColor halo_col = col;
    halo_col.setAlpha(65);
    auto * halo = new QGraphicsEllipseItem(p.x() - 20, p.y() - 20, 40, 40);
    halo->setPen(QPen(col, 1.5));
    halo->setBrush(halo_col);
    addItemTracked(halo, 6);

    auto * body = new QGraphicsRectItem(-len_px * 0.5, -wid_px * 0.5, len_px, wid_px);
    body->setPen(QPen(QColor(255, 255, 255), 1.5));
    body->setBrush(col);
    body->setPos(p);
    body->setRotation(-r.yaw * 180.0 / M_PI);
    addItemTracked(body, 6.5);

    const double hx = p.x() + (len_px * 0.85) * std::cos(r.yaw);
    const double hy = p.y() - (len_px * 0.85) * std::sin(r.yaw);
    auto * arrow = new QGraphicsLineItem(QLineF(p, QPointF(hx, hy)));
    arrow->setPen(QPen(QColor(255, 255, 255), 2.5));
    addItemTracked(arrow, 6.8);

    auto * txt = new QGraphicsSimpleTextItem(
      QString("%1 (%2%)").arg(r.id).arg(static_cast<int>(std::round(r.battery_pct))));
    txt->setFont(label_font);
    txt->setBrush(QColor(248, 250, 252));
    txt->setPos(p.x() - 26, p.y() - 34);
    addItemTracked(txt, 7.5);
  }
}

}  // namespace amr_fms_qt
