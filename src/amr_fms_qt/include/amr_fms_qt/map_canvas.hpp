#ifndef AMR_FMS_QT__MAP_CANVAS_HPP_
#define AMR_FMS_QT__MAP_CANVAS_HPP_

#include <map>
#include <vector>

#include <QGraphicsPathItem>
#include <QGraphicsPixmapItem>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QMouseEvent>
#include <QPixmap>
#include <QWheelEvent>

#include "amr_fms_qt/fms_types.hpp"

namespace amr_fms_qt
{

enum class MapPickMode
{
  None,
  PickPickup,
  PickDropoff
};

struct FloorMapData
{
  int floor{1};
  QPixmap pixmap;
  int width{0};
  int height{0};
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
};

class MapCanvas : public QGraphicsView
{
  Q_OBJECT

public:
  explicit MapCanvas(QWidget * parent = nullptr);

  void loadFloorMap(int floor, const QString & yaml_path);
  void setTopology(const std::vector<StationInfo> & stations, const LiftInfo & lift);
  void setActiveFloor(int floor);
  void setPickMode(MapPickMode mode);
  void setPickedMarkers(
    bool has_pickup, int p_floor, double px, double py,
    bool has_dropoff, int d_floor, double dx, double dy);
  void updateSnapshot(const FleetViewSnapshot & snapshot);
  void updateRobotPath(const QString & robot_id, const PathPoints & pts);
  void fitMapToView();

signals:
  void mapPointPicked(int floor, double wx, double wy);

protected:
  void wheelEvent(QWheelEvent * event) override;
  void mousePressEvent(QMouseEvent * event) override;

private:
  QPointF worldToScene(const FloorMapData & fm, double wx, double wy) const;
  QPointF sceneToWorld(const FloorMapData & fm, const QPointF & pt) const;
  void redrawOverlay();

  QGraphicsScene * scene_{nullptr};
  QGraphicsPixmapItem * map_item_{nullptr};
  QList<QGraphicsItem *> overlay_items_;

  std::map<int, FloorMapData> maps_;
  std::vector<StationInfo> stations_;
  LiftInfo lift_;
  int active_floor_{1};
  MapPickMode pick_mode_{MapPickMode::None};

  bool has_pickup_{false};
  int pickup_floor_{1};
  double pickup_x_{0.0};
  double pickup_y_{0.0};

  bool has_dropoff_{false};
  int dropoff_floor_{1};
  double dropoff_x_{0.0};
  double dropoff_y_{0.0};

  FleetViewSnapshot last_snapshot_;
  std::map<QString, PathPoints> robot_paths_;
};

}  // namespace amr_fms_qt

#endif  // AMR_FMS_QT__MAP_CANVAS_HPP_
