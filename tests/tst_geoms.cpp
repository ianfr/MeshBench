// Regression checks for the sample geometries in geoms/.
//
// The folder is user-facing test data, so keep it loadable: every STL must
// parse through the same code path as File > Open mesh, and the meshes that
// are deliberately open must stay open (leak detection / hole patching demos).

#include "MeshOps.h"

#include <QDir>
#include <QFileInfo>
#include <QSet>
#include <QStringList>
#include <QtTest>

#include <cmath>

using namespace meshbench;

namespace {

QString geomsDir() { return QStringLiteral(MESHBENCH_SOURCE_DIR "/geoms"); }

QStringList geometryFiles() {
  return QDir(geomsDir()).entryList({QStringLiteral("*.stl")}, QDir::Files,
                                    QDir::Name);
}

QString pathFor(const QString& name) {
  return QDir(geomsDir()).filePath(name);
}

} // namespace

class TstGeoms : public QObject {
  Q_OBJECT

private slots:
  void expectedGeometrySetIsPresent() {
    const QStringList required = {
        QStringLiteral("filleted_bracket.stl"),
        QStringLiteral("heat_sink.stl"),
        QStringLiteral("hollow_housing.stl"),
        QStringLiteral("impeller.stl"),
        QStringLiteral("leaky_box.stl"),
        QStringLiteral("nozzle.stl"),
        QStringLiteral("open_hemisphere.stl"),
        QStringLiteral("plate_with_holes.stl"),
        QStringLiteral("sphere.stl"),
        QStringLiteral("spur_gear.stl"),
        QStringLiteral("tiny_details_plate.stl"),
        QStringLiteral("torus.stl"),
    };
    for (const QString& name : required)
      QVERIFY2(QFileInfo::exists(pathFor(name)), qPrintable(name));

    // New examples may be added freely; the required set above is the floor.
    QVERIFY(geometryFiles().size() >= required.size());
  }

  void everyGeometryLoads() {
    const QStringList files = geometryFiles();
    QVERIFY(!files.isEmpty());

    for (const QString& name : files) {
      Mesh mesh;
      QString error;
      QVERIFY2(loadMesh(pathFor(name), mesh, error),
               qPrintable(name + QStringLiteral(": ") + error));

      const MeshStats stats = computeStats(mesh);
      QVERIFY2(stats.valid, qPrintable(name));
      QVERIFY2(stats.faces > 0, qPrintable(name));
      QVERIFY2(stats.vertices > 0, qPrintable(name));
      QVERIFY2(std::isfinite(stats.area) && stats.area > 0.0,
               qPrintable(name));
      for (int axis = 0; axis < 3; ++axis) {
        QVERIFY2(std::isfinite(stats.bboxMin[axis]) &&
                     std::isfinite(stats.bboxMax[axis]),
                 qPrintable(name));
        QVERIFY2(stats.bboxMin[axis] < stats.bboxMax[axis],
                 qPrintable(name));
      }
    }
  }

  void openMeshesStayOpenAndClosedMeshesStayClosed() {
    const QSet<QString> expectedOpen = {
        QStringLiteral("leaky_box.stl"),
        QStringLiteral("open_hemisphere.stl"),
    };

    for (const QString& name : geometryFiles()) {
      Mesh mesh;
      QString error;
      QVERIFY2(loadMesh(pathFor(name), mesh, error),
               qPrintable(name + QStringLiteral(": ") + error));
      const MeshStats stats = computeStats(mesh);

      if (expectedOpen.contains(name)) {
        QVERIFY2(!stats.closed, qPrintable(name + QStringLiteral(" is open")));
        QVERIFY2(stats.boundaryEdges > 0, qPrintable(name));
      } else {
        QVERIFY2(stats.closed, qPrintable(name + QStringLiteral(" is closed")));
        QCOMPARE(stats.boundaryEdges, static_cast<std::size_t>(0));
        QVERIFY2(std::isfinite(stats.volume) && stats.volume > 0.0,
                 qPrintable(name));
      }
    }
  }
};

QTEST_GUILESS_MAIN(TstGeoms)
#include "tst_geoms.moc"
