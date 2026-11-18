#include <QApplication>
#include <QQmlApplicationEngine>
#include <QTimer>
int main(int argc,char **argv) {
  QApplication app(argc,argv);
  app.setOrganizationName("OffroadDiagnostic");
  app.setApplicationName("FileDialogProbe");
  QQmlApplicationEngine engine;
  engine.loadData("import QtQuick 2.15\nimport QtQuick.Dialogs 1.3\nItem { FileDialog { id: probe } }\n");
  if (engine.rootObjects().isEmpty()) return 1;
  QTimer::singleShot(1000, &app, &QCoreApplication::quit);
  return app.exec();
}
