#include <memory>

#include <QApplication>
#include <QSurfaceFormat>

#include "MainWindow.h"
#include "VioAdapter.h"
#include "VisualDataBridge.h"

int main(int argc, char* argv[]) {
#if QT_VERSION < QT_VERSION_CHECK(6, 0, 0)
    QApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
    QApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);
#endif

    // 必须在创建 QApplication 之前设置 OpenGL 3.3 Core Profile
    QSurfaceFormat format;
    format.setDepthBufferSize(24);
    format.setSamples(4);
    format.setVersion(3, 3);
    format.setProfile(QSurfaceFormat::CoreProfile);
    QSurfaceFormat::setDefaultFormat(format);

    QApplication app(argc, argv);

    auto bridge = std::make_shared<vio_ui::VisualDataBridge>();

    // TODO: 在此注册真实单目 IMU VIO 系统控制回调（将 System 对象置于工作线程中运行）
    // auto adapter = std::make_shared<vio_ui::VioAdapter>(bridge);
    // bridge->SetCallbacks({ ... });

    vio_ui::MainWindow window(bridge);
    window.show();

    return app.exec();
}