// Runs JavaScript files in Qt's engine (QJSEngine) with a tiny host object: for checking the logic of the web
// configurator's page on machines without a browser or node (see test_webconfig_js.py).
//   jsrun file1.js file2.js ...     (evaluated in order; then timers and promises are pumped until idle)
#include <QCoreApplication>
#include <QFile>
#include <QJSEngine>
#include <QProcess>
#include <QTextStream>

class Host : public QObject {
    Q_OBJECT
public:
    Q_INVOKABLE QString readFile(const QString &path) {
        QFile f(path);
        if (!f.open(QIODevice::ReadOnly)) return QString();
        return QString::fromUtf8(f.readAll());
    }
    Q_INVOKABLE bool writeFile(const QString &path, const QString &text) {
        QFile f(path);
        if (!f.open(QIODevice::WriteOnly)) return false;
        f.write(text.toUtf8());
        return true;
    }
    // synchronous HTTP through curl (no event loop re-entry)
    Q_INVOKABLE QString http(const QString &method, const QString &url, const QString &body) {
        QProcess p;
        QStringList a{"-sS", "-m", "300", "-X", method, url};
        if (!body.isEmpty()) a << "-H" << "Content-Type: application/json" << "--data-binary" << "@-";
        p.start("curl", a);
        if (!body.isEmpty()) p.write(body.toUtf8());
        p.closeWriteChannel();
        p.waitForFinished(310000);
        return QString::fromUtf8(p.readAllStandardOutput());
    }
    Q_INVOKABLE void print(const QString &s) { QTextStream(stdout) << s << Qt::endl; }
};

int main(int argc, char **argv) {
    QCoreApplication app(argc, argv);
    QJSEngine eng;
    eng.installExtensions(QJSEngine::ConsoleExtension);
    Host host;
    eng.globalObject().setProperty("host", eng.newQObject(&host));
    QJSEngine::setObjectOwnership(&host, QJSEngine::CppOwnership);
    int rc = 0;
    for (int i = 1; i < argc; i++) {
        QJSValue r = eng.evaluate(host.readFile(argv[i]), argv[i]);
        if (r.isError()) {
            QTextStream(stderr) << "JS ERROR " << r.property("fileName").toString() << ":" << r.property("lineNumber").toInt()
                                << " " << r.toString() << "\n" << r.property("stack").toString() << Qt::endl;
            rc = 1;
        }
        // pump promises and the script's virtual timers (__tick() returns true while something is pending)
        for (int k = 0; k < 200000; k++) {
            for (int j = 0; j < 40; j++) app.processEvents();       // promise chains settle before the next timer
            QJSValue tick = eng.globalObject().property("__tick");
            if (!tick.isCallable()) break;
            QJSValue more = tick.call();
            if (more.isError()) {
                QTextStream(stderr) << "JS ERROR (timer) line " << more.property("lineNumber").toInt() << " " << more.toString()
                                    << "\n" << more.property("stack").toString() << Qt::endl;
                rc = 1;
            }
            app.processEvents();
            if (!more.toBool()) break;
        }
    }
    QJSValue errs = eng.evaluate("typeof __errors === 'undefined' ? '' : __errors.join('\\n')");
    if (!errs.toString().isEmpty()) {
        QTextStream(stderr) << "ERRORS\n" << errs.toString() << Qt::endl;
        rc = 1;
    }
    return rc;
}
#include "jsrun.moc"
