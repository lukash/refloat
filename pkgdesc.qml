import QtQuick 2.15

Item {
    property string pkgName: "Refloat"
    property string pkgDescriptionMd: "package_README-gen.md"
    property string pkgLisp: "lisp/package.lisp"
    property string pkgQml: "ui.qml"
    property bool pkgQmlIsFullscreen: false
    property string pkgOutput: "refloat.vescpkg"
    property string icon: "resources/icon.svg"
    property string iconLight: "resources/icon_light.svg"

    function isCompatible (fwRxParams) {
        if (fwRxParams.hwTypeStr().toLowerCase() != "vesc") {
            return false;
        }

        return true;
    }
}
