import QtQuick 2.12
import QtQuick.Controls 2.12
import QtQuick.Layouts 1.12
import MyModules 1.0

ResizableRectangle {
    id: root
    property string path: "yaw_time"
    property bool running: false
    property var queue: []
    property int index: 0
    property int completed: 0
    property int batch: 0
    property int baseToken: 0
    property double sentAt: 0
    property string status: "预设±3、6、10、20、40°，正反各3次，共30条样本。"
    property Item ref: Loader {
        active: false
        sourceComponent: Component {
            Item {
                property var ref_time_menu: time_menu
                property var ref_tag_menu: tag_menu
            }
        }
    }
    width: g_settings.applyHScale(610)
    height: g_settings.applyVScale(310)
    minimumWidth: g_settings.applyHScale(500)
    minimumHeight: g_settings.applyVScale(290)
    color: "#f5f8fb"
    border.color: "#b9c8d7"
    radius: 6

    MyMenu {
        id: menu
        MyMenu { title: "转向用时 I16"; ChMenu { id: time_menu } }
        MyMenu { title: "结果编号 I17"; ChMenu { id: tag_menu } }
        DeleteMenuItem { target: root }
    }
    Connections {
        target: root.mouse
        onClicked: {
            if (mouse.button === Qt.RightButton)
                menu.popup();
        }
    }
    Connections {
        target: sys_manager
        onNeed_update: root.receive()
        onConnectedChanged: {
            if (!sys_manager.connected)
                root.stop("串口断开，本组停止；已采记录留在板端或已导出文件中。");
        }
    }

    function start() {
        if (running)
            return;
        if (!sys_manager.connected) {
            status = "先连接串口。";
            return;
        }
        if (!time_menu.bind_obj || !tag_menu.bind_obj) {
            status = "先右键绑定：转向用时→I16，结果编号→I17，均增益1、偏置0；固件需VOFA_YAW_TIME_ENABLED=1。";
            return;
        }
        // 初始0°只记起点；每个测试转角后自动返回同一起点，返程不作为样本。
        var work = [0];
        var angles = [3, 6, 10, 20, 40];
        for (var a = 0; a < angles.length; a++) {
            for (var repeat = 0; repeat < 3; repeat++) {
                work.push(angles[a], 0, -angles[a], 0);
            }
        }
        queue = work;
        index = 0;
        completed = 0;
        batch++;
        baseToken = 100000 + Math.floor(Math.random() * 800000);
        running = true;
        sys_manager.send_string("yaw_time_stop:0\n");
        sys_manager.send_string("source:1\n");
        sendNext();
    }

    function sendNext() {
        if (index >= queue.length) {
            stop("第" + batch + "组完成，共30条样本，已回起点。可换仓后再点开始。");
            return;
        }
        sentAt = Date.now();
        sys_manager.send_string("yaw_time:" + queue[index] + "," + (baseToken + index) + "\n");
        if (queue[index] === 0)
            status = "第" + batch + "组：回起点停稳，已测" + completed + "/30。";
        else
            status = "第" + batch + "组：正在测 " + queue[index] + "°，已测" + completed + "/30。";
    }

    function receive() {
        if (!running || !time_menu.bind_obj || !tag_menu.bind_obj)
            return;
        var tag = Number(tag_menu.bind_obj.value);
        var milliseconds = Number(time_menu.bind_obj.value);
        // 结果编号必须对应当前这条命令，旧回帧不能触发下一次转向。
        if (tag !== 2000000 + baseToken + index || !isFinite(milliseconds))
            return;
        if (milliseconds === -1)
            return;
        if (milliseconds < 0) {
            stop("本轮未完成或被中断，本组停止。已有样本保留。");
            return;
        }
        if (queue[index] !== 0) {
            completed++;
        }
        index++;
        sendNext();
    }

    function stop(message) {
        if (running && sys_manager.connected)
            sys_manager.send_string("yaw_time_stop:0\n");
        running = false;
        status = message;
    }

    Timer {
        interval: 100
        repeat: true
        running: root.running
        onTriggered: {
            if (Date.now() - root.sentAt > 15000)
                root.stop("尚未保存本轮记录，已停止发新角度。请检查板端导出窗口。缓冲区不会被覆盖。");
        }
    }
    ScrollView {
        id: scroller
        anchors.fill: parent
        anchors.margins: 16
        clip: true
        ColumnLayout {
            width: scroller.availableWidth
            spacing: 12
            Label { text: "Yaw 自动转向计时"; font.bold: true; font.pixelSize: 25 }
            Label { text: "自动测±3／6／10／20／40°，正反各3次。请确认行程，再开始。"; wrapMode: Text.Wrap; Layout.fillWidth: true; font.pixelSize: 18 }
            RowLayout {
                Button { text: "开始一组"; enabled: !root.running; font.pixelSize: 22; onClicked: root.start() }
                Button { text: "停止"; enabled: root.running; font.pixelSize: 22; onClicked: root.stop("已停止，留在当前角度。"); }
            }
            Label { text: root.status; wrapMode: Text.Wrap; Layout.fillWidth: true; font.pixelSize: 18; color: "#24516e" }
            Label { text: "角度与时间由板端逐控制周期记录；每轮导出完成后自动继续。这里不保存CSV。"; wrapMode: Text.Wrap; Layout.fillWidth: true; font.pixelSize: 16; color: "#4c6075" }
            Label { text: "先运行start_yaw_time_recording.cmd，再点开始。I16/I17只作进度回执（增益1、偏置0），不是采样数据。"; wrapMode: Text.Wrap; Layout.fillWidth: true; font.pixelSize: 15; color: "#4c6075" }
        }
    }
    function get_widget_ctx() {
        return {path: path, ctx: {
            ".": {ctx: get_ctx(), batch: batch},
            time_menu: {ctx: time_menu.get_ctx()}, tag_menu: {ctx: tag_menu.get_ctx()}
        }};
    }
    function set_widget_ctx(ctx) {
        running = false;
        __set_ctx__(root, ctx.ctx, ref);
        var saved = ctx.ctx["."];
        if (saved.batch !== undefined) batch = saved.batch;
    }
}
