package com.gongchuang.linefollow

import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress

/**
 * 遥测输出：与 K230 串口协议完全一致的 UDP 帧
 *   $err,angle,err_cm,state,vx,vy,heading\n
 * 小车端（ESP32/树莓派）只需把串口解析换成 UDP 收包即可，协议零改动。
 */
class Telemetry {
    @Volatile var enabled = false
    @Volatile var host = "192.168.1.100"
    @Volatile var port = 8888

    private var socket: DatagramSocket? = null

    fun send(err: Float, angle: Float, state: Int,
             vx: Float, vy: Float, heading: Float) {
        if (!enabled) return
        try {
            var s = socket
            if (s == null) { s = DatagramSocket(); socket = s }
            val msg = "\$%.2f,%.1f,%.2f,%d,%.3f,%.3f,%.1f\n"
                .format(err, angle, err * 0.05f, state, vx, vy, heading)
            val data = msg.toByteArray(Charsets.US_ASCII)
            s.send(DatagramPacket(data, data.size,
                InetAddress.getByName(host), port))
        } catch (_: Throwable) {}
    }

    fun close() {
        try { socket?.close() } catch (_: Throwable) {}
        socket = null
    }
}
