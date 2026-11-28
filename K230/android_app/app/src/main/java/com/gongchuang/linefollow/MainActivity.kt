package com.gongchuang.linefollow

import android.Manifest
import android.content.pm.PackageManager
import android.graphics.Color
import android.os.Bundle
import android.os.Handler
import android.os.HandlerThread
import android.os.Process
import android.util.TypedValue
import android.view.Gravity
import android.widget.Button
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.TextView
import android.widget.ToggleButton
import androidx.activity.ComponentActivity
import androidx.activity.result.contract.ActivityResultContracts
import androidx.camera.view.PreviewView
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.concurrent.atomic.AtomicBoolean

/**
 * 寻线循迹 · 安卓原生版（工创赛）
 * CameraX 取 YUV → GPU(OpenGL ES) 降采样灰度化 → 电脑版 v4 算法（Kotlin 移植）
 * → 屏幕标注 + UDP 协议帧输出（与 K230 串口协议一致）。
 *
 * 架构要点：
 * - EGL/GLES 上下文绑定线程 → 整个视觉管线收拢到自建 vision 线程；
 *   CameraX 回调线程只做 Y 平面拷贝后转发（拷贝 ~0.1ms）
 * - 天玑9400+ / 骁龙8+ Gen1：OpenGL ES 3.x 全支持；
 *   NPU 不参与（传统 CV 用 GPU 才对路，NPU 留给将来的 CNN 分割方案）
 */
class MainActivity : ComponentActivity() {

    companion object {
        const val ALGO_W = 320
        const val ALGO_H = 240
        private const val SRC_W = 640
        private const val SRC_H = 480
    }

    private lateinit var previewView: PreviewView
    private lateinit var overlay: OverlayView
    private lateinit var infoText: TextView
    private lateinit var hostEdit: EditText
    private lateinit var portEdit: EditText
    private lateinit var sendToggle: ToggleButton

    private val running = AtomicBoolean(false)
    private val frameBusy = AtomicBoolean(false)
    private var cameraEngine: CameraEngine? = null

    private var visionThread: HandlerThread? = null
    private var visionHandler: Handler? = null
    private val gpu = GpuProcessor()
    private val tracker = LineTracker(ALGO_W, ALGO_H)
    private val temporal = TemporalFilter(45f * ALGO_W / 640f)
    private val telemetry = Telemetry()

    // 帧缓冲：紧凑排列（width*height），按行剥离 rowStride 填充
    @Volatile private var yFrame: ByteBuffer =
        ByteBuffer.allocateDirect(SRC_W * SRC_H).order(ByteOrder.nativeOrder())
    private var frameMeta = intArrayOf(SRC_W, SRC_H, SRC_W)   // w / h / rowStride(紧凑=width)

    // Otsu 降频 EMA（与 K230 端同款）
    private var autoThr = -1
    private var thrCnt = 0

    private val grayBuf = ByteArray(ALGO_W * ALGO_H)
    private val binBuf = ByteArray(ALGO_W * ALGO_H)

    private var lostCnt = 0
    private var lastFrameNs = 0L
    @Volatile private var fps = 0f

    private val permLauncher =
        registerForActivityResult(ActivityResultContracts.RequestPermission()) { granted ->
            if (granted) startPipeline() else showNoCamera()
        }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        buildUi()
        if (checkSelfPermission(Manifest.permission.CAMERA) ==
            PackageManager.PERMISSION_GRANTED) {
            startPipeline()
        } else {
            permLauncher.launch(Manifest.permission.CAMERA)
        }
    }

    private fun buildUi() {
        val root = FrameLayout(this)
        previewView = PreviewView(this)
        previewView.layoutParams = FrameLayout.LayoutParams(
            FrameLayout.LayoutParams.MATCH_PARENT,
            FrameLayout.LayoutParams.MATCH_PARENT)
        root.addView(previewView)

        overlay = OverlayView(this)
        overlay.layoutParams = FrameLayout.LayoutParams(
            FrameLayout.LayoutParams.MATCH_PARENT,
            FrameLayout.LayoutParams.MATCH_PARENT)
        root.addView(overlay)

        // 底部控制/信息面板
        val panel = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setBackgroundColor(0x99000000.toInt())
            setPadding(16, 8, 16, 8)
        }
        infoText = TextView(this).apply {
            setTextColor(Color.WHITE)
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 14f)
            text = "寻线循迹 安卓版 · 等待相机..."
        }
        panel.addView(infoText)

        val row = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        hostEdit = EditText(this).apply {
            setText("192.168.1.100")
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 12f)
            layoutParams = LinearLayout.LayoutParams(
                0, LinearLayout.LayoutParams.WRAP_CONTENT, 3f)
        }
        portEdit = EditText(this).apply {
            setText("8888")
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 12f)
            layoutParams = LinearLayout.LayoutParams(
                0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
        }
        sendToggle = ToggleButton(this).apply {
            textOff = "UDP 关"; textOn = "UDP 开"
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 12f)
            setOnCheckedChangeListener { _, checked ->
                telemetry.enabled = checked
                if (checked) {
                    telemetry.host = hostEdit.text.toString().trim()
                    telemetry.port = portEdit.text.toString().trim().toIntOrNull() ?: 8888
                }
            }
            layoutParams = LinearLayout.LayoutParams(
                0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
        }
        val exitBtn = Button(this).apply {
            text = "退出"
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 12f)
            setOnClickListener { finish() }
            layoutParams = LinearLayout.LayoutParams(
                0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
        }
        row.addView(hostEdit); row.addView(portEdit)
        row.addView(sendToggle); row.addView(exitBtn)
        panel.addView(row)
        root.addView(panel, FrameLayout.LayoutParams(
            FrameLayout.LayoutParams.MATCH_PARENT,
            FrameLayout.LayoutParams.WRAP_CONTENT, Gravity.BOTTOM))
        setContentView(root)
    }

    private fun startPipeline() {
        if (!running.compareAndSet(false, true)) return

        // ① 视觉线程：EGL 初始化 + 全部算法都在这条线程（上下文绑定要求）
        visionThread = HandlerThread("LineFollowVision").apply {
            start()
        }
        visionHandler = Handler(visionThread!!.looper)
        visionHandler!!.post {
            Process.setThreadPriority(Process.THREAD_PRIORITY_URGENT_DISPLAY)
            if (!gpu.init()) {
                runOnUiThread { infoText.text = "GPU 管线初始化失败，已回退 CPU 路径" }
            }
        }

        // ② CameraX：回调线程只拷 Y 平面 → 帧忙则丢帧（只保最新）→ 转发 vision 线程
        cameraEngine = CameraEngine(this, this, previewView)
        cameraEngine!!.start { yBuf, width, height, rowStride ->
            if (frameBusy.compareAndSet(false, true)) {
                try {
                    val need = width * height
                    if (yFrame.capacity() < need) {
                        yFrame = ByteBuffer.allocateDirect(need)
                            .order(ByteOrder.nativeOrder())
                    }
                    yFrame.clear()
                    if (rowStride == width) {
                        yBuf.position(0)
                        yBuf.limit(need)
                        yFrame.put(yBuf)
                    } else {
                        // ★ 按行剥离 rowStride 填充（相机行步长常有对齐填充）
                        for (row in 0 until height) {
                            yBuf.position(row * rowStride)
                            yBuf.limit(row * rowStride + width)
                            yFrame.put(yBuf.slice())
                        }
                    }
                    frameMeta[0] = width; frameMeta[1] = height; frameMeta[2] = width
                    visionHandler!!.post {
                        try {
                            processFrame()
                        } finally {
                            frameBusy.set(false)
                        }
                    }
                } catch (_: Throwable) {
                    frameBusy.set(false)
                }
            }
        }
    }

    /** 单帧处理（vision 线程）：GPU 灰度化 → Otsu(降频EMA) → 二值 → 算法 → 标注/遥测 */
    private fun processFrame() {
        yFrame.position(0)
        val w = frameMeta[0]; val h = frameMeta[1]; val stride = frameMeta[2]

        val okGpu = gpu.process(yFrame, w, h, stride, grayBuf)
        if (!okGpu) gpu.processCpu(yFrame, w, h, stride, grayBuf)

        // Otsu 每 4 帧算一次 + EMA 平滑（与 K230 端一致）
        thrCnt++
        if (autoThr < 0 || thrCnt % 4 == 0) {
            val t = tracker.otsu(grayBuf)
            autoThr = if (autoThr < 0) t else (0.7 * autoThr + 0.3 * t).toInt()
        }

        tracker.binarize(grayBuf, autoThr, binBuf)
        val frame = tracker.trackFrame(binBuf)
        val an = tracker.analyze(frame)

        // 时序滤波（跨帧）：突变拒绝 + 中值 + 矢量 EMA
        var unstable = false
        var errOut = an.err
        var vxOut = an.vx; var vyOut = an.vy
        if (an.ok) {
            val t = temporal.update(an.err, an.vx, an.vy)
            errOut = t.err; vxOut = t.vx; vyOut = t.vy
            unstable = t.unstable
            lostCnt = 0
        } else {
            lostCnt++
        }

        // 遥测（协议与 K230 串口完全一致，UDP 承载）
        telemetry.send(errOut, an.angle, an.state, vxOut, vyOut, an.heading)

        // fps（EMA）
        val now = System.nanoTime()
        if (lastFrameNs != 0L) {
            val inst = 1e9f / (now - lastFrameNs)
            fps = if (fps == 0f) inst else 0.9f * fps + 0.1f * inst
        }
        lastFrameNs = now

        overlay.update(frame, an, autoThr, fps, unstable, lostCnt)
    }

    private fun showNoCamera() {
        infoText.text = "未授予相机权限，无法运行"
    }

    override fun onDestroy() {
        running.set(false)
        cameraEngine?.stop()
        visionHandler?.post {
            gpu.release()
            visionThread?.quitSafely()
        }
        telemetry.close()
        super.onDestroy()
    }
}
