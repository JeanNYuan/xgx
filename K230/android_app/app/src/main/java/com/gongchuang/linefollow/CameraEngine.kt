package com.gongchuang.linefollow

import android.content.Context
import android.util.Size
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.ImageProxy
import androidx.camera.core.Preview
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.camera.view.PreviewView
import androidx.core.content.ContextCompat
import androidx.lifecycle.LifecycleOwner
import java.nio.ByteBuffer
import java.util.concurrent.Executors

/**
 * CameraX 取流引擎：
 *   Preview  → PreviewView（屏幕预览）
 *   Analysis → YUV_420_888 640x480，只取 Y 平面（本身就是灰度，零转换成本）
 * 背压 KEEP_ONLY_LATEST：处理不过来时自动丢帧，不堆积。
 */
class CameraEngine(
    private val context: Context,
    private val lifecycleOwner: LifecycleOwner,
    private val previewView: PreviewView,
) {
    private val analysisExecutor = Executors.newSingleThreadExecutor()

    /** 回调参数：Y 平面 buffer、宽、高、行步长（在分析线程上回调，回调内勿持 ImageProxy） */
    fun start(analyzer: (yBuf: ByteBuffer, width: Int, height: Int, rowStride: Int) -> Unit) {
        val providerFuture = ProcessCameraProvider.getInstance(context)
        providerFuture.addListener({
            try {
                val provider = providerFuture.get()

                val preview = Preview.Builder()
                    .build()
                    .also { it.setSurfaceProvider(previewView.surfaceProvider) }

                val analysis = ImageAnalysis.Builder()
                    .setTargetResolution(Size(640, 480))
                    .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                    .build()

                analysis.setAnalyzer(analysisExecutor) { proxy: ImageProxy ->
                    try {
                        if (proxy.format == android.graphics.ImageFormat.YUV_420_888) {
                            val yPlane = proxy.planes[0]
                            val buf = yPlane.buffer.duplicate()
                            buf.position(0)
                            analyzer(buf, proxy.width, proxy.height, yPlane.rowStride)
                        }
                    } catch (_: Throwable) {
                    } finally {
                        proxy.close()
                    }
                }

                provider.unbindAll()
                provider.bindToLifecycle(
                    lifecycleOwner,
                    CameraSelector.DEFAULT_BACK_CAMERA,
                    preview, analysis
                )
            } catch (_: Throwable) {
            }
        }, ContextCompat.getMainExecutor(context))
    }

    fun stop() {
        try {
            ProcessCameraProvider.getInstance(context).get().unbindAll()
        } catch (_: Throwable) {}
        analysisExecutor.shutdown()
    }
}
