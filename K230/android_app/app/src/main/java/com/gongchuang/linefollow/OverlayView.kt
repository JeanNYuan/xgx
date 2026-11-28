package com.gongchuang.linefollow

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.view.View

/**
 * 标注层（与电脑版/K230 版同款视觉语言）：
 *   黄线 = 黑线左实测边缘   青线 = 黑线右实测边缘（两条线把黑线包住）
 *   绿折线 = 跟踪中心   红线 = 近段拟合   洋红横线 = 横杠行
 *   青竖线 = 画面中心基准   红箭头 = 方向矢量
 */
class OverlayView(context: Context) : View(context) {

    private var frame: Frame? = null
    private var analysis: Analysis? = null
    private var thr = 0
    private var fps = 0f
    private var unstable = false
    private var lostCnt = 0

    private val paint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE }
    private val fitHelper = LineTracker(320, 240)   // 只用其 fitSegment（无状态）

    /** 算法坐标(320x240) → 视图坐标：FILL_CENTER 裁切对齐（源 4:3） */
    private fun kScale(): Float = height / 240f
    private fun xOffset(): Float = (width - 320f * kScale()) / 2f

    fun update(frame: Frame?, analysis: Analysis?, thr: Int, fps: Float,
               unstable: Boolean, lostCnt: Int) {
        synchronized(this) {
            this.frame = frame
            this.analysis = analysis
            this.thr = thr
            this.fps = fps
            this.unstable = unstable
            this.lostCnt = lostCnt
        }
        postInvalidate()
    }

    private fun line(c: Canvas, p: Paint, x1: Float, y1: Float, x2: Float, y2: Float) {
        c.drawLine(x1, y1, x2, y2, p)
    }

    override fun onDraw(c: Canvas) {
        super.onDraw(c)
        val snapshot = synchronized(this) { frame to analysis }
        val fr = snapshot.first ?: return
        val an = snapshot.second
        val k = kScale()
        val ox = xOffset()
        fun X(v: Float) = ox + v * k
        fun Y(v: Float) = v * k
        val pts = fr.pts

        // ★ 实测边缘包裹：左黄 / 右青
        paint.strokeWidth = 3f * k / 2f
        paint.color = Color.YELLOW
        for (i in 0 until pts.size - 1)
            line(c, paint, X(pts[i].xl), Y(pts[i].y.toFloat()),
                 X(pts[i + 1].xl), Y(pts[i + 1].y.toFloat()))
        paint.color = Color.CYAN
        for (i in 0 until pts.size - 1)
            line(c, paint, X(pts[i].xr), Y(pts[i].y.toFloat()),
                 X(pts[i + 1].xr), Y(pts[i + 1].y.toFloat()))

        // 跟踪折线（绿）
        paint.strokeWidth = 3f * k / 2f
        paint.color = Color.rgb(0, 230, 0)
        for (i in 0 until pts.size - 1)
            line(c, paint, X(pts[i].x), Y(pts[i].y.toFloat()),
                 X(pts[i + 1].x), Y(pts[i + 1].y.toFloat()))

        // 横杠行（洋红）
        paint.color = Color.MAGENTA
        for (b in fr.bars) {
            val bx = pts[0].x
            line(c, paint, X(bx - 45f), Y(b.y.toFloat()), X(bx + 45f), Y(b.y.toFloat()))
        }

        // 近段拟合线（红）
        val a = an ?: return
        if (a.ok) {
            val yMid = (pts[pts.size - 1].y + pts[0].y) / 2f
            val near = fitHelper.fitSegment(pts, 240, yMid.toInt())
            if (near != null) {
                val ang = Math.toRadians(near[2].toDouble())
                val dx = (60f * kotlin.math.cos(ang)).toFloat()
                val dy = (60f * kotlin.math.sin(ang)).toFloat()
                paint.color = Color.RED
                paint.strokeWidth = 3f * k / 2f
                line(c, paint, X(near[0] - dx), Y(near[1] - dy),
                     X(near[0] + dx), Y(near[1] + dy))
            }
        }

        // 中心基准（青竖线）
        paint.strokeWidth = 2f
        paint.color = Color.CYAN
        line(c, paint, X(160f), 0f, X(160f), height.toFloat())

        // 方向矢量箭头（红）
        paint.strokeWidth = 4f
        paint.color = Color.RED
        val bx = X(160f); val by = height - 4f
        val ex = X(160f + a.vx * 60f); val ey = height - 4f + a.vy * 60f * k / 2f
        c.drawLine(bx, by, ex, ey, paint)
        c.drawCircle(ex, ey, 5f, paint)

        // 文字
        val big = Paint(Paint.ANTI_ALIAS_FLAG).apply {
            textSize = 20f * k / 2f; strokeWidth = 2f
        }
        val stName = when (a.state) {
            0 -> "STRAIGHT"; 1 -> "LEFT"; 2 -> "RIGHT"
            3 -> "CROSS! STOP"; 98 -> "HOLD"; else -> "LOST"
        }
        big.color = if (a.state == 3 || a.centered) Color.GREEN else Color.WHITE
        c.drawText("%s%s  err=%.0f".format(stName, if (a.centered) " ✓" else "", a.err),
            20f, big.textSize + 10f, big)
        big.color = Color.rgb(255, 220, 120)
        c.drawText("ang=%.0f otsu=%d fps=%.0f%s".format(
            a.angle, thr, fps, if (unstable) "  JUMP" else ""),
            20f, big.textSize * 2 + 20f, big)
        if (lostCnt > 0) {
            big.color = Color.RED
            c.drawText("LOST x$lostCnt", 20f, big.textSize * 3 + 30f, big)
        }
    }
}
