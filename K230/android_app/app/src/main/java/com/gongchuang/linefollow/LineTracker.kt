package com.gongchuang.linefollow

import kotlin.math.abs
import kotlin.math.atan
import kotlin.math.atan2
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToInt

/**
 * 循迹算法核心 —— 电脑版 real_test.py v4 的 1:1 Kotlin 移植
 * （逐行扫描跟踪 + 实测边缘包裹走廊 + 种子连续性探针）
 *
 * 输入 bin：ByteArray(W*H) 行优先，255 = 黑线，0 = 背景
 * 输出：pts（自底向上，pts[0] 最靠画面下方）、bars（横杠行）、判定结果
 *
 * 坐标系：W=640 时与 real_test.py 完全一致；手机端 W=320，尺度参数按 S=W/640 缩放。
 */

class TrkPt(val x: Float, val y: Int, val w: Float, val xl: Float, val xr: Float)
class Bar(val y: Int, val w: Float)

class Frame(val pts: List<TrkPt>, val bars: List<Bar>)

class Analysis(
    val ok: Boolean,
    val err: Float, val angle: Float, val state: Int, val centered: Boolean,
    val vx: Float, val vy: Float, val heading: Float, val cross: Boolean,
)

class TemporalResult(
    val err: Float, val vx: Float, val vy: Float, val unstable: Boolean
)

/** 时序一致性滤波：err 突变拒绝 + 滑窗中值 + 方向矢量 EMA（跨帧） */
class TemporalFilter(private val jumpTh: Float) {
    private val hist = ArrayList<Float>(5)
    private var lastErr = Float.NaN
    var vx = 0f
    var vy = -1f

    fun update(errIn: Float, vxIn: Float, vyIn: Float): TemporalResult {
        var err = errIn
        var unstable = false
        if (!lastErr.isNaN() && abs(err - lastErr) > jumpTh) {
            unstable = true
            err = lastErr                       // 突变帧：输出沿用上帧
        }
        hist.add(err)
        if (hist.size > 5) hist.removeAt(0)
        val sorted = hist.sorted()
        err = sorted[sorted.size / 2]
        lastErr = err
        if (!unstable) {
            vx = 0.5f * vx + 0.5f * vxIn
            vy = 0.5f * vy + 0.5f * vyIn
            val n = kotlin.math.sqrt(vx * vx + vy * vy)
            if (n > 0f) { vx /= n; vy /= n }
        }
        return TemporalResult(err, vx, vy, unstable)
    }
}

class LineTracker(val W: Int = 320, val H: Int = 240) {

    companion object {
        const val ANGLE_REF = 90f
        const val CURVE_ANGLE_TH = 25f
        const val VERTICAL_ANGLE_TOL = 8f
        const val CROSS_MIN_BARS = 5
        fun angleDiff(a: Float, b: Float): Float {
            val d = abs(a - b) % 180f
            return if (d <= 90f) d else 180f - d
        }
    }

    private val S = W / 640f
    val centerX = W / 2f
    private val trackWin = 70f * S
    private val rate = 20f * S
    private val lineWTh = 60f * S
    private val edgeMargin = max(1f, 3f * S)
    private val tapeWMin = max(3f, 10f * S)
    private val wThin = max(2f, 5f * S)
    private val wRunMax = 50f * S
    private val stopY = (H * 0.25f).roundToInt()

    // 行连通段缓存（一次 trackFrame 内复用）
    private var runsCache = HashMap<Int, List<IntArray>>()

    // ---- Otsu（输入原始灰度，返回阈值 int） ----
    fun otsu(gray: ByteArray): Int {
        val hist = IntArray(256)
        for (b in gray) hist[b.toInt() and 0xFF]++
        val total = gray.size
        var sumAll = 0.0
        for (t in 0..255) sumAll += t.toDouble() * hist[t]
        var sumB = 0.0
        var wB = 0
        var best = -1.0
        var thr = 128
        for (t in 0..255) {
            wB += hist[t]
            if (wB == 0) continue
            val wF = total - wB
            if (wF == 0) break
            sumB += t.toDouble() * hist[t]
            val mB = sumB / wB
            val mF = (sumAll - sumB) / wF
            val between = wB.toDouble() * wF * (mB - mF) * (mB - mF)
            if (between > best) { best = between; thr = t }
        }
        return thr
    }

    /** 灰度 → 二值（线=255），thr 由 otsu/EMA 给出 */
    fun binarize(gray: ByteArray, thr: Int, out: ByteArray) {
        for (i in gray.indices) {
            out[i] = if ((gray[i].toInt() and 0xFF) < thr) 255.toByte() else 0
        }
    }

    /** 提取一行内黑色连通段 [l,r]（gap≤4S 合并；clip=走廊裁剪区间，可空） */
    private fun rowRuns(bin: ByteArray, y: Int, clip: FloatArray?): List<IntArray> {
        val key = y + if (clip != null) 1_000_000 else 0
        runsCache[key]?.let { return it }
        val gap = max(2, (4 * S).roundToInt())
        val x0 = if (clip != null) max(0, clip[0].roundToInt()) else 0
        val x1 = if (clip != null) min(W - 1, clip[1].roundToInt()) else W - 1
        val runs = ArrayList<IntArray>()
        var runStart = -1
        var cur = -1
        var x = x0
        while (x <= x1) {
            if (bin[y * W + x].toInt() != 0) {
                if (runStart < 0) { runStart = x; cur = x }
                else if (x - cur <= gap) cur = x
                else { runs.add(intArrayOf(runStart, cur)); runStart = x; cur = x }
            }
            x++
        }
        if (runStart >= 0) runs.add(intArrayOf(runStart, cur))
        runsCache[key] = runs
        return runs
    }

    /** 种子：全场扫描 + 连续性探针 + 打分（PC v4 同款） */
    private fun findSeed(bin: ByteArray): Pair<Float, Int>? {
        val step = max(2, (5 * S).roundToInt())
        val probeDx = 35f * S
        val probeW = max(2, (6 * S).roundToInt())
        val probeOff = max(2, (8 * S).roundToInt())
        var seed = Float.NaN
        var seedY = (H - 20 * S).roundToInt()
        var bestScore = Float.MAX_VALUE
        var thinFallback = Float.NaN
        var thinScore = Float.MAX_VALUE
        var y = H - (10 * S).roundToInt()
        while (y >= stopY) {
            for (r in rowRuns(bin, y, null)) {
                val w = (r[1] - r[0] + 1).toFloat()
                val cx = (r[0] + r[1]) / 2f
                val d = abs(cx - centerX)
                if (w >= tapeWMin && w <= wRunMax) {
                    // 探针：上方 probeOff/2*probeOff 处必须仍有同迹黑段
                    //（横杠/横线的边缘行是"孤行"，直接淘汰）
                    var ok = true
                    for (dy in intArrayOf(probeOff, 2 * probeOff)) {
                        var hit = false
                        for (pr in rowRuns(bin, y - dy, null)) {
                            val pw = (pr[1] - pr[0] + 1).toFloat()
                            val pc = (pr[0] + pr[1]) / 2f
                            if (pw >= probeW && abs(pc - cx) <= probeDx) { hit = true; break }
                        }
                        if (!hit) { ok = false; break }
                    }
                    if (!ok) continue
                    val score = d - 8f * w + 0.5f * (H - y)
                    if (score < bestScore) { bestScore = score; seed = cx; seedY = y }
                } else if (w >= wThin && w < tapeWMin) {
                    val score = d + 0.5f * (H - y)
                    if (score < thinScore) { thinScore = score; thinFallback = cx }
                }
            }
            y -= step
        }
        if (seed.isNaN()) seed = thinFallback
        if (seed.isNaN()) return null
        return Pair(seed, seedY)
    }

    /** 逐行向上跟踪（corridor=null 主跟踪；非空=实测边缘走廊内重跟） */
    private fun track(bin: ByteArray, seed: Float, seedY: Int,
                      corridor: Map<Int, FloatArray>?): List<TrkPt>? {
        val pts = ArrayList<TrkPt>()
        var px = seed; var pxl = seed; var pxr = seed
        var lost = 0
        val step = max(3, (10 * S).roundToInt())
        val half = max(1, (5 * S).roundToInt())
        var y = min((H - 20 * S).roundToInt(), seedY)
        while (y >= stopY) {
            val clip = corridor?.get(y)
            if (corridor != null && (clip == null || clip[1] < clip[0])) {
                // 走廊没覆盖到（主跟踪在此断掉）→ 视同丢失
                lost++
                if (lost >= 4) break
                pts.add(TrkPt(px, y, 0f, pxl, pxr))
                y -= step
                continue
            }
            val xa = max(0, (px - trackWin).roundToInt())
            val xb = min(W - 1, (px + trackWin).roundToInt())
            var bestL = 0; var bestR = 0; var bestC = 0f
            var bestW = 0f; var bestScore = Float.MAX_VALUE
            for (r in rowRuns(bin, y, clip)) {
                if (r[1] < xa || r[0] > xb) continue          // 窗口外
                val w = (r[1] - r[0] + 1).toFloat()
                val cx = (r[0] + r[1]) / 2f
                val score = abs(cx - px) + max(0f, 25f * S - w) * 1.5f
                if (score < bestScore) {
                    bestScore = score; bestL = r[0]; bestR = r[1]
                    bestC = cx; bestW = w
                }
            }
            if (bestScore == Float.MAX_VALUE || bestScore > trackWin) {
                lost++
                if (lost >= 4) break
                pts.add(TrkPt(px, y, 0f, pxl, pxr))
                y -= step
                continue
            }
            lost = 0
            // wTotal = 窗口内各行黑像素均宽（横杠检测用，主跟踪专用）
            var wSum = 0
            var rows = 0
            val yA = max(0, y - half); val yB = min(H - 1, y + half)
            var yy = yA
            while (yy <= yB) {
                var cnt = 0
                var xx = xa
                while (xx <= xb) { if (bin[yy * W + xx].toInt() != 0) cnt++; xx++ }
                wSum += cnt; rows++; yy++
            }
            val wTotal = if (rows > 0) wSum.toFloat() / rows else 0f
            if (wTotal > lineWTh && corridor == null) {
                // 横杠行：只记宽度，中心/边缘沿用上一行（凸出部分被忽略）
                pts.add(TrkPt(px, y, wTotal, pxl, pxr))
            } else {
                px = min(max(bestC, px - rate), px + rate)
                pxl = min(max(bestL.toFloat(), pxl - rate), pxl + rate)
                pxr = min(max(bestR.toFloat(), pxr - rate), pxr + rate)
                val wRec = if (corridor != null) min(wTotal, bestW) else wTotal
                pts.add(TrkPt(px, y, wRec, pxl, pxr))
            }
            y -= step
        }
        if (pts.size < 4) return null
        // 中值滤波去毛刺（中心 + 左右边缘三组，保端点）
        if (pts.size >= 5) {
            val xs = FloatArray(pts.size) { pts[it].x }
            val ls = FloatArray(pts.size) { pts[it].xl }
            val rs = FloatArray(pts.size) { pts[it].xr }
            val mx = xs.copyOf(); val ml = ls.copyOf(); val mr = rs.copyOf()
            for (i in 2 until pts.size - 2) {
                mx[i] = listOf(xs[i-2], xs[i-1], xs[i], xs[i+1], xs[i+2]).sorted()[2]
                ml[i] = listOf(ls[i-2], ls[i-1], ls[i], ls[i+1], ls[i+2]).sorted()[2]
                mr[i] = listOf(rs[i-2], rs[i-1], rs[i], rs[i+1], rs[i+2]).sorted()[2]
            }
            for (i in pts.indices) {
                val p = pts[i]
                pts[i] = TrkPt(mx[i], p.y, p.w, ml[i], mr[i])
            }
        }
        return pts
    }

    /** 单帧完整管线：主跟踪 → 实测边缘走廊 → 走廊内重跟 */
    fun trackFrame(bin: ByteArray): Frame? {
        runsCache = HashMap()
        val s = findSeed(bin) ?: return null
        val pts1 = track(bin, s.first, s.second, null) ?: return null
        // 十字检测必须用主跟踪（原二值图）的行宽：走廊内横杠被裁剪测不出
        val bars = pts1.filter { it.w > lineWTh }.map { Bar(it.y, it.w) }
        // 用实测边缘 ±EDGE_MARGIN 建走廊（横杠凸出部分被忽略）
        val corridor = HashMap<Int, FloatArray>()
        for (p in pts1) {
            corridor[p.y] = floatArrayOf(
                max(0f, p.xl - edgeMargin),
                min((W - 1).toFloat(), p.xr + edgeMargin))
        }
        val pts2 = track(bin, s.first, s.second, corridor) ?: pts1
        return Frame(pts2, bars)
    }

    /** 近/远段最小二乘拟合：x = k*y + b */
    fun fitSegment(pts: List<TrkPt>, yFrom: Int, yTo: Int): FloatArray? {
        val seg = pts.filter { it.y in yTo..yFrom }
        if (seg.size < 3) return null
        val n = seg.size
        var sy = 0f; var sx = 0f; var syy = 0f; var sxy = 0f
        for (p in seg) { sy += p.y; sx += p.x; syy += p.y * p.y; sxy += p.y * p.x }
        val den = n * syy - sy * sy
        if (den == 0f) return null
        val k = (n * sxy - sy * sx) / den
        val b = (sx - k * sy) / n
        if (k == 0f) return null
        var ang = (atan(1f / k) * 180f / Math.PI).toFloat() % 180f
        if (ang < 0) ang += 180f
        val yMid = (yFrom + yTo) / 2f
        return floatArrayOf(k * yMid + b, yMid, ang)
    }

    /** 判定层（PC annotate 同款）：err/角度/状态/居中/方向矢量/十字 */
    fun analyze(frame: Frame?): Analysis {
        if (frame == null)
            return Analysis(false, 0f, ANGLE_REF, 99, false, 0f, -1f, 0f, false)
        val pts = frame.pts
        val cross = frame.bars.size >= CROSS_MIN_BARS
        val yMid = (pts[pts.size - 1].y + pts[0].y) / 2f
        val near = fitSegment(pts, H, yMid.roundToInt())
        val far = fitSegment(pts, yMid.roundToInt(), stopY)
        val angle = near?.get(2) ?: (far?.get(2) ?: ANGLE_REF)
        val angleState = far?.get(2) ?: angle
        val d = angleDiff(angleState, ANGLE_REF)
        var state = if (d <= CURVE_ANGLE_TH) 0 else (if (angleState > ANGLE_REF) 2 else 1)
        val err = (near?.get(0) ?: pts[0].x) - centerX
        val curve = state != 0
        val tol = 12f * S * (if (curve) 2.5f else 1f)
        val vtol = VERTICAL_ANGLE_TOL * (if (curve) 2f else 1f)
        val centered = state == 0 && angleDiff(angle, ANGLE_REF) <= vtol &&
                abs(err) <= tol
        val top = pts[pts.size - 1]
        var vx = top.x - centerX
        var vy = (top.y - H).toFloat()
        val n = kotlin.math.sqrt(vx * vx + vy * vy)
        if (n > 0f) { vx /= n; vy /= n }
        val heading = atan2(vx, -vy) * 180f / Math.PI.toFloat()
        if (cross) state = 3
        return Analysis(true, err, angle, state, centered, vx, vy, heading, cross)
    }
}
