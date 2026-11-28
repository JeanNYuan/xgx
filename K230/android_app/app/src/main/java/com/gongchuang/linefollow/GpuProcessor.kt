package com.gongchuang.linefollow

import android.opengl.EGL14
import android.opengl.EGLConfig
import android.opengl.EGLContext
import android.opengl.EGLSurface
import android.opengl.GLES30
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import kotlin.math.min

/**
 * GPU 预处理管线（OpenGL ES 3.0，天玑/骁龙 GPU 通用）：
 *   Y 平面(640x480) --R8纹理--> 片元着色器(降采样+灰度) --> 320x240 FBO
 *   --glReadPixels--> CPU 灰度数组（75KB，后续 Otsu/逐行扫描在 CPU，<1ms）
 *
 * 说明：NPU 只能加速神经网络推理，本算法是传统 CV，GPU 才是正确的硬件加速路径。
 * EGL 离屏初始化失败时自动回退 CPU 路径（每 2 像素采样，效果等价）。
 */
class GpuProcessor {

    companion object {
        private const val ALGO_W = 320
        private const val ALGO_H = 240

        private const val VS = """
            #version 300 es
            in vec2 aPos;
            out vec2 vUV;
            void main() {
                vUV = vec2(aPos.x * 0.5 + 0.5, 0.5 - aPos.y * 0.5);
                gl_Position = vec4(aPos, 0.0, 1.0);
            }
        """

        private const val FS = """
            #version 300 es
            precision mediump float;
            in vec2 vUV;
            uniform sampler2D uTex;
            out vec4 fragColor;
            void main() {
                float g = texture(uTex, vUV).r;   // Y 平面 = 灰度
                fragColor = vec4(g, g, g, 1.0);
            }
        """
    }

    private var eglDisplay = EGL14.EGL_NO_DISPLAY
    private var eglContext = EGL14.EGL_NO_CONTEXT
    private var eglSurface = EGL14.EGL_NO_SURFACE

    private var program = 0
    private var texY = 0
    private var texOut = 0
    private var fbo = 0
    private var locPos = 0
    private var quadBuf: FloatBuffer? = null
    private var readBuf: ByteBuffer? = null
    private var packedY: ByteBuffer? = null

    var gpuAvailable = false
        private set

    /** 在调用线程上初始化 EGL 离屏环境（失败返回 false → CPU 回退） */
    fun init(): Boolean {
        gpuAvailable = try { initEgl() && initGl() } catch (t: Throwable) { false }
        return gpuAvailable
    }

    private fun initEgl(): Boolean {
        eglDisplay = EGL14.eglGetDisplay(EGL14.EGL_DEFAULT_DISPLAY)
        if (eglDisplay == EGL14.EGL_NO_DISPLAY) return false
        val ver = IntArray(2)
        if (!EGL14.eglInitialize(eglDisplay, ver, 0, ver, 1)) return false
        val cfgAttribs = intArrayOf(
            EGL14.EGL_RED_SIZE, 8,
            EGL14.EGL_GREEN_SIZE, 8,
            EGL14.EGL_BLUE_SIZE, 8,
            EGL14.EGL_ALPHA_SIZE, 8,
            EGL14.EGL_RENDERABLE_TYPE, 0x40,   // EGL_OPENGL_ES3_BIT（EGL14 未暴露该常量，用 EGL 规范字面值）
            EGL14.EGL_SURFACE_TYPE, EGL14.EGL_PBUFFER_BIT,
            EGL14.EGL_NONE
        )
        val configs = arrayOfNulls<EGLConfig>(1)
        val num = IntArray(1)
        if (!EGL14.eglChooseConfig(eglDisplay, cfgAttribs, 0, configs, 0, 1, num, 0)
            || num[0] < 1) return false
        val surfAttribs = intArrayOf(
            EGL14.EGL_WIDTH, 1, EGL14.EGL_HEIGHT, 1, EGL14.EGL_NONE)
        eglSurface = EGL14.eglCreatePbufferSurface(eglDisplay, configs[0], surfAttribs, 0)
        if (eglSurface == EGL14.EGL_NO_SURFACE) return false
        val ctxAttribs = intArrayOf(EGL14.EGL_CONTEXT_CLIENT_VERSION, 3, EGL14.EGL_NONE)
        eglContext = EGL14.eglCreateContext(eglDisplay, configs[0],
            EGL14.EGL_NO_CONTEXT, ctxAttribs, 0)
        if (eglContext == EGL14.EGL_NO_CONTEXT) return false
        return EGL14.eglMakeCurrent(eglDisplay, eglSurface, eglSurface, eglContext)
    }

    private fun initGl(): Boolean {
        val vs = compile(GLES30.GL_VERTEX_SHADER, VS.trimIndent())
        val fs = compile(GLES30.GL_FRAGMENT_SHADER, FS.trimIndent())
        program = GLES30.glCreateProgram()
        GLES30.glAttachShader(program, vs)
        GLES30.glAttachShader(program, fs)
        GLES30.glLinkProgram(program)
        val status = IntArray(1)
        GLES30.glGetProgramiv(program, GLES30.GL_LINK_STATUS, status, 0)
        if (status[0] == 0) return false
        GLES30.glDeleteShader(vs)
        GLES30.glDeleteShader(fs)

        // 全屏四边形
        quadBuf = ByteBuffer.allocateDirect(4 * 2 * 4)
            .order(ByteOrder.nativeOrder()).asFloatBuffer().apply {
                put(floatArrayOf(-1f, -1f, 1f, -1f, -1f, 1f, 1f, 1f))
                position(0)
            }

        // Y 平面纹理
        val tex = IntArray(1)
        GLES30.glGenTextures(1, tex, 0)
        texY = tex[0]
        GLES30.glBindTexture(GLES30.GL_TEXTURE_2D, texY)
        GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D,
            GLES30.GL_TEXTURE_MIN_FILTER, GLES30.GL_LINEAR)
        GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D,
            GLES30.GL_TEXTURE_MAG_FILTER, GLES30.GL_LINEAR)
        GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D,
            GLES30.GL_TEXTURE_WRAP_S, GLES30.GL_CLAMP_TO_EDGE)
        GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D,
            GLES30.GL_TEXTURE_WRAP_T, GLES30.GL_CLAMP_TO_EDGE)

        // 320x240 输出纹理 + FBO
        GLES30.glGenTextures(1, tex, 0)
        texOut = tex[0]
        GLES30.glBindTexture(GLES30.GL_TEXTURE_2D, texOut)
        GLES30.glTexImage2D(GLES30.GL_TEXTURE_2D, 0, GLES30.GL_RGBA,
            ALGO_W, ALGO_H, 0, GLES30.GL_RGBA, GLES30.GL_UNSIGNED_BYTE, null)
        GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D,
            GLES30.GL_TEXTURE_MIN_FILTER, GLES30.GL_LINEAR)
        GLES30.glTexParameteri(GLES30.GL_TEXTURE_2D,
            GLES30.GL_TEXTURE_MAG_FILTER, GLES30.GL_LINEAR)
        GLES30.glGenFramebuffers(1, tex, 0)
        fbo = tex[0]
        GLES30.glBindFramebuffer(GLES30.GL_FRAMEBUFFER, fbo)
        GLES30.glFramebufferTexture2D(GLES30.GL_FRAMEBUFFER,
            GLES30.GL_COLOR_ATTACHMENT0, GLES30.GL_TEXTURE_2D, texOut, 0)
        if (GLES30.glCheckFramebufferStatus(GLES30.GL_FRAMEBUFFER) !=
            GLES30.GL_FRAMEBUFFER_COMPLETE) return false
        GLES30.glBindFramebuffer(GLES30.GL_FRAMEBUFFER, 0)

        locPos = GLES30.glGetAttribLocation(program, "aPos")
        readBuf = ByteBuffer.allocateDirect(ALGO_W * ALGO_H * 4)
            .order(ByteOrder.nativeOrder())
        return true
    }

    private fun compile(type: Int, src: String): Int {
        val sh = GLES30.glCreateShader(type)
        GLES30.glShaderSource(sh, src)
        GLES30.glCompileShader(sh)
        val st = IntArray(1)
        GLES30.glGetShaderiv(sh, GLES30.GL_COMPILE_STATUS, st, 0)
        if (st[0] == 0) throw IllegalStateException(GLES30.glGetShaderInfoLog(sh))
        return sh
    }

    /**
     * Y 平面 → 320x240 灰度（写入 out，行优先 ALGO_W*ALGO_H）。
     * @param yBuf Y 平面，position=0
     * @return true=GPU 成功；false=走 CPU 回退（调用方需自行降采样）
     */
    fun process(yBuf: ByteBuffer, width: Int, height: Int, rowStride: Int,
                out: ByteArray): Boolean {
        if (!gpuAvailable) return false
        return try {
            GLES30.glBindTexture(GLES30.GL_TEXTURE_2D, texY)
            if (rowStride == width) {
                yBuf.position(0)
                yBuf.limit(height * width)
                GLES30.glTexImage2D(GLES30.GL_TEXTURE_2D, 0, GLES30.GL_R8,
                    width, height, 0, GLES30.GL_RED, GLES30.GL_UNSIGNED_BYTE, yBuf)
            } else {
                // rowStride ≠ width：逐行重排（纯内存拷贝，微秒级）
                var pk = packedY
                if (pk == null || pk.capacity() < height * width) {
                    pk = ByteBuffer.allocateDirect(height * width)
                        .order(ByteOrder.nativeOrder())
                    packedY = pk
                }
                val src = yBuf.duplicate()
                pk!!.clear()
                for (row in 0 until height) {
                    src.position(row * rowStride)
                    src.limit(row * rowStride + width)
                    pk.put(src.slice())
                }
                pk.position(0)
                GLES30.glTexImage2D(GLES30.GL_TEXTURE_2D, 0, GLES30.GL_R8,
                    width, height, 0, GLES30.GL_RED, GLES30.GL_UNSIGNED_BYTE, pk)
            }

            GLES30.glBindFramebuffer(GLES30.GL_FRAMEBUFFER, fbo)
            GLES30.glViewport(0, 0, ALGO_W, ALGO_H)
            GLES30.glUseProgram(program)
            GLES30.glActiveTexture(GLES30.GL_TEXTURE0)
            GLES30.glBindTexture(GLES30.GL_TEXTURE_2D, texY)
            val locTex = GLES30.glGetUniformLocation(program, "uTex")
            GLES30.glUniform1i(locTex, 0)
            GLES30.glEnableVertexAttribArray(locPos)
            quadBuf!!.position(0)
            GLES30.glVertexAttribPointer(locPos, 2, GLES30.GL_FLOAT, false, 0, quadBuf)
            GLES30.glDrawArrays(GLES30.GL_TRIANGLE_STRIP, 0, 4)
            GLES30.glDisableVertexAttribArray(locPos)

            val rb = readBuf!!
            rb.clear()
            GLES30.glReadPixels(0, 0, ALGO_W, ALGO_H,
                GLES30.GL_RGBA, GLES30.GL_UNSIGNED_BYTE, rb)
            GLES30.glBindFramebuffer(GLES30.GL_FRAMEBUFFER, 0)
            // RGBA → 只取 R 通道（灰度）
            for (i in 0 until ALGO_W * ALGO_H) out[i] = rb.get(i * 4)
            true
        } catch (t: Throwable) {
            gpuAvailable = false
            false
        }
    }

    /** CPU 回退：每 2 像素采样降采样（Y 平面即灰度） */
    fun processCpu(yBuf: ByteBuffer, width: Int, height: Int, rowStride: Int,
                   out: ByteArray) {
        val src = yBuf.duplicate()
        src.position(0)
        val base = src as java.nio.Buffer
        for (ay in 0 until ALGO_H) {
            val sy = min(ay * 2, height - 1)
            for (ax in 0 until ALGO_W) {
                val sx = min(ax * 2, width - 1)
                base.position(sy * rowStride + sx)
                out[ay * ALGO_W + ax] = src.get()
            }
        }
    }

    fun release() {
        try {
            if (eglDisplay != EGL14.EGL_NO_DISPLAY) {
                EGL14.eglMakeCurrent(eglDisplay, EGL14.EGL_NO_SURFACE,
                    EGL14.EGL_NO_SURFACE, EGL14.EGL_NO_CONTEXT)
                if (eglSurface != EGL14.EGL_NO_SURFACE)
                    EGL14.eglDestroySurface(eglDisplay, eglSurface)
                if (eglContext != EGL14.EGL_NO_CONTEXT)
                    EGL14.eglDestroyContext(eglDisplay, eglContext)
                EGL14.eglTerminate(eglDisplay)
            }
        } catch (_: Throwable) {}
    }
}
