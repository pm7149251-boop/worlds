package com.terrain.realscale

import android.app.Activity
import android.opengl.GLSurfaceView
import android.os.Bundle
import android.view.MotionEvent
import javax.microedition.khronos.egl.EGL10
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.egl.EGLDisplay
import javax.microedition.khronos.opengles.GL10

class MainActivity : Activity() {

    companion object {
        init { System.loadLibrary("realscale_terrain") }
    }

    private external fun nativeInit()
    private external fun nativeResize(w: Int, h: Int)
    private external fun nativeRender()
    private external fun nativeLook(dx: Float, dy: Float)
    private external fun nativeMove(fwd: Float, right: Float, up: Float)

    private lateinit var glView: GLSurfaceView
    private var lastLookX = 0f
    private var lastLookY = 0f
    private var lookPointerId = -1
    private var movePointerId = -1
    private var moveStartX = 0f
    private var moveStartY = 0f

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        glView = GLSurfaceView(this).apply {
            setEGLContextClientVersion(3)
            setEGLConfigChooser(MsaaConfigChooser())
            setRenderer(object : GLSurfaceView.Renderer {
                override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) = nativeInit()
                override fun onSurfaceChanged(gl: GL10?, w: Int, h: Int) = nativeResize(w, h)
                override fun onDrawFrame(gl: GL10?) = nativeRender()
            })
            renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
        }

        glView.setOnTouchListener { v, event ->
            val halfW = v.width * 0.5f
            when (event.actionMasked) {
                MotionEvent.ACTION_DOWN, MotionEvent.ACTION_POINTER_DOWN -> {
                    val idx = event.actionIndex
                    val id = event.getPointerId(idx)
                    val x = event.getX(idx)
                    val y = event.getY(idx)
                    if (x < halfW && movePointerId == -1) {
                        movePointerId = id; moveStartX = x; moveStartY = y
                    } else if (x >= halfW && lookPointerId == -1) {
                        lookPointerId = id; lastLookX = x; lastLookY = y
                    }
                }
                MotionEvent.ACTION_MOVE -> {
                    for (i in 0 until event.pointerCount) {
                        val id = event.getPointerId(i)
                        val x = event.getX(i)
                        val y = event.getY(i)
                        if (id == lookPointerId) {
                            nativeLook(x - lastLookX, y - lastLookY)
                            lastLookX = x; lastLookY = y
                        } else if (id == movePointerId) {
                            val fwd = ((moveStartY - y) / 140f).coerceIn(-1f, 1f)
                            val right = ((x - moveStartX) / 140f).coerceIn(-1f, 1f)
                            nativeMove(fwd, right, 0f)
                        }
                    }
                }
                MotionEvent.ACTION_UP, MotionEvent.ACTION_POINTER_UP, MotionEvent.ACTION_CANCEL -> {
                    val id = event.getPointerId(event.actionIndex)
                    if (id == lookPointerId) lookPointerId = -1
                    if (id == movePointerId) {
                        movePointerId = -1
                        nativeMove(0f, 0f, 0f)
                    }
                }
            }
            true
        }

        setContentView(glView)
    }

    override fun onResume() { super.onResume(); glView.onResume() }
    override fun onPause() { super.onPause(); glView.onPause() }

    private class MsaaConfigChooser : GLSurfaceView.EGLConfigChooser {
        override fun chooseConfig(egl: EGL10, display: EGLDisplay): EGLConfig {
            val attempts = listOf(4, 2, 0)
            for (samples in attempts) {
                val spec = if (samples > 0) {
                    intArrayOf(
                        EGL10.EGL_RED_SIZE, 8,
                        EGL10.EGL_GREEN_SIZE, 8,
                        EGL10.EGL_BLUE_SIZE, 8,
                        EGL10.EGL_DEPTH_SIZE, 24,
                        EGL10.EGL_RENDERABLE_TYPE, 0x00000040,
                        EGL10.EGL_SAMPLE_BUFFERS, 1,
                        EGL10.EGL_SAMPLES, samples,
                        EGL10.EGL_NONE
                    )
                } else {
                    intArrayOf(
                        EGL10.EGL_RED_SIZE, 8, EGL10.EGL_GREEN_SIZE, 8, EGL10.EGL_BLUE_SIZE, 8,
                        EGL10.EGL_DEPTH_SIZE, 24,
                        EGL10.EGL_RENDERABLE_TYPE, 0x00000040,
                        EGL10.EGL_NONE
                    )
                }
                val numConfig = IntArray(1)
                egl.eglChooseConfig(display, spec, null, 0, numConfig)
                if (numConfig[0] > 0) {
                    val configs = arrayOfNulls<EGLConfig>(numConfig[0])
                    egl.eglChooseConfig(display, spec, configs, configs.size, numConfig)
                    configs[0]?.let { return it }
                }
            }
            throw RuntimeException("No suitable OpenGL ES 3.0 EGLConfig found")
        }
    }
}
