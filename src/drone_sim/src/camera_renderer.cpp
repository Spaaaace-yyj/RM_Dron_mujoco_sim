#include "camera_renderer.hpp"
#include <cmath>
#include <cstring>
#include <limits>
#include <algorithm>

namespace drone
{
    CameraRenderer::CameraRenderer()
    {
        mjv_defaultScene(&scene_);
        mjr_defaultContext(&context_);
    }

    void CameraRenderer::Release()
    {
        if (valid_)
        {
            mjv_freeScene(&scene_);
            mjr_freeContext(&context_);
            valid_ = false;
        }
        model_ = nullptr;
    }

    bool CameraRenderer::Render(const mjModel* m, mjData* d, int w, int h, CameraFrame& f, int camera)
    {
        if (camera < 0)camera = mj_name2id(m, mjOBJ_CAMERA, "stereo_left");
        if (camera < 0)camera = mj_name2id(m, mjOBJ_CAMERA, "front"); // Legacy custom scenes.
        if (camera < 0 || camera >= m->ncam || w <= 0 || h <= 0)return false;
        if (!valid_ || model_ != m || width_ != w || height_ != h)
        {
            Release();
            mjv_makeScene(m, &scene_, 10000);
            mjr_makeContext(m, &context_, mjFONTSCALE_100);
            mjr_resizeOffscreen(w, h, &context_);
            valid_ = true;
            model_ = m;
            width_ = w;
            height_ = h;
        }
        mjvCamera cam;
        mjv_defaultCamera(&cam);
        cam.type = mjCAMERA_FIXED;
        cam.fixedcamid = camera;
        mjvOption opt;
        mjv_defaultOption(&opt);
        mjv_updateScene(m, d, &opt, nullptr, &cam, mjCAT_ALL, &scene_);
        mjr_setBuffer(mjFB_OFFSCREEN, &context_);
        if (context_.currentBuffer != mjFB_OFFSCREEN)return false;
        mjrRect view{0, 0, w, h};
        mjr_render(view, &scene_, &context_);
        std::vector<uint8_t> raw_rgb(w * h * 3);
        std::vector<float> raw_depth(w * h);
        mjr_readPixels(raw_rgb.data(), raw_depth.data(), view, &context_);
        f.time = d->time;
        f.width = w;
        f.height = h;
        f.rgb.resize(w * h * 3);
        f.gray.resize(w * h);
        f.depth.resize(w * h);
        // MuJoCo 3.3.7 defaults to standard zero-near depth mapping.
        double near = m->vis.map.znear * m->stat.extent, far = m->vis.map.zfar * m->stat.extent;
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                int dst = y * w + x, src = (h - 1 - y) * w + x;
                std::memcpy(f.rgb.data() + 3 * dst, raw_rgb.data() + 3 * src, 3);
                f.gray[dst] = uint8_t(
                    (77 * int(f.rgb[3 * dst]) + 150 * int(f.rgb[3 * dst + 1]) + 29 * int(f.rgb[3 * dst + 2])) >> 8);
                double z = raw_depth[src];
                if (context_.readDepthMap == mjDEPTH_ZEROFAR)z = 1 - z;
                f.depth[dst] = z >= 1. - 1e-6
                                   ? std::numeric_limits<float>::infinity()
                                   : float(near / (1 - z * (1 - near / far)));
            }
        f.fy = .5 * h / std::tan(m->cam_fovy[camera] * 3.141592653589793 / 360.);
        f.fx = f.fy;
        f.cx = (w - 1) * .5;
        f.cy = (h - 1) * .5;
        return true;
    }
}
