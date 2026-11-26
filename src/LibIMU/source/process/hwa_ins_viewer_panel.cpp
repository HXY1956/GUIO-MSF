// rviz-like display-control panel of the GLFW map viewer.
//
// The viewer itself is a fixed-function OpenGL(2) GLFW window drawn in
// hwa_ins_proc_viewer.cpp; this file only adds the little "Display" list in the
// top-left corner (checkbox + label per toggled layer) plus its hit testing.
// The labels are rasterised once with OpenCV - already a dependency of the
// application - and uploaded as a GL texture, so no font table is needed here.
#include "hwa_ins_viewer_panel.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>

namespace hwa_ins
{
    namespace
    {
        // Panel layout, all in framebuffer pixels.
        const int kPanelMargin = 12;    ///< gap between window edge and panel
        const int kPanelWidth  = 196;   ///< panel width
        const int kPanelTitleH = 30;    ///< height of the title row
        const int kPanelRowH   = 24;    ///< height of one display row
        const int kPanelBox    = 14;    ///< checkbox side length
        const int kPanelBoxX   = 12;    ///< checkbox offset inside the panel
        const int kPanelTextX  = 34;    ///< label offset inside the panel
        const int kPanelPad    = 8;     ///< bottom padding

        /// total panel height [px]
        int PanelHeight(int row_count)
        {
            return kPanelTitleH + row_count * kPanelRowH + kPanelPad;
        }

        /// vertical centre of row `index`, relative to the panel's top edge [px]
        int RowCenterLocal(int index)
        {
            return kPanelTitleH + index * kPanelRowH + kPanelRowH / 2;
        }

        /// cursor (window) -> framebuffer pixels, the space the panel is drawn in
        bool CursorToFramebuffer(GLFWwindow* window, double x, double y,
                                 int& fb_w, int& fb_h, double& fx, double& fy)
        {
            int win_w = 0, win_h = 0;
            fb_w = 0;
            fb_h = 0;
            glfwGetFramebufferSize(window, &fb_w, &fb_h);
            glfwGetWindowSize(window, &win_w, &win_h);
            if (fb_w <= 0 || fb_h <= 0 || win_w <= 0 || win_h <= 0)
                return false;
            fx = x * static_cast<double>(fb_w) / static_cast<double>(win_w);
            fy = y * static_cast<double>(fb_h) / static_cast<double>(win_h);
            return true;
        }

        /// label bitmap (transparent background, light grey text)
        void BuildLabelBitmap(const viewer_display_toggle* rows, int row_count,
                              cv::Mat& img)
        {
            img.create(PanelHeight(row_count), kPanelWidth, CV_8UC4);
            img.setTo(cv::Scalar(0, 0, 0, 0));

            cv::putText(img, "DISPLAY", cv::Point(kPanelBoxX, 20),
                        cv::FONT_HERSHEY_SIMPLEX, 0.42,
                        cv::Scalar(255, 255, 255, 255), 1, cv::LINE_AA);
            cv::putText(img, "click to toggle", cv::Point(kPanelWidth - 116, 19),
                        cv::FONT_HERSHEY_SIMPLEX, 0.30,
                        cv::Scalar(150, 150, 150, 255), 1, cv::LINE_AA);

            for (int i = 0; i < row_count; ++i)
            {
                cv::putText(img, rows[i].label,
                            cv::Point(kPanelTextX, RowCenterLocal(i) + 5),
                            cv::FONT_HERSHEY_SIMPLEX, 0.42,
                            cv::Scalar(235, 235, 235, 255), 1, cv::LINE_AA);
            }
        }

        void Quad(float x0, float y0, float x1, float y1)
        {
            glBegin(GL_QUADS);
            glVertex2f(x0, y0);
            glVertex2f(x1, y0);
            glVertex2f(x1, y1);
            glVertex2f(x0, y1);
            glEnd();
        }

        void QuadOutline(float x0, float y0, float x1, float y1)
        {
            glBegin(GL_LINE_LOOP);
            glVertex2f(x0, y0);
            glVertex2f(x1, y0);
            glVertex2f(x1, y1);
            glVertex2f(x0, y1);
            glEnd();
        }
    }

    int ViewerDisplayPanelHit(GLFWwindow* window, double x, double y,
                              int row_count)
    {
        if (!window || row_count <= 0)
            return -1;

        int fb_w = 0, fb_h = 0;
        double fx = 0.0, fy = 0.0;
        if (!CursorToFramebuffer(window, x, y, fb_w, fb_h, fx, fy))
            return -1;

        // The panel is clamped to the window, exactly like in the drawing code.
        const int pw = std::min(kPanelWidth, fb_w - 2 * kPanelMargin);
        if (pw <= 0)
            return -1;

        const double lx = fx - kPanelMargin;
        const double ly = fy - kPanelMargin;
        if (lx < 0.0 || lx > static_cast<double>(pw))
            return -1;
        if (ly < static_cast<double>(kPanelTitleH))
            return -1;

        const int row = static_cast<int>(ly - kPanelTitleH) / kPanelRowH;
        if (row < 0 || row >= row_count)
            return -1;
        return row;
    }

    void ViewerDrawDisplayPanel(GLFWwindow* window,
                                const viewer_display_toggle* rows, int row_count,
                                unsigned int* tex, int* tex_w, int* tex_h)
    {
        if (!window || !rows || row_count <= 0 || !tex)
            return;

        int fb_w = 0, fb_h = 0;
        glfwGetFramebufferSize(window, &fb_w, &fb_h);
        if (fb_w <= 0 || fb_h <= 0)
            return;

        const int pw = std::min(kPanelWidth, fb_w - 2 * kPanelMargin);
        const int ph = std::min(PanelHeight(row_count), fb_h - 2 * kPanelMargin);
        if (pw <= 0 || ph <= 0)
            return;

        // ---- rasterise + upload the labels once --------------------------
        if (*tex == 0)
        {
            cv::Mat img;
            BuildLabelBitmap(rows, row_count, img);
            if (img.empty())
                return;

            GLuint id = 0;
            glGenTextures(1, &id);
            *tex = static_cast<unsigned int>(id);
            glBindTexture(GL_TEXTURE_2D, id);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
            glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
            // OpenCV stores BGRA, the (OpenGL 1.1) upload below wants RGBA.
            cv::Mat rgba;
            cv::cvtColor(img, rgba, cv::COLOR_BGRA2RGBA);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, img.cols, img.rows, 0,
                         GL_RGBA, GL_UNSIGNED_BYTE, rgba.data);
            if (tex_w) *tex_w = img.cols;
            if (tex_h) *tex_h = img.rows;
        }

        const float x0 = static_cast<float>(kPanelMargin);
        const float y0 = static_cast<float>(kPanelMargin);
        const float x1 = x0 + static_cast<float>(pw);
        const float y1 = y0 + static_cast<float>(ph);

        // ---- 2D overlay pass --------------------------------------------
        glMatrixMode(GL_PROJECTION);
        glPushMatrix();
        glLoadIdentity();
        // y grows downwards, like the image coordinates used above
        glOrtho(0.0, static_cast<double>(fb_w), static_cast<double>(fb_h), 0.0,
                -1.0, 1.0);
        glMatrixMode(GL_MODELVIEW);
        glPushMatrix();
        glLoadIdentity();
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

        // panel background + frame
        glColor4f(0.04f, 0.04f, 0.04f, 0.62f);
        Quad(x0, y0, x1, y1);
        glLineWidth(1.0f);
        glColor4f(0.55f, 0.55f, 0.55f, 0.85f);
        QuadOutline(x0, y0, x1, y1);

        // labels (texture); row 0 of the bitmap is the panel's top row
        glEnable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(*tex));
        glColor4f(1.0f, 1.0f, 1.0f, 1.0f);
        glBegin(GL_QUADS);
        glTexCoord2f(0.0f, 0.0f); glVertex2f(x0, y0);
        glTexCoord2f(1.0f, 0.0f); glVertex2f(x1, y0);
        glTexCoord2f(1.0f, 1.0f); glVertex2f(x1, y1);
        glTexCoord2f(0.0f, 1.0f); glVertex2f(x0, y1);
        glEnd();
        glDisable(GL_TEXTURE_2D);

        // checkbox of every row: filled = displayed, dark = hidden
        for (int i = 0; i < row_count; ++i)
        {
            const float cy = y0 + static_cast<float>(RowCenterLocal(i));
            const float bx = x0 + static_cast<float>(kPanelBoxX);
            const float by = cy - static_cast<float>(kPanelBox) * 0.5f;
            const bool on = (rows[i].value != nullptr) && (*rows[i].value);

            if (on)
                glColor4f(0.10f, 0.75f, 0.25f, 1.0f);
            else
                glColor4f(0.30f, 0.12f, 0.12f, 1.0f);
            Quad(bx, by, bx + kPanelBox, by + kPanelBox);

            glColor4f(0.75f, 0.75f, 0.75f, 0.9f);
            QuadOutline(bx, by, bx + kPanelBox, by + kPanelBox);
        }

        // ---- restore the 3D state ---------------------------------------
        glEnable(GL_DEPTH_TEST);
        glMatrixMode(GL_PROJECTION);
        glPopMatrix();
        glMatrixMode(GL_MODELVIEW);
        glPopMatrix();
    }
}
