#ifndef hwa_ins_viewer_panel_h
#define hwa_ins_viewer_panel_h

#include <GLFW/glfw3.h>

namespace hwa_ins
{
    /// One row of the GLFW map viewer's display-control panel: a label plus a
    /// pointer to the display flag the row (and its hotkey) toggles.
    struct viewer_display_toggle
    {
        const char* label;   ///< row text drawn in the panel
        bool* value;         ///< display flag toggled by a click on that row
    };

    /**
     * @brief rviz-like "Display" panel in the top-left corner of the GLFW map.
     *
     * A click on a row toggles that display (same flags as the G/P/L/M/V/...
     * hotkeys).  The panel is drawn as a 2D overlay, so it must be called once
     * per frame AFTER the 3D scene; the projection/modelview matrices and the
     * depth test are saved and restored.  The label text is rasterised with
     * OpenCV on the first call and cached in `tex`, so the caller has to keep
     * handing in the same texture id (0 = "not built yet").
     *
     * @param[in] window      GLFW window the panel belongs to
     * @param[in] rows        panel rows (labels + display flags)
     * @param[in] row_count   number of rows
     * @param[in,out] tex     cached GL texture id of the label bitmap
     * @param[in,out] tex_w   cached width  of that bitmap  [px]
     * @param[in,out] tex_h   cached height of that bitmap  [px]
     */
    void ViewerDrawDisplayPanel(GLFWwindow* window,
                                const viewer_display_toggle* rows, int row_count,
                                unsigned int* tex, int* tex_w, int* tex_h);

    /**
     * @brief Which panel row lies under the cursor?
     *
     * @param[in] window       GLFW window
     * @param[in] x,y          cursor position in WINDOW coordinates
     *                         (glfwGetCursorPos)
     * @return row index, or -1 when the cursor is not on a display row
     */
    int ViewerDisplayPanelHit(GLFWwindow* window, double x, double y,
                              int row_count);
}

#endif
