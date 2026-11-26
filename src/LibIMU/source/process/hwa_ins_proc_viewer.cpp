#include "hwa_ins_proc_publish.h"
#include "hwa_ins_viewer_panel.h"
#include <random>
#include <cmath>
#include <cstdint>
#include <atomic>

void MyPerspective(GLdouble fov, GLdouble aspectRatio, GLdouble zNear, GLdouble zFar);
void framebuffer_size_callback(GLFWwindow* window, int width, int height);
void mouse_button_callback(GLFWwindow* window, int button, int action, int mods);
static void cursor_position_callback(GLFWwindow* window, double xpos, double ypos);
void scroll_callback(GLFWwindow* window, double xoffset, double yoffset);
void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods);
void MyCylinder(GLdouble r, GLdouble l, int edgenum);
void MyFrame();
void MyAerial(GLfloat size);
void MyHeadingArrow(GLfloat len);

std::vector<hwa_ins::ins_viewer*> hwa_ins::ins_viewer::vptr;
bool mb_OK;
bool mb_MPs = true;
bool mb_PPs = true;
bool mb_trajetory = true;
bool mb_KFs = true;
bool mb_overlook = false;
bool mb_grid = true;
bool mb_axis = true;
bool mb_show_gvio_trajectory = true;   // Display toggle (G): G-VIO raw trajectory
bool mb_show_pg_trajectory = true;     // Display toggle (P): pose-graph optimized trajectory
bool mb_show_loop_closure = true;      // Display toggle (L): loop-closure red lines
bool mb_show_lidar_map = true;         // Display toggle (M): decimated lidar map cloud
bool mb_show_vis_features = true;      // Display toggle (V): visual 3D feature map

// Fixed colour of the visual feature map (RGB).  Chosen so the landmarks
// stay distinguishable from the lidar height ramp (blue..red), from the blue
// G-VIO path, the green pose-graph path and the red loop-closure edges.
static const unsigned char kVisFeatR = 255;   // orange/yellow
static const unsigned char kVisFeatG = 190;
static const unsigned char kVisFeatB = 0;

// Display-control panel (rviz-like "Display" list in the top-left corner).
// Every row points at the very same flag its hotkey toggles, so a click on
// the panel and the key stay in sync; see hwa_ins_viewer_panel.h.
static hwa_ins::viewer_display_toggle g_display_toggles[] = {
    { "G-VIO PATH",   &mb_show_gvio_trajectory },
    { "POSE-GRAPH",   &mb_show_pg_trajectory },
    { "LOOP EDGES",   &mb_show_loop_closure },
    { "LIDAR MAP",    &mb_show_lidar_map },
    { "VIS FEATURES", &mb_show_vis_features },
    { "GRID",         &mb_grid },
    { "AXIS",         &mb_axis },
    { "MODELS",       &mb_KFs },
};
static const int g_display_toggle_count =
    static_cast<int>(sizeof(g_display_toggles) / sizeof(g_display_toggles[0]));
static unsigned int g_display_panel_tex = 0;   // cached label bitmap
static int g_display_panel_w = 0;
static int g_display_panel_h = 0;

// Height ramp of the lidar map preview: local ENU z [m], relative to the first
// IMU position (the ground lies ~1.7 m below it) -> blue (low) .. red (high).
double m_lidar_h_lo = -2.0;
double m_lidar_h_hi = 15.0;

/// Same palette as the saved global map (blue -> cyan -> green -> yellow -> red).
static float Clamp01(float v) { return (v < 0.0f) ? 0.0f : ((v > 1.0f) ? 1.0f : v); }

static void HeightColor(float t, uint8_t& r, uint8_t& g, uint8_t& b)
{
    const float h = (1.0f - Clamp01(t)) * 240.0f;
    const float c = 0.95f;
    const float x = c * (1.0f - std::fabsf(std::fmodf(h / 60.0f, 2.0f) - 1.0f));
    const float m = 1.0f - c;
    float rr = 0.0f, gg = 0.0f, bb = 0.0f;
    if (h < 60.0f)       { rr = c; gg = x; }
    else if (h < 120.0f) { rr = x; gg = c; }
    else if (h < 180.0f) { gg = c; bb = x; }
    else if (h < 240.0f) { gg = x; bb = c; }
    else if (h < 300.0f) { rr = x; bb = c; }
    else                 { rr = c; bb = x; }
    r = static_cast<uint8_t>(Clamp01(rr + m) * 255.0f);
    g = static_cast<uint8_t>(Clamp01(gg + m) * 255.0f);
    b = static_cast<uint8_t>(Clamp01(bb + m) * 255.0f);
}
double m_interval = 0.01;
double m_dist = 5;
double m_scale = 0.05;
double m_rot_X = 0;
double m_rot_Y = 0;
double m_rot_Z = 0;
double m_rot_X0 = 0;
double m_rot_Y0 = 0;
double m_rot_Z0 = 0;
double m_trans_X = 0;
double m_trans_Y = 0;
double m_trans_X0 = 0;
double m_trans_Y0 = 0;

double m_mouseL_x = 0;
double m_mouseL_y = 0;
double m_mouseR_x = 0;
double m_mouseR_y = 0;
double m_dx = 0;
double m_dy = 0;

double m_curr_X = 0;
double m_curr_Y = 0;
double m_curr_Z = 0;

double m_curr_X0 = 0;
double m_curr_Y0 = 0;
double m_curr_Z0 = 0;


bool is_pressL = false;
bool is_pressR = false;
std::atomic<bool> mb_stop{ false };

hwa_ins::ins_viewer::ins_viewer()
{
    t = nullptr;
    ins_viewer::vptr.push_back(this);

    mv_trajectory.resize(1);
    mv_frames.resize(1);
    mv_pointCloud.resize(1);
    pcs.resize(1);
    near_points.resize(1);
}

hwa_ins::ins_viewer::~ins_viewer()
{
    Hide();
    auto it = std::find(ins_viewer::vptr.begin(), ins_viewer::vptr.end(), this);
    if (it != ins_viewer::vptr.end())
        ins_viewer::vptr.erase(it);

}

void framebuffer_size_callback(GLFWwindow* window, int width, int height)
{
    glViewport(0, 0, width, height);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    if (!mb_overlook)
        MyPerspective(45, (float)width / height, 0.01, 100.0);
    else glOrtho(-3.0*width / height, 3.0*width / height, -3, 3, -10, 1000);
}

void hwa_ins::ins_viewer::Run()
{
    /* Initialize the library */
    if (!glfwInit())
        return;

    /* Create a windowed mode window and its OpenGL context */
    window = glfwCreateWindow(200, 200, "Viewer", NULL, NULL);
    if (!window)
    {
        glfwTerminate();
        return;
    }
    /* Make the window's context current */
    glfwMakeContextCurrent(window);
    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);
    glfwSetMouseButtonCallback(window, mouse_button_callback);
    glfwSetCursorPosCallback(window, cursor_position_callback);
    glfwSetScrollCallback(window, scroll_callback);
    glfwSetKeyCallback(window, key_callback);
    glfwSetWindowSize(window, 1200, 900);
    glfwSetInputMode(window, GLFW_STICKY_MOUSE_BUTTONS, 1);

    // Hotkeys (left mouse: rotate, right mouse: pan, wheel: zoom).  The same
    // layers can be switched with the clickable "DISPLAY" panel, top left.
    std::cout << "[viewer] hotkeys: G=G-VIO path  P=pose-graph path  "
                 "L=loop-closure edges  M=lidar map cloud  "
                 "V=visual feature map  (each key toggles its layer; "
                 "the top-left DISPLAY panel does the same on click)"
              << std::endl;

    glEnable(GL_DEPTH_TEST);
    glShadeModel(GL_SMOOTH);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    //   glEnable(GL_LIGHT0);
   //glEnable(GL_LIGHTING);
   /* Loop until the user closes the window */
    while (!glfwWindowShouldClose(window) && !mb_stop)
    {
#ifdef _WIN32
        Sleep(20);
#else
        usleep(20000);
#endif
        std::unique_lock<std::mutex> lock(m_mutex);
        // Pure black background (same look as rviz on Linux).
        glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        //paint
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();

        glTranslatef(m_trans_X, m_trans_Y, -m_dist * sqrt(3));

        if (!mb_overlook)
        {
            //gluLookAt(m_dist,m_dist,m_dist,0,0,0,0,0,1);
            glRotatef(-50 + m_rot_X, 1, 0, 0);
            glRotatef(-135, 0, 0, 1);
            glRotatef(0, 1, 0, 0);
            glRotatef(m_rot_Y, 0, 1, 0);
            glRotatef(m_rot_Z, 0, 0, 1);
        }
        else
        {
            //gluLookAt(0,0,m_dist,0,0,0,0,1,0);
        }

        m_interval = 0.1;

        glScalef(m_scale, m_scale, m_scale);
        glTranslatef(m_curr_X, m_curr_Y, m_curr_Z);

        double temp = 10 / m_scale;
        while (temp > 5)
        {
            temp /= 5;
            m_interval *= 5;
            if (temp > 2)
            {
                temp /= 2;
                m_interval *= 2;
            }
        }
        if (mb_grid)
        {
            for (double i = 0; i < 100 * (1 / m_scale); i += m_interval)
            {
                double z = 1.5*sqrt(sqrt(0.00002*i / m_interval));
                if (i == 0) z = 1.5*sqrt(sqrt(0.00002 * 1));
                glColor3f(0.70f + z, 0.70f + z, 0.70f + z);
                glLineWidth(1.0);
                glBegin(GL_LINES);
                glVertex3f(-100 * (1 / m_scale), i, 0);
                glVertex3f(100 * (1 / m_scale), i, 0);
                glEnd();
                glBegin(GL_LINES);
                glVertex3f(-100 * (1 / m_scale), -i, 0);
                glVertex3f(100 * (1 / m_scale), -i, 0);
                glEnd();
                glBegin(GL_LINES);
                glVertex3f(i, -100 * (1 / m_scale), 0);
                glVertex3f(i, 100 * (1 / m_scale), 0);
                glEnd();
                glBegin(GL_LINES);
                glVertex3f(-i, -100 * (1 / m_scale), 0);
                glVertex3f(-i, 100 * (1 / m_scale), 0);
                glEnd();
            }
        }
        if (mb_axis)
        {
            glPushMatrix();
            glColor3f(0.0f, 0.0f, 1.0f);
            MyCylinder(0.025f * 1 / m_scale, 3, 8);
            glPopMatrix();
            glPushMatrix();
            glRotatef(-90, 1, 0, 0);
            glColor3f(0.0f, 1.0f, 0.0f);
            MyCylinder(0.025f * 1 / m_scale, 3, 8);
            glPopMatrix();
            glPushMatrix();
            glRotatef(90, 0, 1, 0);
            glColor3f(1.0f, 0.0f, 0.0f);
            MyCylinder(0.025f * 1 / m_scale, 3, 8);
            glPopMatrix();
        }


        // Incremental lidar global-map preview (toggle key M): a decimated set
        // of map keyframes, drawn from client-side vertex arrays - the cloud
        // grows to hundreds of thousands of points, which immediate mode cannot
        // serve at interactive rates.
        if (mb_show_lidar_map && !mv_lidar_map_xyz.empty())
        {
            glPointSize(2.0f);
            glEnableClientState(GL_VERTEX_ARRAY);
            glEnableClientState(GL_COLOR_ARRAY);
            glVertexPointer(3, GL_FLOAT, 0, mv_lidar_map_xyz.data());
            glColorPointer(3, GL_UNSIGNED_BYTE, 0, mv_lidar_map_rgb.data());
            glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(mv_lidar_map_xyz.size() / 3));
            glDisableClientState(GL_COLOR_ARRAY);
            glDisableClientState(GL_VERTEX_ARRAY);
        }
        // Visual 3D feature map (toggle key V): the landmarks the VINS front
        // end triangulated and the last nonlinear optimization declared valid
        // (solver_flag == 1).  Drawn from client-side vertex arrays like the
        // lidar preview; the cloud keeps growing because a landmark that slid
        // out of the estimator window stays in the map.
        if (mb_show_vis_features && !mv_vis_feat_xyz.empty())
        {
            glPointSize(3.0f);
            glEnableClientState(GL_VERTEX_ARRAY);
            glEnableClientState(GL_COLOR_ARRAY);
            glVertexPointer(3, GL_FLOAT, 0, mv_vis_feat_xyz.data());
            glColorPointer(3, GL_UNSIGNED_BYTE, 0, mv_vis_feat_rgb.data());
            glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(mv_vis_feat_xyz.size() / 3));
            glDisableClientState(GL_COLOR_ARRAY);
            glDisableClientState(GL_VERTEX_ARRAY);
        }
        if (mb_trajetory)
        {
            // Frame-centering bookkeeping is data-driven and runs regardless
            // of the display toggles.
            if (!mv_frames.empty() && mv_frames.back().size() > 0 && !mv_trajectory.empty()
                && !mv_trajectory.back().empty())
            {
                m_curr_X0 = -mv_trajectory.back().back()[0];
                m_curr_Y0 = -mv_trajectory.back().back()[1];
                m_curr_Z0 = -mv_trajectory.back().back()[2];
            }

            // 1) G-VIO raw trajectory: blue (toggle key G). Hiding it only
            // skips the OpenGL drawing; AddNewPos keeps updating the data.
            if (mb_show_gvio_trajectory)
            {
                glLineWidth(6.0f);
                for (const auto &t : mv_trajectory)
                {
                    glColor4f(0.0f, 0.35f, 1.0f, 0.55f);
                    glBegin(GL_LINE_STRIP);
                    for (int i = 0; i < (int)t.size(); i++)
                    {
                        const auto &p = t[i];
                        glVertex3d(p(0), p(1), p(2));
                    }
                    glEnd();
                }
            }

            // 2) Pose-graph optimized trajectory: green (toggle key P). The
            // whole path is still replaced every refresh by SetPoseGraphPath
            // even while hidden, so re-enabling shows the latest optimization.
            if (mb_show_pg_trajectory)
            {
                glColor4f(0.0f, 0.9f, 0.1f, 0.8f);
                glLineWidth(3.5f);
                glBegin(GL_LINE_STRIP);
                for (const auto &p : mv_pg_trajectory)
                    glVertex3d(p(0), p(1), p(2));
                glEnd();
            }

            // 3) Loop-closure connections: red (toggle key L). The loop pairs
            // are kept in mv_loop_edges regardless; only the drawing is gated.
            if (mb_show_loop_closure)
            {
                glColor3f(1.0f, 0.0f, 0.0f);
                glLineWidth(2.5f);
                glBegin(GL_LINES);
                for (const auto &e : mv_loop_edges)
                {
                    if (e.first < 0 || e.first >= (int)mv_pg_trajectory.size()) continue;
                    if (e.second < 0 || e.second >= (int)mv_pg_trajectory.size()) continue;
                    const auto &pa = mv_pg_trajectory[e.first];
                    const auto &pb = mv_pg_trajectory[e.second];
                    glVertex3d(pa(0), pa(1), pa(2));
                    glVertex3d(pb(0), pb(1), pb(2));
                }
                glEnd();
            }
        }
        if (mb_KFs)
        {
            for (const auto &fs : mv_frames)
            {
                for (const auto &f : fs)
                {
                    Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
                    Twb.block<3, 3>(0, 0) = f.first;
                    Twb.block<3, 1>(0, 3) = f.second;
                    glPushMatrix();

                    glMultMatrixd(Twb.data());

                    MyAerial(0.1);

                    glPopMatrix();
                }
            }
        }
        // Red arrow on the vehicle (latest IMU frame): points along the body
        // +Y axis, which is the vehicle nose / forward direction.
        if (mb_KFs && !mv_frames.empty() && !mv_frames.back().empty())
        {
            const auto &f = mv_frames.back().front();
            Eigen::Matrix4d Twb = Eigen::Matrix4d::Identity();
            Twb.block<3, 3>(0, 0) = f.first;
            Twb.block<3, 1>(0, 3) = f.second;
            glPushMatrix();
            glMultMatrixd(Twb.data());
            glColor3f(1.0f, 0.0f, 0.0f);
            MyHeadingArrow(0.5f);
            glPopMatrix();
        }

        if (mb_MPs)
        {
            double c_l[3] = { 0.1,0.1,0 };
            double c_h[3] = { 0.1,0.1,1 };
            double low = -5, high = 5;
            glPointSize(2.5f);
            for (const auto &pc : mv_pointCloud)
            {
                for (const auto &p : pc)
                {
                    double h = (p(2) - (-5)) / 10;
    /*                glColor3f(c_l[0] + (c_h[0] - c_l[0])*h,
                        c_l[1] + (c_h[1] - c_l[1])*h,
                        c_l[2] + (c_h[2] - c_l[2])*h);*/
                    glColor3f(0.0, 1.0, 0.0);
                    glBegin(GL_POINTS);
                    glVertex3f(p(0), p(1), p(2));
                    glEnd();
                }
            }

        }

        if (mb_PPs)
        {
            std::mt19937 randomGen(std::random_device{}());
            std::uniform_int_distribution<int> dist(0, 255);
            double c_l[3] = { 0.1,0.1,0 };
            double c_h[3] = { 0.1,0.1,1 };
            double low = -5, high = 5;

            for (int i = 0; i < near_points.size(); i++)
            {
                uint8_t r = dist(randomGen), g = dist(randomGen), b = dist(randomGen);
                //uint32_t rgb = ((uint32_t)r << 16 | (uint32_t)g << 8 | (uint32_t)b);
                glPointSize(2.5f);
                glColor3f(float(r / 255.0), float(g / 255.0), float(b / 255.0));
                glBegin(GL_POINTS);
                glVertex3f(pcs.at(i)(0), pcs.at(i)(1), pcs.at(i)(2));
                glEnd();
                const auto &pc = near_points.at(i);
                glPointSize(1.0f);
                for (const auto &p : pc)
                {
                    glColor3f(float(r / 255.0), float(g / 255.0), float(b / 255.0));
                    glBegin(GL_POINTS);
                    glVertex3f(p(0), p(1), p(2));
                    glEnd();
                }
            }
        }

        // rviz-like display-control panel (top left).  Drawn last so that it
        // stays on top of the 3D scene; a click on a row toggles that layer.
        hwa_ins::ViewerDrawDisplayPanel(window, g_display_toggles,
                                        g_display_toggle_count,
                                        &g_display_panel_tex,
                                        &g_display_panel_w, &g_display_panel_h);

        /* Swap front and back buffers */
        glfwSwapBuffers(window);

        /* Poll for and process events */
        glfwPollEvents();
    }

    glfwTerminate();
    //std::cout<<window->
    //delete window;
}

void hwa_ins::ins_viewer::ClearView()
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_trajectory.clear();
    mv_pg_trajectory.clear();
    mv_loop_edges.clear();
    mv_pointCloud.clear();
    mv_lidar_map_xyz.clear();
    mv_lidar_map_rgb.clear();
    mv_vis_feat_xyz.clear();
    mv_vis_feat_rgb.clear();
    mv_vis_feat_slot.clear();
}

void hwa_ins::ins_viewer::SetFrames(const Frames &f)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_frames.clear();
    mv_frames.push_back(f);
}

void hwa_ins::ins_viewer::SetPointCloud(const VPointCloud &pc)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_pointCloud.clear();
    mv_pointCloud.push_back(pc);
}

void hwa_ins::ins_viewer::SetFrames(const std::vector<Frames> &vf)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_frames = vf;
}

void hwa_ins::ins_viewer::AddNewFrame(const std::pair<SO3, Triple>& f)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_frames.back().push_back(f);
}

void hwa_ins::ins_viewer::SetPointCloud(const std::vector<VPointCloud> &vpc)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_pointCloud = vpc;
}

void hwa_ins::ins_viewer::AddLidarMapCloud(const VPointCloud &points)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_lidar_map_xyz.reserve(mv_lidar_map_xyz.size() + points.size() * 3);
    mv_lidar_map_rgb.reserve(mv_lidar_map_rgb.size() + points.size() * 3);
    for (const auto &p : points)
    {
        const float t = static_cast<float>((p(2) - m_lidar_h_lo) /
                                           (m_lidar_h_hi - m_lidar_h_lo));
        uint8_t r, g, b;
        HeightColor(t, r, g, b);
        mv_lidar_map_xyz.push_back(static_cast<float>(p(0)));
        mv_lidar_map_xyz.push_back(static_cast<float>(p(1)));
        mv_lidar_map_xyz.push_back(static_cast<float>(p(2)));
        mv_lidar_map_rgb.push_back(r);
        mv_lidar_map_rgb.push_back(g);
        mv_lidar_map_rgb.push_back(b);
    }
}

void hwa_ins::ins_viewer::ClearLidarMap()
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_lidar_map_xyz.clear();
    mv_lidar_map_rgb.clear();
}

void hwa_ins::ins_viewer::UpdateVisualFeatureMap(
    const std::vector<std::pair<double, Eigen::Vector3d>> &points)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    for (const auto &pt : points)
    {
        std::map<double, size_t>::iterator it = mv_vis_feat_slot.find(pt.first);
        size_t slot = 0;
        if (it == mv_vis_feat_slot.end())
        {
            // First time this feature id is sent: append one vertex.  A later
            // update of the same id overwrites this slot in place, so a
            // re-sent (pose-graph corrected) set MOVES the point instead of
            // adding a duplicate.
            slot = mv_vis_feat_xyz.size() / 3;
            mv_vis_feat_slot[pt.first] = slot;
            mv_vis_feat_xyz.push_back(0.0f);
            mv_vis_feat_xyz.push_back(0.0f);
            mv_vis_feat_xyz.push_back(0.0f);
            mv_vis_feat_rgb.push_back(kVisFeatR);
            mv_vis_feat_rgb.push_back(kVisFeatG);
            mv_vis_feat_rgb.push_back(kVisFeatB);
        }
        else
        {
            slot = it->second;
            if (slot * 3 + 2 >= mv_vis_feat_xyz.size())
                continue;                   // defensive: keep the arrays in step
        }
        mv_vis_feat_xyz[slot * 3 + 0] = static_cast<float>(pt.second(0));
        mv_vis_feat_xyz[slot * 3 + 1] = static_cast<float>(pt.second(1));
        mv_vis_feat_xyz[slot * 3 + 2] = static_cast<float>(pt.second(2));
    }
}

void hwa_ins::ins_viewer::ClearVisualFeatureMap()
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_vis_feat_xyz.clear();
    mv_vis_feat_rgb.clear();
    mv_vis_feat_slot.clear();
}

void hwa_ins::ins_viewer::SetPlaneCloud(const std::vector<Triple> &_pcs, const std::vector<std::vector<Triple>> & _near_points)
{
    std::unique_lock<std::mutex> lock(m_mutex);

    pcs.clear();
    pcs = _pcs;
    near_points.clear();
    near_points = _near_points;
}

void hwa_ins::ins_viewer::AddNewPoint(const Triple & p)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_pointCloud.back().push_back(p);
}

void hwa_ins::ins_viewer::AddNewPoint(const std::vector<Triple> &pts)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    for (const auto & p : pts)
    {
        mv_pointCloud.back().push_back(p);
    }
}

void hwa_ins::ins_viewer::SetPoseGraphPath(
    const Trajectory &t, const std::vector<std::pair<int, int>> &loop_edges)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    // Replace (do not append): the pose-graph path must be rebuilt from the
    // latest optimized keyframe poses every refresh so that historical points
    // move after optimizeGraph corrects the keyframes.
    mv_pg_trajectory = t;
    mv_loop_edges = loop_edges;
}

void hwa_ins::ins_viewer::SetTrajectory(const Trajectory & t)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_trajectory.clear();
    mv_trajectory.push_back(t);
}

void hwa_ins::ins_viewer::SetTrajectory(const std::vector<Trajectory>& vt)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_trajectory = vt;
}

void hwa_ins::ins_viewer::AddNewPos(const Triple & p)
{
    std::unique_lock<std::mutex> lock(m_mutex);
    mv_trajectory.back().push_back(p);
}

void hwa_ins::ins_viewer::Show()
{
    if(t) return;
    mb_stop = false;
    t = new std::thread(&ins_viewer::Run, this);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    //t->detach();
}

void hwa_ins::ins_viewer::Hide()
{
    if (!t) return;

    mb_stop = true;
    //Sleep(2000);
    t->join();
    delete t;
    window = nullptr;
    t = nullptr;
}

void MyCylinder(GLdouble r, GLdouble l, int edgenum)
{
    for (int i = 0; i < edgenum; i++)
    {
        double a1 = i * 2 * 3.1416 / edgenum;
        double a2 = (i + 1) * 2 * 3.1416 / edgenum;

        double x1 = r * cos(a1);
        double y1 = r * sin(a1);
        double x2 = r * cos(a2);
        double y2 = r * sin(a2);
        glBegin(GL_TRIANGLES);
        glVertex3f(x1, y1, 0);
        glVertex3f(x2, y2, 0);
        glVertex3f(x1, y1, l);
        glEnd();

        glBegin(GL_TRIANGLES);
        glVertex3f(x1, y1, l);
        glVertex3f(x2, y2, l);
        glVertex3f(x2, y2, 0);
        glEnd();
    }
}

void MyPerspective(GLdouble fov, GLdouble aspectRatio, GLdouble zNear, GLdouble zFar)
{
    // 使用glu库函数，需要添加glu.h头文件
    //gluPerspective( fov, aspectRatio, zNear, zFar );
    // 使用OpenGL函数，但是需要添加math.h头文件
    GLdouble rFov = fov * 3.14159265 / 180.0;
    glFrustum(-zNear * tan(rFov / 2.0) * aspectRatio,
        zNear * tan(rFov / 2.0) * aspectRatio,
        -zNear * tan(rFov / 2.0),
        zNear * tan(rFov / 2.0),
        zNear, zFar);
}

void mouse_button_callback(GLFWwindow* window, int button, int action, int mods)
{

    double xpos, ypos;
    glfwGetCursorPos(window, &xpos, &ypos);
    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS)
    {
        // A click on the display panel toggles that row and must not start a
        // camera rotation.
        const int panel_row = hwa_ins::ViewerDisplayPanelHit(
            window, xpos, ypos, g_display_toggle_count);
        if (panel_row >= 0)
        {
            *g_display_toggles[panel_row].value =
                !(*g_display_toggles[panel_row].value);
            return;
        }
        m_mouseL_x = xpos;
        m_mouseL_y = ypos;
        m_rot_Z0 = m_rot_Z;
        m_rot_X0 = m_rot_X;
        is_pressL = true;
    }
    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE)
    {
        m_mouseR_x = 0;
        m_mouseR_y = 0;
        is_pressL = false;
    }
    if (button == GLFW_MOUSE_BUTTON_RIGHT && action == GLFW_PRESS)
    {
        m_mouseR_x = xpos;
        m_mouseR_y = ypos;
        m_trans_X0 = m_trans_X;
        m_trans_Y0 = m_trans_Y;
        is_pressR = true;
    }
    if (button == GLFW_MOUSE_BUTTON_RIGHT && action == GLFW_RELEASE)
    {
        m_mouseR_x = 0;
        m_mouseR_y = 0;
        is_pressR = false;
    }
}

static void cursor_position_callback(GLFWwindow* window, double xpos, double ypos)
{
    if (is_pressL)
    {
        m_rot_Z = m_rot_Z0 + (xpos - m_mouseL_x)*0.2;
        m_rot_X = m_rot_X0 + (ypos - m_mouseL_y)*0.2;
    }
    if (is_pressR)
    {
        m_trans_Y = m_trans_Y0 - (ypos - m_mouseR_y)*0.015;
        m_trans_X = m_trans_X0 + (xpos - m_mouseR_x)*0.015;
    }
}

void scroll_callback(GLFWwindow* window, double xoffset, double yoffset)
{
    if (yoffset > 0) m_scale *= 1.1;
    if (yoffset < 0) m_scale /= 1.1;
}
void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
    if (key == GLFW_KEY_O && action == GLFW_PRESS)
        mb_overlook = (bool)(1 - (int)mb_overlook);
    if (key == GLFW_KEY_SPACE && action == GLFW_PRESS)
    {
        m_trans_X = 0;
        m_trans_Y = 0;
        m_rot_X = 0;
        m_rot_Y = 0;
        m_scale = 1;
    }
    if (key == GLFW_KEY_1 && action == GLFW_PRESS)
    {
        m_trans_X = 0;
        m_trans_Y = 0;
        m_curr_X = m_curr_X0;
        m_curr_Y = m_curr_Y0;
        m_curr_Z = m_curr_Z0;

    }
    if (key == GLFW_KEY_G && action == GLFW_PRESS)
        mb_show_gvio_trajectory = !mb_show_gvio_trajectory;
    if (key == GLFW_KEY_P && action == GLFW_PRESS)
        mb_show_pg_trajectory = !mb_show_pg_trajectory;
    if (key == GLFW_KEY_L && action == GLFW_PRESS)
        mb_show_loop_closure = !mb_show_loop_closure;
    if (key == GLFW_KEY_M && action == GLFW_PRESS)
        mb_show_lidar_map = !mb_show_lidar_map;
    if (key == GLFW_KEY_V && action == GLFW_PRESS)
        mb_show_vis_features = !mb_show_vis_features;

}

void MyAerial(GLfloat size)
{
    Eigen::Matrix4d T;
    /*T << 0, 0, 1, 0,
        0, 1, 0, 0,
        1, 0, 0, 0,
        0, 0, 0, 1;*/
    T = Eigen::Matrix4d::Identity();
    glPushMatrix();

    glMultMatrixd(T.data());

    float h = size / 2;
    float l = sqrt(2)*size;
    float r = size * 0.7;
    glColor3f(0.2, 0.2, 0.8);
    glLineWidth(4.0f);
    glBegin(GL_LINES);
    glVertex3d(0, 0, 0);
    glVertex3d(size, size, h);
    glVertex3d(0, 0, 0);
    glVertex3d(-size, -size, h);
    glVertex3d(0, 0, 0);
    glVertex3d(-size, size, h);
    glVertex3d(0, 0, 0);
    glVertex3d(size, -size, h);
    glEnd();
    for (int i = 0; i < 4; i++)
    {
        double dd1 = 90.0 / 180 * 3.1415926;
        int n = 20;
        double dd2 = 360.0 / n / 180 * 3.1415926;
        glBegin(GL_LINE_STRIP);
        for (int j = 0; j <= n; j++)
        {
            glVertex3d(cos(dd1*(i + 0.5))*l + cos(dd2*j)*r, sin(dd1*(i + 0.5))*l + sin(dd2*j)*r, h);
        }
        glEnd();
    }
    glPopMatrix();
}

void MyHeadingArrow(GLfloat len)
{
    // Red arrow along the body +Y axis (vehicle nose): thin shaft + cone head,
    // lifted slightly above the vehicle body so it does not z-fight with the
    // aerial model.
    const float lift = 0.06f;
    const float head_len = len * 0.25f;
    const float head_r = len * 0.10f;
    const float shaft_r = len * 0.02f;
    const int n = 12;

    // shaft: MyCylinder draws along +Z; rotate -90 deg about X to map +Z -> +Y
    glPushMatrix();
    glTranslatef(0, 0, lift);
    glRotatef(-90, 1, 0, 0);
    MyCylinder(shaft_r, len - head_len, n);
    glPopMatrix();

    // cone head: base at y = len-head_len, tip at y = len
    const double by = len - head_len;
    glBegin(GL_TRIANGLES);
    for (int i = 0; i < n; i++)
    {
        double a1 = i * 2.0 * 3.1415926 / n;
        double a2 = (i + 1) * 2.0 * 3.1415926 / n;
        glVertex3d(0, len, lift);
        glVertex3d(head_r * cos(a2), by, lift + head_r * sin(a2));
        glVertex3d(head_r * cos(a1), by, lift + head_r * sin(a1));
    }
    glEnd();

    // base disc
    glBegin(GL_TRIANGLES);
    for (int i = 0; i < n; i++)
    {
        double a1 = i * 2.0 * 3.1415926 / n;
        double a2 = (i + 1) * 2.0 * 3.1415926 / n;
        glVertex3d(0, by, lift);
        glVertex3d(head_r * cos(a1), by, lift + head_r * sin(a1));
        glVertex3d(head_r * cos(a2), by, lift + head_r * sin(a2));
    }
    glEnd();
}

void MyFrame()
{
    float w = 0.1;
    float h = 0.1;
    float z = w * 0.6;
    glLineWidth(2);
    glColor3f(0.3f, 0.3f, 1.0f);
    glBegin(GL_LINES);
    glVertex3f(0, 0, 0);
    glVertex3f(w, h, z);
    glVertex3f(0, 0, 0);
    glVertex3f(w, -h, z);
    glVertex3f(0, 0, 0);
    glVertex3f(-w, -h, z);
    glVertex3f(0, 0, 0);
    glVertex3f(-w, h, z);

    glVertex3f(w, h, z);
    glVertex3f(w, -h, z);

    glVertex3f(-w, h, z);
    glVertex3f(-w, -h, z);

    glVertex3f(-w, h, z);
    glVertex3f(w, h, z);

    glVertex3f(-w, -h, z);
    glVertex3f(w, -h, z);
    glEnd();
}