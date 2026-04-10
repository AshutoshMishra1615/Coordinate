// clang-format off
#include <glad/glad.h>   // MUST be before GLFW
#include <GLFW/glfw3.h>
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"
#include "imgui.h"

#include "FileDialogs.h"
#include "math/CoordinateTransforms.h"
#include "math/Mat4.h"
#include "rendering/SimpleRenderer.h"
#include "simulation/EMSimulation.h"
#include "simulation/FDTDSolver.h"
#include "simulation/PoissonSolver.h"
#include "simulation/TLSolver.h"

#include "scene/Presets.h"
#include "scene/SceneIO.h"
#include "viz/EditorTheme.h"
#include "viz/VizRenderer.h"
#include "viz/VizTypes.h"
#include "AppWindow.h"

using namespace coord;
using vizrt::FieldKind;

namespace {

// Scroll callback — wired into VizRenderer
void onScroll(GLFWwindow *w, double x, double yOff) {
  vizrt::onScrollCallback(w, x, yOff);
}

Vec3 toVec3(const float values[3]) { return {values[0], values[1], values[2]}; }

Vec3 resolvePointFromMode(int mode, const float values[3]) {
  if (mode == 1)
    return sphericalToCartesian({values[0], values[1], values[2]});
  if (mode == 2)
    return cylindricalToCartesian({values[0], values[1], values[2]});
  return toVec3(values);
}

} // namespace

int main() {
  // ── GLFW & Window Setup ────────────────────────────────────────────────
  coord::AppWindow app;
  if (!app.initialize(1560, 920, "Coordinate")) {
      return -1;
  }
  GLFWwindow* window = app.get();
  glfwSetScrollCallback(window, onScroll);

  // ── ImGui ─────────────────────────────────────────────────────────────
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGuiIO &io = ImGui::GetIO();
  io.IniFilename = nullptr;

  // ── Larger default font (15 px) ───────────────────────────────────────
  ImFontConfig fontCfg;
  fontCfg.SizePixels = 15.0f;
  io.Fonts->AddFontDefault(&fontCfg);

  ImGui::StyleColorsDark();
  vizrt::applyEditorTheme();

  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL3_Init("#version 330");

  // ── Renderer ──────────────────────────────────────────────────────────
  coord::SimpleRenderer renderer;
  if (!renderer.initialize()) {
    std::fprintf(stderr, "Renderer init failed\n");
    return -1;
  }

  // ── Simulation state ──────────────────────────────────────────────────
  coord::EMSimulation simulation;
  int selectedIndex = -1;

  // ── FDTD solver ───────────────────────────────────────────────────────
  coord::FDTDSolver fdtd;
  fdtd.reset(); // allocate initial 200x200 grid

  // GL texture (Ny wide x Nx tall, RGBA) for Ez field visualization
  GLuint fdtdTexture = 0;
  glGenTextures(1, &fdtdTexture);
  glBindTexture(GL_TEXTURE_2D, fdtdTexture);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  // Pre-allocate with neutral gray
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, fdtd.Ny, fdtd.Nx, 0, GL_RGBA,
               GL_UNSIGNED_BYTE, fdtd.colorMap.data());
  glBindTexture(GL_TEXTURE_2D, 0);

  // Textured-quad shader + VAO/VBO for FDTD overlay on Y=0 plane
  GLuint fdtdQuadProg = 0;
  GLuint fdtdQuadVAO = 0;
  GLuint fdtdQuadVBO = 0;
  float fdtdOverlayScale =
      1.0f; // visual scale multiplier for FDTD overlay (physics unchanged)
  {
    static const char *vsrc = R"(
            #version 330 core
            layout(location=0) in vec3 aPos;
            layout(location=1) in vec2 aUV;
            uniform mat4 uVP;
            out vec2 vUV;
            void main() { gl_Position = uVP * vec4(aPos, 1.0); vUV = aUV; }
        )";
    static const char *fsrc = R"(
            #version 330 core
            in vec2 vUV;
            uniform sampler2D uTex;
            out vec4 outColor;
            void main() { outColor = texture(uTex, vUV); }
        )";
    auto compSh = [](GLenum type, const char *src) -> GLuint {
      GLuint s = glCreateShader(type);
      glShaderSource(s, 1, &src, nullptr);
      glCompileShader(s);
      return s;
    };
    const GLuint vs = compSh(GL_VERTEX_SHADER, vsrc);
    const GLuint fs = compSh(GL_FRAGMENT_SHADER, fsrc);
    fdtdQuadProg = glCreateProgram();
    glAttachShader(fdtdQuadProg, vs);
    glAttachShader(fdtdQuadProg, fs);
    glLinkProgram(fdtdQuadProg);
    glDeleteShader(vs);
    glDeleteShader(fs);

    glGenVertexArrays(1, &fdtdQuadVAO);
    glGenBuffers(1, &fdtdQuadVBO);
    glBindVertexArray(fdtdQuadVAO);
    glBindBuffer(GL_ARRAY_BUFFER, fdtdQuadVBO);
    // 4 vertices * (3 pos + 2 uv) floats
    glBufferData(GL_ARRAY_BUFFER, 4 * 5 * sizeof(float), nullptr,
                 GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float),
                          (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float),
                          (void *)(3 * sizeof(float)));
    glBindVertexArray(0);
  }
  int fdtdSelectedObstacle = -1;

  // ── Laplace / Poisson solver ──────────────────────────────────────────
  coord::PoissonSolver poisson;
  poisson.reset();
  GLuint poissonTexture = 0;
  glGenTextures(1, &poissonTexture);
  glBindTexture(GL_TEXTURE_2D, poissonTexture);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, poisson.Ny, poisson.Nx, 0, GL_RGBA,
               GL_UNSIGNED_BYTE, poisson.colorMap.data());
  glBindTexture(GL_TEXTURE_2D, 0);
  int poissonSelectedBC = -1;

  // ── Transmission Line simulator ───────────────────────────────────────
  coord::TLSolver tline;
  tline.reset();

  // ── Camera ────────────────────────────────────────────────────────────
  float cameraYaw = 0.7f;
  float cameraPitch = 0.35f;
  float cameraDistance = 14.0f;
  coord::Vec3 cameraTarget{0.0, 0.0, 0.0};
  bool isOrtho = false; // Numpad 5 toggles ortho/persp

  // ── Panel visibility (T = left, N = right) ────────────────────────────
  bool showLeftPanel = true;
  bool showRightPanel = true;

  // ── Grab mode (G key, Blender-style) ─────────────────────────────────
  bool grabMode = false;
  coord::Vec3 grabSavePos{};

  // ── Display toggles ───────────────────────────────────────────────────
  bool showObjects = true;
  bool showAxes = true;
  bool showGrid = true;
  bool showElectricLines = true;
  bool showMagneticLines = true;

  // ── Field line quality ────────────────────────────────────────────────
  int seedsPerObject = 18;
  float lineStepSize = 0.18f;
  int lineMaxSteps = 100;
  float fieldBounds = 14.0f;
  int arrowEvery = 8;

  // ── Object display ────────────────────────────────────────────────────
  float sphereScale = 1.0f;
  float planeHalfSize = 2.5f;

  // ── Field probe ───────────────────────────────────────────────────────
  int probeMode = 0;
  float probeIn[3] = {2.0f, 0.0f, 0.0f};
  coord::FieldSample probeSample{};
  bool probeHasResult = false;

  // ── Object dragging (left-click + drag in viewport) ───────────────────
  bool isDragging = false;
  int dragIdx = -1;
  coord::Vec3 dragPlaneNormal{0.0, 1.0, 0.0};
  double dragPlaneD = 0.0;
  coord::Vec3 dragOffset{};
  // VP matrix for current frame (populated each render, used for drag)
  coord::Mat4 currentVP = coord::Mat4::identity();

  // ── Simulation time-stepping ──────────────────────────────────────────
  bool isSimulating = false;
  double simTime = 0.0;
  double lastFrameTime = glfwGetTime();

  // ── Global coordinate display mode ────────────────────────────────────
  // 0 = Cartesian, 1 = Spherical, 2 = Cylindrical
  int coordDisplayMode = 0;

  // ── EM Waves ──────────────────────────────────────────────────────────
  std::vector<coord::EMWave> waves;
  int selectedWaveIndex = -1;
  bool showWaves = true;

  // ── Test Particles ────────────────────────────────────────────────────
  std::vector<coord::TestParticle> testParticles;
  int selectedParticle = -1;
  bool showParticles = true;

  // ── Heat Map ──────────────────────────────────────────────────────────
  coord::HeatMap heatMap;

  // ── Gaussian Surface flux integrator ──────────────────────────────────
  coord::GaussSurface gaussSurface;

  // ── Poynting Vector ───────────────────────────────────────────────────
  coord::PoyntingViz poyntingViz;

  // ── Physics options ───────────────────────────────────────────────────
  bool useLorentzForces = false;

  // ── Screenshot state ──────────────────────────────────────────────────
  bool doScreenshot = false;
  char scenePath[256] = "scene.em";
  char ssPath[128] = "screenshot.tga";

  // ── Undo / Redo
  // ────────────────────────────────────────────────────────────────
  std::vector<coord::SceneSnapshot> undoStack, redoStack;

  // snapshot helpers (declared as lambdas after quickAdd to access captures)
  // (see pushUndo/doUndo/doRedo lambdas below)

  // ── File-dialog modal state ──────────────────────────────────────────────
  enum class FileDialogMode { None, Open, Save, ExportCSV };
  FileDialogMode fileDialogMode = FileDialogMode::None;
  char dialogPathBuf[256] = "scene.em";
  // CSV export line endpoints
  float csvFrom[3] = {-5.0f, 0.0f, 0.0f};
  float csvTo[3] = {5.0f, 0.0f, 0.0f};
  int csvSteps = 100;

  // ── Drag snap-to-axis ────────────────────────────────────────────────────
  coord::Vec3 dragStartPos{};
  bool dragSnapped = false; // true once Shift+drag started

  // ── Probe history (|E| and |B| over sim time) ──────────────────────────
  static constexpr int kProbeHistLen = 300;
  std::deque<float> probeHistE, probeHistB;

  // ── Quick-add helper ──────────────────────────────────────────────────
  auto quickAdd = [&](coord::ObjectType type) {
    coord::SimObject o;
    o.type = type;
    o.visible = true;
    o.name = std::string(coord::objectTypeName(type)) + " " +
             std::to_string(simulation.objectCount() + 1);
    o.charge = 1e-6;
    o.linearChargeDensity = 1e-6;
    o.surfaceChargeDensity = 1e-6;
    o.momentStrength = 1.0;
    o.current = 1.0;
    o.length = 4.0;
    o.radius = 0.8;
    o.separation = 0.5;
    o.turns = 20;
    simulation.addObject(o);
    selectedIndex = static_cast<int>(simulation.objectCount()) - 1;
  };

  // ── Undo / Redo lambdas ───────────────────────────────────────────────
  auto snapshotScene = [&]() -> coord::SceneSnapshot {
    coord::SceneSnapshot s;
    s.objects.assign(simulation.getObjects().begin(),
                     simulation.getObjects().end());
    s.waves = waves;
    return s;
  };
  auto pushUndo = [&]() {
    undoStack.push_back(snapshotScene());
    if (undoStack.size() > 64)
      undoStack.erase(undoStack.begin());
    redoStack.clear();
  };
  auto restoreSnapshot = [&](const coord::SceneSnapshot &snap) {
    simulation.clearAll();
    for (const auto &o : snap.objects)
      simulation.addObject(o);
    waves = snap.waves;
    selectedIndex = -1;
    selectedWaveIndex = -1;
  };
  auto doUndo = [&]() {
    if (undoStack.empty())
      return;
    redoStack.push_back(snapshotScene());
    restoreSnapshot(undoStack.back());
    undoStack.pop_back();
  };
  auto doRedo = [&]() {
    if (redoStack.empty())
      return;
    undoStack.push_back(snapshotScene());
    restoreSnapshot(redoStack.back());
    redoStack.pop_back();
  };
  // FDTD preset loader — delegates to presets module
  auto loadFDTDPreset = [&](int id) {
    presets::loadFDTDPreset(id, fdtd, fdtdTexture);
    fdtdSelectedObstacle = -1;
  };
  // ── Laplace / Poisson preset loader — delegates to presets module
  auto loadPoissonPreset = [&](int id) {
    presets::loadPoissonPreset(id, poisson, poissonTexture, poissonSelectedBC);
  };
  // ── Transmission Line presets — delegates to presets module
  auto loadTLPreset = [&](int id) { presets::loadTLPreset(id, tline); };
  // Preset scene loader — delegates to presets module
  auto loadPreset = [&](int id) {
    pushUndo();
    selectedIndex = -1;
    selectedWaveIndex = -1;
    auto result = presets::loadPreset(id, simulation, waves);
    if (result.startSimulating)
      isSimulating = true;
    if (result.enableLorentz)
      useLorentzForces = true;
  };
  // Panel layout constants  (base widths; runtime kLeftW/kRightW computed
  // per-frame)
  static constexpr float kLeftPanelW = 220.0f;
  static constexpr float kRightPanelW = 270.0f;
  const float kProbeH = 186.0f;
  const float kMenuH = 24.0f;
  const ImGuiWindowFlags kFixed =
      ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
      ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBringToFrontOnFocus;

  // ── MAIN LOOP ─────────────────────────────────────────────────────────
  while (!app.shouldClose()) {
    glfwPollEvents();
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    vizrt::processMouseCamera(window, cameraYaw, cameraPitch, cameraDistance,
                              cameraTarget, io.WantCaptureMouse);

    // ── Simulation time-stepping ──────────────────────────────────────
    const double nowT = glfwGetTime();
    const double dt = nowT - lastFrameTime;
    lastFrameTime = nowT;
    if (isSimulating) {
      simTime += dt;
      vizrt::stepTestParticles(testParticles, simulation, dt);
      if (useLorentzForces)
        simulation.stepTimeWithForces(dt);
      else
        simulation.stepTime(dt);
    }

    // ── FDTD time stepping (independent time base) ───────────────────
    if (fdtd.running) {
      for (int fs = 0; fs < fdtd.stepsPerFrame; ++fs)
        fdtd.step();
      fdtd.updateColorMap();
      glBindTexture(GL_TEXTURE_2D, fdtdTexture);
      glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, fdtd.Ny, fdtd.Nx, 0, GL_RGBA,
                   GL_UNSIGNED_BYTE, fdtd.colorMap.data());
      glBindTexture(GL_TEXTURE_2D, 0);
    }

    // ── Laplace/Poisson SOR iteration ────────────────────────────────
    if (poisson.running) {
      poisson.iterate(poisson.iterPerFrame);
      poisson.updateColorMap();
      glBindTexture(GL_TEXTURE_2D, poissonTexture);
      glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, poisson.Ny, poisson.Nx, 0,
                   GL_RGBA, GL_UNSIGNED_BYTE, poisson.colorMap.data());
      glBindTexture(GL_TEXTURE_2D, 0);
    }

    // ── Transmission Line FDTD stepping ──────────────────────────────
    if (tline.running) {
      for (int ts = 0; ts < tline.stepsPerFrame; ++ts)
        tline.step();
      tline.updatePlot();
    }

    // ── Sync wave sources & time into EMSimulation (enables time-varying
    //    E/B in sampleAt, field probe, heat-map and test particles) ──────
    simulation.simTime = simTime;
    simulation.waves.resize(waves.size());
    for (std::size_t wi = 0; wi < waves.size(); ++wi) {
      const coord::EMWave &src = waves[wi];
      coord::PlaneWave &dst = simulation.waves[wi];
      dst.origin = src.origin;
      dst.direction = src.direction;
      dst.ePol = src.ePol;
      dst.frequency = static_cast<double>(src.frequency);
      dst.wavelength = static_cast<double>(src.wavelength);
      dst.amplitude = static_cast<double>(src.amplitude);
      dst.visible = src.visible;
    }

    // ── Keyboard shortcuts ─────────────────────────────────────────
    if (!io.WantCaptureKeyboard) {
      // ── Delete / Undo / Redo / Duplicate / New ────────────────
      if (ImGui::IsKeyPressed(ImGuiKey_Delete) && selectedIndex >= 0 &&
          !grabMode) {
        pushUndo();
        simulation.removeObject(static_cast<std::size_t>(selectedIndex));
        selectedIndex = -1;
      }
      if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Z)) {
        doUndo();
        grabMode = false;
      }
      if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Y)) {
        doRedo();
        grabMode = false;
      }
      if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_D) && selectedIndex >= 0) {
        pushUndo();
        coord::SimObject copy =
            simulation.getObject(static_cast<std::size_t>(selectedIndex));
        copy.position.x += 1.5;
        copy.name += " Copy";
        simulation.addObject(copy);
        selectedIndex = static_cast<int>(simulation.objectCount()) - 1;
      }
      if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_N)) {
        pushUndo();
        simulation.clearAll();
        selectedIndex = -1;
        waves.clear();
        selectedWaveIndex = -1;
        testParticles.clear();
        selectedParticle = -1;
        grabMode = false;
      }

      // ── Panel toggles (Blender: T = left panel, N = right panel) ─
      if (ImGui::IsKeyPressed(ImGuiKey_T) && !grabMode)
        showLeftPanel = !showLeftPanel;
      if (ImGui::IsKeyPressed(ImGuiKey_N) && !io.KeyCtrl && !grabMode)
        showRightPanel = !showRightPanel;

      // ── Numpad / camera views (Blender-style) ─────────────────
      //  1 = Front,  Ctrl+1 = Back
      //  3 = Right,  Ctrl+3 = Left
      //  7 = Top,    Ctrl+7 = Bottom
      //  5 = toggle ortho/persp
      //  2/4/6/8 = rotate 15°
      //  +/- (numpad) = zoom in/out
      //  . (numpad or period) = focus selected
      //  F = frame all objects
      static constexpr float kRot15 = 15.0f * 3.14159265f / 180.0f;
      if (ImGui::IsKeyPressed(ImGuiKey_Keypad1)) {
        if (io.KeyCtrl) {
          cameraYaw = 3.14159265f;
          cameraPitch = 0.0f;
        } // Back
        else {
          cameraYaw = 0.0f;
          cameraPitch = 0.0f;
        } // Front
      }
      if (ImGui::IsKeyPressed(ImGuiKey_Keypad3)) {
        if (io.KeyCtrl) {
          cameraYaw = -1.5707963f;
          cameraPitch = 0.0f;
        } // Left
        else {
          cameraYaw = 1.5707963f;
          cameraPitch = 0.0f;
        } // Right
      }
      if (ImGui::IsKeyPressed(ImGuiKey_Keypad7)) {
        if (io.KeyCtrl) {
          cameraYaw = 0.0f;
          cameraPitch = -1.5607963f;
        } // Bottom
        else {
          cameraYaw = 0.0f;
          cameraPitch = 1.5607963f;
        } // Top
      }
      if (ImGui::IsKeyPressed(ImGuiKey_Keypad5))
        isOrtho = !isOrtho;
      // Rotate view 15° increments
      if (ImGui::IsKeyPressed(ImGuiKey_Keypad8))
        cameraPitch = std::min(1.55f, cameraPitch + kRot15);
      if (ImGui::IsKeyPressed(ImGuiKey_Keypad2))
        cameraPitch = std::max(-1.55f, cameraPitch - kRot15);
      if (ImGui::IsKeyPressed(ImGuiKey_Keypad4))
        cameraYaw -= kRot15;
      if (ImGui::IsKeyPressed(ImGuiKey_Keypad6))
        cameraYaw += kRot15;
      // Zoom
      if (ImGui::IsKeyPressed(ImGuiKey_KeypadAdd))
        cameraDistance *= 0.85f;
      if (ImGui::IsKeyPressed(ImGuiKey_KeypadSubtract))
        cameraDistance *= (1.0f / 0.85f);
      cameraDistance = std::clamp(cameraDistance, 0.5f, 400.0f);

      // ── Focus / Frame ──────────────────────────────────────────
      // '.' or Numpad. → zoom to selected object
      const bool focusKey = ImGui::IsKeyPressed(ImGuiKey_KeypadDecimal) ||
                            ImGui::IsKeyPressed(ImGuiKey_Period);
      if (focusKey && selectedIndex >= 0) {
        cameraTarget =
            simulation.getObject(static_cast<std::size_t>(selectedIndex))
                .position;
        cameraDistance = 8.0f;
      }
      // F → frame all objects (fit everything in view)
      if (ImGui::IsKeyPressed(ImGuiKey_F) && simulation.objectCount() > 0 &&
          !grabMode) {
        coord::Vec3 avg{0, 0, 0};
        float maxD = 0.0f;
        for (std::size_t ii = 0; ii < simulation.objectCount(); ++ii)
          avg = avg + simulation.getObject(ii).position;
        avg = avg * (1.0 / static_cast<double>(simulation.objectCount()));
        for (std::size_t ii = 0; ii < simulation.objectCount(); ++ii) {
          coord::Vec3 d = simulation.getObject(ii).position - avg;
          maxD = std::max(maxD, static_cast<float>(d.length()));
        }
        cameraTarget = avg;
        cameraDistance = std::max(8.0f, maxD * 2.5f);
      }

      // ── Grab mode (G = enter, Escape = cancel, Enter/LMB = confirm) ─
      if (ImGui::IsKeyPressed(ImGuiKey_G) && selectedIndex >= 0 && !grabMode) {
        grabMode = true;
        grabSavePos =
            simulation.getObject(static_cast<std::size_t>(selectedIndex))
                .position;
        pushUndo();
      }
      if (grabMode) {
        if (ImGui::IsKeyPressed(ImGuiKey_Escape)) {
          // Cancel: restore saved position
          simulation.getObject(static_cast<std::size_t>(selectedIndex))
              .position = grabSavePos;
          grabMode = false;
          doUndo(); // pop the pushUndo we did on grab start
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Enter) ||
            ImGui::IsKeyPressed(ImGuiKey_KeypadEnter)) {
          grabMode = false; // confirm
        }
      }
    }

    // ── Object dragging (left-click in viewport, prev-frame VP) ──────
    if (!io.WantCaptureMouse) {
      double mx = 0, my = 0;
      glfwGetCursorPos(window, &mx, &my);
      static double prevMx = 0, prevMy = 0;
      static bool prevLeft = false;
      const bool leftNow =
          glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
      const double deltaMx = mx - prevMx;
      const double deltaMy = my - prevMy;
      prevMx = mx;
      prevMy = my;

      // ── Grab mode (G key): mouse movement moves selected object ──
      if (grabMode && selectedIndex >= 0) {
        coord::SimObject &obj =
            simulation.getObject(static_cast<std::size_t>(selectedIndex));
        // Camera right/up in world space
        const coord::Vec3 eyeDir = {
            std::cos(cameraPitch) * std::cos(cameraYaw), std::sin(cameraPitch),
            std::cos(cameraPitch) * std::sin(cameraYaw)};
        coord::Vec3 cRight = cross({0.0, 1.0, 0.0}, eyeDir);
        if (cRight.length() < 1e-6)
          cRight = {1, 0, 0};
        else
          cRight = cRight.normalized();
        const coord::Vec3 cUp = cross(eyeDir, cRight).normalized();
        const double moveScale = cameraDistance * 0.004;
        // X/Y axis constraint keys
        const bool lockX = ImGui::IsKeyDown(ImGuiKey_X);
        const bool lockY = ImGui::IsKeyDown(ImGuiKey_Y);
        const bool lockZ = ImGui::IsKeyDown(ImGuiKey_Z);
        coord::Vec3 delta =
            cRight * (deltaMx * moveScale) - cUp * (deltaMy * moveScale);
        if (lockX)
          delta = {delta.x, 0, 0};
        else if (lockY)
          delta = {0, delta.y, 0};
        else if (lockZ)
          delta = {0, 0, delta.z};
        obj.position = obj.position + delta;
        // Left-click confirms
        if (leftNow && !prevLeft)
          grabMode = false;
      } else if (leftNow && !prevLeft && !grabMode) {
        // Ray-cast with last frame's VP
        int ww = 0, wh = 0;
        glfwGetFramebufferSize(window, &ww, &wh);
        const coord::Mat4 invVP = coord::Mat4::inverse(currentVP);
        auto [rO, rD] =
            vizrt::rayFromMouse(mx, my, (float)ww, (float)wh, invVP);
        const int hit = vizrt::hitTestObjects(simulation, rO, rD, 1.5);
        if (hit >= 0) {
          pushUndo();
          isDragging = true;
          dragIdx = hit;
          dragSnapped = false;
          coord::SimObject &obj = simulation.getObject((std::size_t)hit);
          dragStartPos = obj.position; // save for Shift-snap
          // Drag plane: camera-facing plane at object depth
          const coord::Vec3 camPos{
              cameraTarget.x +
                  cameraDistance * std::cos(cameraPitch) * std::cos(cameraYaw),
              cameraTarget.y + cameraDistance * std::sin(cameraPitch),
              cameraTarget.z +
                  cameraDistance * std::cos(cameraPitch) * std::sin(cameraYaw)};
          dragPlaneNormal = (camPos - obj.position).normalized();
          dragPlaneD = dot(dragPlaneNormal, obj.position);
          const double t0 =
              vizrt::intersectRayPlane(rO, rD, dragPlaneNormal, dragPlaneD);
          if (t0 > 0)
            dragOffset = obj.position - (rO + rD * t0);
          else
            dragOffset = {};
          selectedIndex = hit;
        }
      } else if (leftNow && isDragging && dragIdx >= 0 && !grabMode) {
        int ww = 0, wh = 0;
        glfwGetFramebufferSize(window, &ww, &wh);
        const coord::Mat4 invVP = coord::Mat4::inverse(currentVP);
        auto [rO, rD] =
            vizrt::rayFromMouse(mx, my, (float)ww, (float)wh, invVP);
        const double t =
            vizrt::intersectRayPlane(rO, rD, dragPlaneNormal, dragPlaneD);
        if (t > 0) {
          coord::Vec3 newPos = rO + rD * t + dragOffset;
          if (io.KeyShift) {
            // Snap to dominant axis from drag start
            const coord::Vec3 base =
                dragSnapped
                    ? simulation.getObject((std::size_t)dragIdx).position
                    : dragStartPos;
            const coord::Vec3 delta = newPos - dragStartPos;
            const double ax = std::abs(delta.x), ay = std::abs(delta.y),
                         az = std::abs(delta.z);
            if (ax >= ay && ax >= az)
              newPos = {dragStartPos.x + delta.x, dragStartPos.y,
                        dragStartPos.z};
            else if (ay >= ax && ay >= az)
              newPos = {dragStartPos.x, dragStartPos.y + delta.y,
                        dragStartPos.z};
            else
              newPos = {dragStartPos.x, dragStartPos.y,
                        dragStartPos.z + delta.z};
            dragSnapped = true;
          } else {
            dragSnapped = false;
          }
          simulation.getObject((std::size_t)dragIdx).position = newPos;
        }
      } else if (!leftNow) {
        isDragging = false;
        dragIdx = -1;
        if (grabMode && prevLeft)
          grabMode = false; // LMB release also confirms
      }
      prevLeft = leftNow;
    } else {
      isDragging = false;
      dragIdx = -1;
    }

    int dispW = 0, dispH = 0;
    glfwGetFramebufferSize(window, &dispW, &dispH);
    const float fw = static_cast<float>(dispW);
    const float fh = static_cast<float>(dispH);
    // Dynamic panel widths — toggled by T / N keys
    const float kLeftW = showLeftPanel ? kLeftPanelW : 0.0f;
    const float kRightW = showRightPanel ? kRightPanelW : 0.0f;
    const float panelH = fh - kMenuH - kProbeH;

    // ── MAIN MENU BAR ──────────────────────────────────────────────────
    if (ImGui::BeginMainMenuBar()) {
      if (ImGui::BeginMenu("File")) {
        // ── Scene open / save ─────────────────────────────────
        if (ImGui::MenuItem("Save Scene", "Ctrl+S")) {
          const char *filt[] = {"*.em"};
          std::string p = fd::saveFileDialog("Save Scene", scenePath, "*.em",
                                             "Coordinate scene (*.em)");
          if (!p.empty()) {
            // Ensure .em extension
            if (p.size() < 3 || p.substr(p.size() - 3) != ".em")
              p += ".em";
            std::strncpy(scenePath, p.c_str(), sizeof(scenePath) - 1);
            sceneio::saveScene(scenePath, simulation, waves);
          }
        }
        if (ImGui::MenuItem("Open Scene", "Ctrl+O")) {
          std::string p = fd::openFileDialog("Open Scene", scenePath, "*.em",
                                             "Coordinate scene (*.em)");
          if (!p.empty()) {
            pushUndo();
            std::strncpy(scenePath, p.c_str(), sizeof(scenePath) - 1);
            sceneio::loadScene(scenePath, simulation, waves);
            selectedIndex = -1;
            selectedWaveIndex = -1;
          }
        }
        ImGui::Separator();
        // ── Presets ───────────────────────────────────────────
        if (ImGui::BeginMenu("Load Preset")) {
          if (ImGui::MenuItem("Two Point Charges"))
            loadPreset(0);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "A +1 uC and -1 uC point charge 4 m apart.\n"
                "Shows the classic dipole electric field pattern\n"
                "with field lines running from + to -.");
          if (ImGui::MenuItem("Parallel Plate Capacitor"))
            loadPreset(1);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Two infinite planes with equal and opposite\n"
                              "surface charge densities, 2 m apart.\n"
                              "Produces a uniform E-field between the plates.");
          if (ImGui::MenuItem("Solenoid"))
            loadPreset(2);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "A 20-turn solenoid (I = 5 A, R = 1 m, L = 5 m).\n"
                "Generates a strong uniform B-field inside the coil\n"
                "and a weak dipole-like field outside.");
          if (ImGui::MenuItem("Electric Dipole"))
            loadPreset(3);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "An electric dipole: two opposite charges 1.5 m apart.\n"
                "Classic 1/r^3 far-field with toroidal-lobe E pattern.\n"
                "Good for studying near- and far-field structure.");
          if (ImGui::MenuItem("Dipole Antenna + EM Wave"))
            loadPreset(4);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "A small dipole antenna with a co-propagating plane wave.\n"
                "Turn on 'Show EM Waves' and 'Poynting Vectors' to see\n"
                "the Poynting flux S = E x B / mu0 flowing along +X.\n"
                "Run the simulation to observe the time-varying fields.");
          ImGui::Separator();
          ImGui::TextDisabled("Demo Scenes");
          if (ImGui::MenuItem("Helmholtz Coil"))
            loadPreset(5);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Two coaxial solenoids separated by their radius.\n"
                "Produces a highly uniform B-field in the gap.\n"
                "Enable B-field lines to see the parallel flux.");
          if (ImGui::MenuItem("Charged Particle in Uniform B"))
            loadPreset(6);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "A moving charged particle in a uniform B-field.\n"
                "Demonstrates circular orbit from F = qv x B.\n"
                "Simulation starts automatically — watch the orbit!");
          if (ImGui::MenuItem("Bar Magnet Pair"))
            loadPreset(7);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Two aligned bar magnets (N-S configuration).\n"
                "B-field lines show reinforcement between poles.\n"
                "Demonstrates dipole-dipole magnetic interaction.");
          if (ImGui::MenuItem("Faraday's Law: AC Solenoid"))
            loadPreset(8);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Solenoid with AC-modulated current (0.5 Hz, 5 A peak).\n"
                "B-field oscillates in time — demonstrates Faraday's Law.\n"
                "Run simulation and watch field lines reverse direction.");
          if (ImGui::MenuItem("Biot-Savart: Two Parallel Wires"))
            loadPreset(9);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Two parallel current-carrying wires (same direction).\n"
                "B-field lines form figure-8 between the wires.\n"
                "Same-direction currents attract (Ampere force).");
          if (ImGui::MenuItem("Gauss's Law Demo"))
            loadPreset(10);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "A +2 uC charged sphere at the origin + a -1 uC\n"
                "external charge at x=6. Enable Gauss's Law surface\n"
                "(Visualization tab) and verify Q_enc = 2 uC.");
          if (ImGui::MenuItem("Superposition: Quadrupole"))
            loadPreset(11);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Four point charges in +/-/+/- square arrangement.\n"
                "Shows electric quadrupole field pattern with 4-fold\n"
                "symmetry and rapid 1/r^4 falloff.");
          if (ImGui::MenuItem("Wire + Magnet Interaction"))
            loadPreset(12);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "A current wire and a bar magnet side by side.\n"
                "Shows the superposition of two B-field sources:\n"
                "concentric circles (wire) + dipole loops (magnet).");
          ImGui::Separator();
          ImGui::TextDisabled("FDTD presets");
          if (ImGui::MenuItem("FDTD: Point Source"))
            loadFDTDPreset(0);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "A single soft point source radiating into free space.\n"
                "CPML boundaries absorb all outgoing waves cleanly.\n"
                "Good starting point — no reflections.");
          if (ImGui::MenuItem("FDTD: Double Slit"))
            loadFDTDPreset(1);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Young's double-slit experiment for EM waves.\n"
                "A PEC barrier with two small apertures; the wave\n"
                "diffracts and produces interference fringes on the\n"
                "right side. Observe the constructive/destructive pattern.");
          if (ImGui::MenuItem("FDTD: Parallel-Plate Waveguide"))
            loadFDTDPreset(2);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "A TM waveguide formed by two PEC plates top and bottom.\n"
                "The source launches a guided mode; energy propagates\n"
                "between the plates with no radiation escape.");
          if (ImGui::MenuItem("FDTD: Dielectric Lens"))
            loadFDTDPreset(3);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "A rectangular dielectric block (eps_r=4) acts as a\n"
                "focusing lens. Wavefronts slow inside the dielectric,\n"
                "bending toward the optical axis on exit (Snell's law).");
          if (ImGui::MenuItem("FDTD: Cavity Resonator"))
            loadFDTDPreset(4);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "A closed PEC rectangular cavity excited by a Gaussian\n"
                "pulse. The pulse rings down into standing-wave resonant\n"
                "modes (TMmn). Watch the Ez pattern build up over time.\n"
                "Increase Steps/Frame in the FDTD tab to speed it up.");
          if (ImGui::MenuItem("FDTD: Reflection & Refraction"))
            loadFDTDPreset(5);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Normal-incidence plane wave hitting an eps_r=4 dielectric.\n"
                "Reflected wave (~11%% power) travels back in free space.\n"
                "Transmitted wave has half the wavelength (n=2).\n"
                "Module 3: Fresnel coefficients, Snell's law.");
          if (ImGui::MenuItem("FDTD: Skin Depth in Conductor"))
            loadFDTDPreset(6);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Plane wave hitting a lossy conductor (sigma=5 S/m).\n"
                "Ez decays exponentially: e^(-x/delta).\n"
                "delta = 1/sqrt(pi*f*mu0*sigma) ~ 0.36m.\n"
                "Module 3: Depth of penetration, skin effect.");
          ImGui::Separator();
          ImGui::TextDisabled("Laplace / Poisson presets");
          if (ImGui::MenuItem("Laplace: Parallel-Plate Capacitor"))
            loadPoissonPreset(0);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Two conductor bars at +1V and -1V.\n"
                "Shows uniform field between plates + fringing at edges.\n"
                "Module 2: Boundary Conditions, Capacitance.");
          if (ImGui::MenuItem("Laplace: Coaxial Cable"))
            loadPoissonPreset(1);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Inner conductor at +1V, outer boundary at 0V.\n"
                "The 1/r potential matches analytical coax solution.\n"
                "Module 2: Capacitance of coaxial line.");
          if (ImGui::MenuItem("Laplace: Fringing Fields"))
            loadPoissonPreset(2);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Two offset plates show strong fringing at edges.\n"
                "Module 2: Real capacitor vs ideal.");
          if (ImGui::MenuItem("Poisson: Point Charge"))
            loadPoissonPreset(3);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Point charge at centre (rho != 0).\n"
                "Solves full Poisson equation; 1/r potential and\n"
                "radial E verify Coulomb's Law. Module 2: Poisson eq.");
          ImGui::Separator();
          ImGui::TextDisabled("Transmission Line presets");
          if (ImGui::MenuItem("TLine: Matched Load"))
            loadTLPreset(0);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "Gaussian-modulated pulse on a matched line (Gamma=0).\n"
                "Pulse travels forward with no reflection.\n"
                "Module 3: Characteristic impedance, Z0.");
          if (ImGui::MenuItem("TLine: Open Circuit"))
            loadTLPreset(1);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "CW source into an open-circuit load (Gamma=+1).\n"
                "Full reflection → standing wave, SWR=infinity.\n"
                "Module 3: Reflection coefficient.");
          if (ImGui::MenuItem("TLine: Short Circuit"))
            loadTLPreset(2);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip(
                "CW source into a short-circuit load (Gamma=-1).\n"
                "Voltage node at the load end, SWR=infinity.\n"
                "Module 3: Voltage standing wave.");
          if (ImGui::MenuItem("TLine: Resistive Mismatch"))
            loadTLPreset(3);
          if (ImGui::IsItemHovered())
            ImGui::SetTooltip("CW into ZL=2*Z0  =>  Gamma=+1/3, SWR=2.\n"
                              "Partial reflection shows amplitude modulation.\n"
                              "Module 3: VSWR, impedance matching.");
          ImGui::EndMenu();
        }
        ImGui::Separator();
        // ── CSV export ────────────────────────────────────────
        if (ImGui::BeginMenu("Export CSV...")) {
          ImGui::TextColored({0.6f, 0.85f, 1.0f, 1.0f},
                             "Sample E/B along a line");
          ImGui::Separator();
          ImGui::SetNextItemWidth(150);
          ImGui::InputFloat3("From (m)", csvFrom);
          ImGui::SetNextItemWidth(150);
          ImGui::InputFloat3("To   (m)", csvTo);
          ImGui::SetNextItemWidth(90);
          ImGui::InputInt("Steps", &csvSteps);
          if (csvSteps < 2)
            csvSteps = 2;
          ImGui::Spacing();
          if (ImGui::Button("Choose file & export...")) {
            std::string p = fd::saveFileDialog("Export CSV", "fields.csv",
                                               "*.csv", "CSV files (*.csv)");
            if (!p.empty()) {
              if (p.size() < 4 || p.substr(p.size() - 4) != ".csv")
                p += ".csv";
              std::ofstream csvFile(p);
              csvFile << "x,y,z,Ex,Ey,Ez,|E|,Bx,By,Bz,|B|\n";
              for (int si = 0; si < csvSteps; ++si) {
                const float frac = static_cast<float>(si) / (csvSteps - 1);
                coord::Vec3 pt{
                    static_cast<double>(csvFrom[0] +
                                        frac * (csvTo[0] - csvFrom[0])),
                    static_cast<double>(csvFrom[1] +
                                        frac * (csvTo[1] - csvFrom[1])),
                    static_cast<double>(csvFrom[2] +
                                        frac * (csvTo[2] - csvFrom[2]))};
                auto fs = simulation.sampleAt(pt);
                csvFile << pt.x << ',' << pt.y << ',' << pt.z << ','
                        << fs.electric.x << ',' << fs.electric.y << ','
                        << fs.electric.z << ',' << fs.electric.length() << ','
                        << fs.magnetic.x << ',' << fs.magnetic.y << ','
                        << fs.magnetic.z << ',' << fs.magnetic.length() << '\n';
              }
            }
          }
          ImGui::EndMenu();
        }
        ImGui::Separator();
        // ── Screenshot ────────────────────────────────────────
        if (ImGui::MenuItem("Export Screenshot...")) {
          std::string p = fd::saveFileDialog("Save Screenshot", ssPath,
                                             "*.tga *.png", "Image files");
          if (!p.empty()) {
            std::strncpy(ssPath, p.c_str(), sizeof(ssPath) - 1);
            doScreenshot = true;
          }
        }
        ImGui::Separator();
        if (ImGui::MenuItem("New Scene", "Ctrl+N")) {
          pushUndo();
          simulation.clearAll();
          selectedIndex = -1;
          waves.clear();
          selectedWaveIndex = -1;
          testParticles.clear();
          selectedParticle = -1;
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Exit"))
          glfwSetWindowShouldClose(window, GLFW_TRUE);
        ImGui::EndMenu();
      }
      if (ImGui::BeginMenu("Objects")) {
        if (ImGui::MenuItem("Add Point Charge"))
          quickAdd(coord::ObjectType::PointCharge);
        if (ImGui::MenuItem("Add Charged Sphere"))
          quickAdd(coord::ObjectType::ChargedSphere);
        if (ImGui::MenuItem("Add Plane Sheet"))
          quickAdd(coord::ObjectType::InfinitePlane);
        if (ImGui::MenuItem("Add Line Charge (Infinite)"))
          quickAdd(coord::ObjectType::LineCharge);
        if (ImGui::MenuItem("Add Finite Line Charge"))
          quickAdd(coord::ObjectType::FiniteLineCharge);
        if (ImGui::MenuItem("Add Electric Dipole"))
          quickAdd(coord::ObjectType::ElectricDipole);
        if (ImGui::MenuItem("Add Bar Magnet"))
          quickAdd(coord::ObjectType::Magnet);
        if (ImGui::MenuItem("Add Current Wire"))
          quickAdd(coord::ObjectType::CurrentWire);
        if (ImGui::MenuItem("Add Solenoid"))
          quickAdd(coord::ObjectType::Solenoid);
        ImGui::Separator();
        if (ImGui::MenuItem("Remove Selected", "Del", false,
                            selectedIndex >= 0)) {
          pushUndo();
          simulation.removeObject(static_cast<std::size_t>(selectedIndex));
          selectedIndex = -1;
        }
        if (ImGui::MenuItem("Duplicate Selected", "Ctrl+D", false,
                            selectedIndex >= 0)) {
          pushUndo();
          coord::SimObject copy =
              simulation.getObject(static_cast<std::size_t>(selectedIndex));
          copy.position.x += 1.5;
          copy.name += " Copy";
          simulation.addObject(copy);
          selectedIndex = static_cast<int>(simulation.objectCount()) - 1;
        }
        if (ImGui::MenuItem("Clear All")) {
          pushUndo();
          simulation.clearAll();
          selectedIndex = -1;
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Undo", "Ctrl+Z", false, !undoStack.empty()))
          doUndo();
        if (ImGui::MenuItem("Redo", "Ctrl+Y", false, !redoStack.empty()))
          doRedo();
        ImGui::EndMenu();
      }
      if (ImGui::BeginMenu("View")) {
        ImGui::MenuItem("Show Objects", nullptr, &showObjects);
        ImGui::MenuItem("Show Axes", nullptr, &showAxes);
        ImGui::MenuItem("Show Grid", nullptr, &showGrid);
        ImGui::MenuItem("Show Electric Lines", nullptr, &showElectricLines);
        ImGui::MenuItem("Show Magnetic Lines", nullptr, &showMagneticLines);
        ImGui::MenuItem("Show EM Waves", nullptr, &showWaves);
        ImGui::Separator();
        if (ImGui::MenuItem("Reset Camera")) {
          cameraYaw = 0.7f;
          cameraPitch = 0.35f;
          cameraDistance = 14.0f;
          cameraTarget = {0, 0, 0};
        }
        if (ImGui::MenuItem("Top View")) {
          cameraYaw = 0.0f;
          cameraPitch = 1.55f;
        }
        if (ImGui::MenuItem("Front View")) {
          cameraYaw = 0.0f;
          cameraPitch = 0.0f;
        }
        if (ImGui::MenuItem("Side View")) {
          cameraYaw = 1.57f;
          cameraPitch = 0.0f;
        }
        ImGui::EndMenu();
      }
      if (ImGui::BeginMenu("Simulation")) {
        ImGui::TextColored({0.4f, 0.9f, 0.5f, 1.0f}, "Time Simulation");
        ImGui::Text("Sim time: %.3f s", simTime);
        if (isSimulating) {
          if (ImGui::MenuItem("Stop Simulation"))
            isSimulating = false;
        } else {
          if (ImGui::MenuItem("Run Simulation"))
            isSimulating = true;
        }
        if (ImGui::MenuItem("Reset Sim Time")) {
          simTime = 0.0;
          isSimulating = false;
        }
        ImGui::Separator();
        ImGui::MenuItem("Lorentz Forces (Objects)", nullptr, &useLorentzForces);
        ImGui::TextDisabled("Enables F=q(E+vxB) between charged objects");
        ImGui::Separator();
        ImGui::Text("Field Line Quality");
        ImGui::SetNextItemWidth(170);
        ImGui::SliderInt("Seeds / Object", &seedsPerObject, 4, 48);
        ImGui::SetNextItemWidth(170);
        ImGui::SliderFloat("Step Size", &lineStepSize, 0.04f, 0.50f, "%.3f");
        ImGui::SetNextItemWidth(170);
        ImGui::SliderInt("Max Steps", &lineMaxSteps, 20, 400);
        ImGui::SetNextItemWidth(170);
        ImGui::SliderFloat("Bounds (m)", &fieldBounds, 2.0f, 50.0f);
        ImGui::SetNextItemWidth(170);
        ImGui::SliderInt("Arrow Spacing", &arrowEvery, 2, 20);
        ImGui::EndMenu();
      }
      if (ImGui::BeginMenu("Help")) {
        ImGui::TextColored({0.50f, 0.82f, 1.0f, 1.0f}, "Coordinate");
        ImGui::TextDisabled("EM Field Visualizer & Simulator");
        ImGui::Separator();
        ImGui::TextDisabled("Right-drag       Orbit camera");
        ImGui::TextDisabled("Middle-drag      Pan camera");
        ImGui::TextDisabled("Scroll Wheel     Zoom in / out");
        ImGui::TextDisabled("Left-click       Select / drag object");
        ImGui::TextDisabled("Shift+drag       Snap to axis");
        ImGui::TextDisabled("Del key          Remove selected object");
        ImGui::TextDisabled("Ctrl+D           Duplicate selected");
        ImGui::TextDisabled("Ctrl+Z / Ctrl+Y  Undo / Redo");
        ImGui::TextDisabled("Ctrl+N           New scene");
        ImGui::EndMenu();
      }
      // Quick-add toolbar strip inside menu bar
      ImGui::Text("|");
      ImGui::PushStyleColor(ImGuiCol_Button,
                            ImVec4(0.12f, 0.28f, 0.52f, 0.95f));
      if (ImGui::SmallButton("+ Point"))
        quickAdd(coord::ObjectType::PointCharge);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Add Point Charge");
      ImGui::SameLine();
      if (ImGui::SmallButton("+ Sphere"))
        quickAdd(coord::ObjectType::ChargedSphere);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Add Charged Sphere");
      ImGui::SameLine();
      if (ImGui::SmallButton("+ Plane"))
        quickAdd(coord::ObjectType::InfinitePlane);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Add Infinite Plane Sheet");
      ImGui::SameLine();
      if (ImGui::SmallButton("+ InfLine"))
        quickAdd(coord::ObjectType::LineCharge);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Add Infinite Line Charge");
      ImGui::SameLine();
      if (ImGui::SmallButton("+ FinLine"))
        quickAdd(coord::ObjectType::FiniteLineCharge);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Add Finite Line Charge");
      ImGui::SameLine();
      if (ImGui::SmallButton("+ Dipole"))
        quickAdd(coord::ObjectType::ElectricDipole);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Add Electric Dipole");
      ImGui::SameLine();
      if (ImGui::SmallButton("+ Magnet"))
        quickAdd(coord::ObjectType::Magnet);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Add Bar Magnet");
      ImGui::SameLine();
      if (ImGui::SmallButton("+ Wire"))
        quickAdd(coord::ObjectType::CurrentWire);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Add Current Wire (Biot-Savart)");
      ImGui::SameLine();
      if (ImGui::SmallButton("+ Solenoid"))
        quickAdd(coord::ObjectType::Solenoid);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Add Solenoid Coil");
      ImGui::PopStyleColor();
      // Simulation controls
      ImGui::SameLine(0, 16);
      if (isSimulating) {
        ImGui::PushStyleColor(ImGuiCol_Button,
                              ImVec4(0.55f, 0.12f, 0.12f, 0.9f));
        if (ImGui::SmallButton("  Stop  "))
          isSimulating = false;
        ImGui::PopStyleColor();
      } else {
        ImGui::PushStyleColor(ImGuiCol_Button,
                              ImVec4(0.12f, 0.46f, 0.22f, 0.9f));
        if (ImGui::SmallButton("  Run   "))
          isSimulating = true;
        ImGui::PopStyleColor();
      }
      ImGui::SameLine();
      if (ImGui::SmallButton("Reset t")) {
        simTime = 0.0;
        isSimulating = false;
        probeHistE.clear();
        probeHistB.clear();
      }
      ImGui::SameLine(0, 12);
      // Undo / Redo toolbar buttons
      {
        const bool canU = !undoStack.empty();
        const bool canR = !redoStack.empty();
        if (!canU)
          ImGui::BeginDisabled();
        if (ImGui::SmallButton("Undo"))
          doUndo();
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("Undo  (Ctrl+Z)");
        if (!canU)
          ImGui::EndDisabled();
        ImGui::SameLine();
        if (!canR)
          ImGui::BeginDisabled();
        if (ImGui::SmallButton("Redo"))
          doRedo();
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("Redo  (Ctrl+Y)");
        if (!canR)
          ImGui::EndDisabled();
      }
      ImGui::SameLine();
      ImGui::TextColored({0.4f, 0.9f, 0.5f, 1.0f}, " t=%.2fs", (float)simTime);
      // FPS counter at the right end
      {
        static double fpsAccum = 0.0;
        static int fpsCount = 0;
        static float fpsDisplay = 0.0f;
        fpsAccum += dt;
        fpsCount++;
        if (fpsAccum >= 0.4) {
          fpsDisplay = static_cast<float>(fpsCount / fpsAccum);
          fpsAccum = 0.0;
          fpsCount = 0;
        }
        const float avail = ImGui::GetContentRegionAvail().x;
        if (avail > 40.0f) {
          ImGui::SameLine(0, avail - 72.0f);
          ImGui::TextColored(
              fpsDisplay >= 55.0f   ? ImVec4{0.3f, 0.85f, 0.45f, 1.0f}
              : fpsDisplay >= 30.0f ? ImVec4{0.9f, 0.75f, 0.2f, 1.0f}
                                    : ImVec4{0.9f, 0.3f, 0.2f, 1.0f},
              "%.0f fps", fpsDisplay);
        }
      }
      ImGui::EndMainMenuBar();
    }

    // ── SCENE HIERARCHY (left panel) ───────────────────────────────────
    ImGui::SetNextWindowPos(ImVec2(0.0f, kMenuH));
    ImGui::SetNextWindowSize(ImVec2(kLeftW, panelH));
    ImGui::Begin("Scene##panel", nullptr, kFixed);

    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.50f, 0.82f, 1.0f, 1.0f));
    ImGui::Text("SCENE HIERARCHY");
    ImGui::PopStyleColor();
    ImGui::TextDisabled("Right-drag: orbit   Mid-drag: pan   Scroll: zoom");
    ImGui::Separator();

    if (simulation.objectCount() == 0) {
      ImGui::TextDisabled("  (empty)");
      ImGui::TextDisabled("  Use toolbar or Objects menu");
    } else {
      ImGui::BeginChild("##objList", ImVec2(0, -38), true);
      const std::size_t cnt = simulation.objectCount();
      for (std::size_t i = 0; i < cnt; ++i) {
        coord::SimObject &obj = simulation.getObject(i);
        ImGui::PushID(static_cast<int>(i));
        // Visibility checkbox
        if (ImGui::Checkbox("##v", &obj.visible)) { /* live update */
        }
        ImGui::SameLine();
        // Selectable row with type in prefix
        const bool sel = (selectedIndex == static_cast<int>(i));
        char lbl[80];
        std::snprintf(lbl, sizeof(lbl), "[%s] %s",
                      coord::objectTypeName(obj.type), obj.name.c_str());
        if (ImGui::Selectable(lbl, sel, ImGuiSelectableFlags_None,
                              ImVec2(0, 0)))
          selectedIndex = static_cast<int>(i);
        // Delete button at far right
        ImGui::SameLine(ImGui::GetWindowWidth() - 30.0f);
        if (ImGui::SmallButton("X")) {
          pushUndo();
          simulation.removeObject(i);
          if (selectedIndex == static_cast<int>(i))
            selectedIndex = -1;
          else if (selectedIndex > static_cast<int>(i))
            --selectedIndex;
          ImGui::PopID();
          break;
        }
        ImGui::PopID();
      }
      ImGui::EndChild();
    }
    if (ImGui::Button("Clear All", ImVec2(-1, 0))) {
      pushUndo();
      simulation.clearAll();
      selectedIndex = -1;
    }
    ImGui::End();

    // ── INSPECTOR (right panel: Properties + Visualization tabs) ────────
    ImGui::SetNextWindowPos(ImVec2(fw - kRightW, kMenuH));
    ImGui::SetNextWindowSize(ImVec2(kRightW, panelH));
    ImGui::Begin("Inspector##panel", nullptr, kFixed);

    if (ImGui::BeginTabBar("##tabs")) {

      // ── PROPERTIES TAB ────────────────────────────────────────────
      if (ImGui::BeginTabItem("Properties")) {
        const bool valid =
            selectedIndex >= 0 &&
            selectedIndex < static_cast<int>(simulation.objectCount());
        if (!valid) {
          ImGui::Spacing();
          ImGui::Spacing();
          ImGui::TextColored({0.50f, 0.82f, 1.0f, 0.7f},
                             "   No object selected");
          ImGui::Spacing();
          ImGui::TextDisabled(
              "  Click an item in the scene\n  hierarchy to inspect it.");
          ImGui::Spacing();
          ImGui::TextDisabled("  Use the toolbar buttons or the\n  Objects "
                              "menu to add sources.");
        } else {
          coord::SimObject &o =
              simulation.getObject(static_cast<std::size_t>(selectedIndex));

          ImGui::TextColored({0.4f, 0.9f, 0.5f, 1.0f}, "%s",
                             coord::objectTypeName(o.type));
          ImGui::Separator();

          // Name
          static char nameBuf[64] = {};
          std::strncpy(nameBuf, o.name.c_str(), 63);
          if (ImGui::InputText("Name##nm", nameBuf, 64))
            o.name = nameBuf;
          ImGui::Checkbox("Visible##vis", &o.visible);
          ImGui::Spacing();

          // ── Position (all types) ──────────────────────────────
          ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Position");
          // Coordinate system display selector
          static const char *cdModes[] = {"Cartesian (x,y,z)",
                                          "Spherical (r,\xce\xb8,\xcf\x86)",
                                          "Cylindrical (\xcf\x81,\xcf\x86,z)"};
          ImGui::SetNextItemWidth(-1);
          ImGui::Combo("##cdm", &coordDisplayMode, cdModes, 3);
          if (coordDisplayMode == 0) {
            float pos[3] = {(float)o.position.x, (float)o.position.y,
                            (float)o.position.z};
            if (ImGui::InputFloat3("x y z##pos", pos))
              o.position = {pos[0], pos[1], pos[2]};
          } else if (coordDisplayMode == 1) {
            const auto sph = coord::cartesianToSpherical(o.position);
            float sv[3] = {(float)sph.r, (float)sph.theta, (float)sph.phi};
            if (ImGui::InputFloat3("r \xce\xb8 \xcf\x86##pos", sv)) {
              coord::Spherical ns{sv[0], sv[1], sv[2]};
              o.position = coord::sphericalToCartesian(ns);
            }
            ImGui::TextDisabled(
                "  r=%.3f  \xce\xb8=%.2f\xc2\xb0  \xcf\x86=%.2f\xc2\xb0",
                (float)sph.r, (float)(sph.theta * 180.0 / vizrt::kPi),
                (float)(sph.phi * 180.0 / vizrt::kPi));
          } else {
            const auto cyl = coord::cartesianToCylindrical(o.position);
            float cv[3] = {(float)cyl.rho, (float)cyl.phi, (float)cyl.z};
            if (ImGui::InputFloat3("\xcf\x81 \xcf\x86 z##pos", cv)) {
              coord::Cylindrical nc{cv[0], cv[1], cv[2]};
              o.position = coord::cylindricalToCartesian(nc);
            }
            ImGui::TextDisabled(
                "  \xcf\x81=%.3f  \xcf\x86=%.2f\xc2\xb0  z=%.3f",
                (float)cyl.rho, (float)(cyl.phi * 180.0 / vizrt::kPi),
                (float)cyl.z);
          }

          // ── Axis direction (line/wire/dipole) ────────────────
          const bool hasAxis = o.type == coord::ObjectType::LineCharge ||
                               o.type == coord::ObjectType::FiniteLineCharge ||
                               o.type == coord::ObjectType::ElectricDipole ||
                               o.type == coord::ObjectType::CurrentWire;
          if (hasAxis) {
            ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Axis Direction");
            float dir[3] = {(float)o.direction.x, (float)o.direction.y,
                            (float)o.direction.z};
            if (ImGui::InputFloat3("##dir", dir))
              o.direction = coord::Vec3{dir[0], dir[1], dir[2]}.normalized();
          }

          // ── Sheet normal ─────────────────────────────────────
          if (o.type == coord::ObjectType::InfinitePlane) {
            ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Surface Normal");
            float nrm[3] = {(float)o.normal.x, (float)o.normal.y,
                            (float)o.normal.z};
            if (ImGui::InputFloat3("##nrm", nrm))
              o.normal = coord::Vec3{nrm[0], nrm[1], nrm[2]}.normalized();
          }

          // ── Velocity (moving charge → B field) ───────────────
          if (o.type == coord::ObjectType::PointCharge ||
              o.type == coord::ObjectType::ChargedSphere) {
            ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f},
                               "Velocity  (B-field source)");
            float vel[3] = {(float)o.velocity.x, (float)o.velocity.y,
                            (float)o.velocity.z};
            if (ImGui::InputFloat3("##vel", vel))
              o.velocity = {vel[0], vel[1], vel[2]};
          }

          ImGui::Spacing();
          ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Parameters");
          ImGui::Separator();

          // Point / sphere / dipole charge
          if (o.type == coord::ObjectType::PointCharge ||
              o.type == coord::ObjectType::ChargedSphere ||
              o.type == coord::ObjectType::ElectricDipole) {
            float q = (float)o.charge;
            if (ImGui::DragFloat("Charge  q (C)", &q, 1e-7f, -1e-3f, 1e-3f,
                                 "%.4e"))
              o.charge = q;
          }
          // Sphere radius
          if (o.type == coord::ObjectType::ChargedSphere) {
            float r = (float)o.radius;
            if (ImGui::DragFloat("Radius (m)", &r, 0.05f, 0.05f, 20.0f, "%.3f"))
              o.radius = r;
          }
          // Plane surface charge density
          if (o.type == coord::ObjectType::InfinitePlane) {
            float s = (float)o.surfaceChargeDensity;
            if (ImGui::DragFloat("σ  (C/m²)", &s, 1e-7f, -1e-3f, 1e-3f, "%.4e"))
              o.surfaceChargeDensity = s;
          }
          // Linear charge density
          if (o.type == coord::ObjectType::LineCharge ||
              o.type == coord::ObjectType::FiniteLineCharge) {
            float lam = (float)o.linearChargeDensity;
            if (ImGui::DragFloat("λ  (C/m)", &lam, 1e-7f, -1e-3f, 1e-3f,
                                 "%.4e"))
              o.linearChargeDensity = lam;
          }
          // Length
          if (o.type == coord::ObjectType::FiniteLineCharge ||
              o.type == coord::ObjectType::CurrentWire ||
              o.type == coord::ObjectType::Magnet) {
            float len = (float)o.length;
            if (ImGui::DragFloat("Length (m)", &len, 0.1f, 0.1f, 100.0f,
                                 "%.2f"))
              o.length = len;
          }
          // Dipole separation
          if (o.type == coord::ObjectType::ElectricDipole) {
            float sep = (float)o.separation;
            if (ImGui::DragFloat("Separation (m)", &sep, 0.02f, 0.02f, 20.0f,
                                 "%.3f"))
              o.separation = sep;
          }
          // Magnetic dipole moment
          if (o.type == coord::ObjectType::Magnet) {
            float md[3] = {(float)o.momentDir.x, (float)o.momentDir.y,
                           (float)o.momentDir.z};
            if (ImGui::InputFloat3("Moment dir", &md[0]))
              o.momentDir = coord::Vec3{md[0], md[1], md[2]}.normalized();
            float ms = (float)o.momentStrength;
            if (ImGui::DragFloat("Moment (A·m²)", &ms, 0.05f, 0.0f, 1e6f,
                                 "%.3f"))
              o.momentStrength = ms;
          }
          // Current wire
          if (o.type == coord::ObjectType::CurrentWire) {
            float cur = (float)o.current;
            if (ImGui::DragFloat("Current  I (A)", &cur, 0.1f, -1e4f, 1e4f,
                                 "%.2f"))
              o.current = cur;
          }
          // Solenoid
          if (o.type == coord::ObjectType::Solenoid) {
            float cur = (float)o.current;
            if (ImGui::DragFloat("Current  I (A)##sol", &cur, 0.1f, -1e4f, 1e4f,
                                 "%.2f"))
              o.current = cur;
            float r = (float)o.radius;
            if (ImGui::DragFloat("Coil Radius (m)##sol", &r, 0.05f, 0.1f, 20.0f,
                                 "%.3f"))
              o.radius = r;
            float len = (float)o.length;
            if (ImGui::DragFloat("Length (m)##sol", &len, 0.1f, 0.1f, 100.0f,
                                 "%.2f"))
              o.length = len;
            int t = o.turns;
            if (ImGui::DragInt("Turns N", &t, 1, 2, 300))
              o.turns = t;
            ImGui::Checkbox("AC Modulation##solac", &o.acEnabled);
            if (o.acEnabled) {
              float af = (float)o.acFrequency;
              if (ImGui::DragFloat("AC Freq (Hz)##solaf", &af, 0.05f, 0.01f,
                                   100.0f, "%.2f"))
                o.acFrequency = af;
              float aa = (float)o.acAmplitude;
              if (ImGui::DragFloat("AC Amp (A)##solaa", &aa, 0.1f, 0.0f, 1e4f,
                                   "%.2f"))
                o.acAmplitude = aa;
              ImGui::TextDisabled("  I(t)=%.2f·sin(2π·%.2f·t)",
                                  (float)o.acAmplitude, (float)o.acFrequency);
            }
          }
          // Mass (for Lorentz force simulation)
          if (o.type == coord::ObjectType::PointCharge ||
              o.type == coord::ObjectType::ChargedSphere) {
            float m = (float)o.mass;
            if (ImGui::DragFloat("Mass (kg)##m", &m, 1e-13f, 1e-20f, 1.0f,
                                 "%.3e"))
              o.mass = (double)m;
          }

          ImGui::Spacing();
          ImGui::Separator();
          if (ImGui::Button("Duplicate", ImVec2(120, 0))) {
            pushUndo();
            coord::SimObject copy = o;
            copy.name += " copy";
            copy.position.x += 1.5;
            simulation.addObject(copy);
            selectedIndex = static_cast<int>(simulation.objectCount() - 1);
          }
          ImGui::SameLine();
          ImGui::PushStyleColor(ImGuiCol_Button, {0.5f, 0.1f, 0.1f, 0.9f});
          if (ImGui::Button("Delete", ImVec2(-1, 0))) {
            pushUndo();
            simulation.removeObject(static_cast<std::size_t>(selectedIndex));
            selectedIndex = -1;
          }
          ImGui::PopStyleColor();
        }
        ImGui::EndTabItem();
      }

      // ── VISUALIZATION TAB ──────────────────────────────────────────
      if (ImGui::BeginTabItem("Visualization")) {
        // ── Display ──────────────────────────────────────────────
        if (ImGui::CollapsingHeader("Display",
                                    ImGuiTreeNodeFlags_DefaultOpen)) {
          ImGui::Checkbox("Objects", &showObjects);
          ImGui::SameLine(90);
          ImGui::Checkbox("Axes", &showAxes);
          ImGui::SameLine(142);
          ImGui::Checkbox("Grid", &showGrid);
          ImGui::Checkbox("E Lines", &showElectricLines);
          ImGui::SameLine(90);
          ImGui::Checkbox("B Lines", &showMagneticLines);
        }
        // ── Field Lines ───────────────────────────────────────────
        if (ImGui::CollapsingHeader("Field Lines")) {
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderInt("Seeds##fl", &seedsPerObject, 4, 48);
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderFloat("Step##fl", &lineStepSize, 0.04f, 0.50f, "%.3f");
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderInt("Max Steps##fl", &lineMaxSteps, 20, 400);
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderFloat("Bounds (m)##fl", &fieldBounds, 2.0f, 50.0f);
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderInt("Arrow Spacing##fl", &arrowEvery, 2, 20);
        }
        // ── Object Display ────────────────────────────────────────
        if (ImGui::CollapsingHeader("Object Display")) {
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderFloat("Sphere Scale##od", &sphereScale, 0.2f, 3.0f);
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderFloat("Plane Half-Size##od", &planeHalfSize, 0.5f, 8.0f);
        }
        // ── Field Heat Map ────────────────────────────────────────
        if (ImGui::CollapsingHeader("Field Heat Map")) {
          ImGui::Checkbox("Enabled##hm", &heatMap.visible);
          {
            static const char *fk[] = {"|E| (V/m)", "|B| (T)"};
            ImGui::SetNextItemWidth(-1);
            ImGui::Combo("Field##hk", &heatMap.fieldKind, fk, IM_ARRAYSIZE(fk));
          }
          {
            float cn[3] = {(float)heatMap.center.x, (float)heatMap.center.y,
                           (float)heatMap.center.z};
            if (ImGui::InputFloat3("Center##hc", cn))
              heatMap.center = {cn[0], cn[1], cn[2]};
          }
          {
            float nv[3] = {(float)heatMap.normal.x, (float)heatMap.normal.y,
                           (float)heatMap.normal.z};
            if (ImGui::InputFloat3("Normal##hn", nv))
              heatMap.normal = coord::Vec3{nv[0], nv[1], nv[2]}.normalized();
          }
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderFloat("Size (m)##hs", &heatMap.size, 1.0f, 30.0f);
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderInt("Resolution##hr", &heatMap.resolution, 4, 64);
          ImGui::Checkbox("Auto-range##har", &heatMap.autoRange);
          if (!heatMap.autoRange) {
            ImGui::SetNextItemWidth(-1);
            ImGui::DragFloat("Min##hmn", &heatMap.minVal, 1.0f, 0.0f, 1e20f,
                             "%.3e");
            ImGui::SetNextItemWidth(-1);
            ImGui::DragFloat("Max##hmx", &heatMap.maxVal, 1.0f, 0.0f, 1e20f,
                             "%.3e");
          }
        }
        // ── Poynting Vector ───────────────────────────────────────
        if (ImGui::CollapsingHeader("Poynting Vector  S = (E\xc3\x97"
                                    "B)/\xce\xbc\xe2\x82\x80")) {
          ImGui::TextDisabled(
              "Needs both E and B sources (e.g. charge + wave).");
          ImGui::Spacing();
          ImGui::Checkbox("Show Slice##pv", &poyntingViz.visible);
          {
            float pc[3] = {(float)poyntingViz.center.x,
                           (float)poyntingViz.center.y,
                           (float)poyntingViz.center.z};
            if (ImGui::InputFloat3("Center##pc", pc))
              poyntingViz.center = {pc[0], pc[1], pc[2]};
          }
          {
            float pn[3] = {(float)poyntingViz.normal.x,
                           (float)poyntingViz.normal.y,
                           (float)poyntingViz.normal.z};
            if (ImGui::InputFloat3("Normal##pn", pn))
              poyntingViz.normal =
                  coord::Vec3{pn[0], pn[1], pn[2]}.normalized();
          }
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderFloat("Size (m)##ps", &poyntingViz.size, 1.0f, 30.0f);
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderInt("Resolution##pr", &poyntingViz.resolution, 2, 24);
          ImGui::Checkbox("Auto-scale##pas", &poyntingViz.autoScale);
          if (!poyntingViz.autoScale) {
            ImGui::SetNextItemWidth(-1);
            ImGui::DragFloat("Scale##psc", &poyntingViz.scale, 0.01f, 0.001f,
                             20.0f, "%.3f");
          }
        }
        // ── Background Field ──────────────────────────────────────
        if (ImGui::CollapsingHeader("Background Field")) {
          ImGui::TextDisabled("Uniform E or B added to all samples:");
          {
            float ue[3] = {(float)simulation.uniformE.x,
                           (float)simulation.uniformE.y,
                           (float)simulation.uniformE.z};
            if (ImGui::InputFloat3("E (V/m)##ue", ue))
              simulation.uniformE = {ue[0], ue[1], ue[2]};
          }
          {
            float ub[3] = {(float)simulation.uniformB.x,
                           (float)simulation.uniformB.y,
                           (float)simulation.uniformB.z};
            if (ImGui::InputFloat3("B (T)##ub", ub))
              simulation.uniformB = {ub[0], ub[1], ub[2]};
          }
          if (ImGui::Button("Clear##bgf", ImVec2(-1, 0))) {
            simulation.uniformE = {};
            simulation.uniformB = {};
          }
        }
        // ── Gauss's Law ───────────────────────────────────────────
        if (ImGui::CollapsingHeader(
                "Gauss\xe2\x80\x99s Law  Q = \xce\xb5\xe2\x82\x80 \xe2\x88\xae "
                "E\xc2\xb7"
                "dA")) {
          ImGui::Checkbox("Show Surface##gsl", &gaussSurface.visible);
          {
            float gc[3] = {(float)gaussSurface.center.x,
                           (float)gaussSurface.center.y,
                           (float)gaussSurface.center.z};
            if (ImGui::InputFloat3("Center##gc", gc))
              gaussSurface.center = {gc[0], gc[1], gc[2]};
          }
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderFloat("Radius (m)##gr", &gaussSurface.radius, 0.2f,
                             20.0f, "%.2f");
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderInt("Samples##gsi", &gaussSurface.samples, 8, 256);
          if (gaussSurface.visible) {
            ImGui::Separator();
            ImGui::Text("\xce\xa6 = %.4e V\xc2\xb7m", gaussSurface.flux);
            ImGui::Text("Q = %.4e C", gaussSurface.qEnc);
            const double qabs = std::abs(gaussSurface.qEnc);
            if (qabs > 1e-6)
              ImGui::Text("  = %.4f \xce\xbc"
                          "C",
                          gaussSurface.qEnc * 1e6);
            else if (qabs > 1e-9)
              ImGui::Text("  = %.4f nC", gaussSurface.qEnc * 1e9);
            else if (qabs > 1e-12)
              ImGui::Text("  = %.4f pC", gaussSurface.qEnc * 1e12);
            double qActual = 0.0;
            for (const auto &obj : simulation.getObjects()) {
              if (!obj.visible)
                continue;
              const coord::Vec3 d = obj.position - gaussSurface.center;
              if (d.x * d.x + d.y * d.y + d.z * d.z <
                  gaussSurface.radius * gaussSurface.radius) {
                if (obj.type == coord::ObjectType::PointCharge ||
                    obj.type == coord::ObjectType::ChargedSphere)
                  qActual += obj.charge;
              }
            }
            if (std::abs(qActual) > 1e-15) {
              const double err = std::abs(gaussSurface.qEnc - qActual) /
                                 (std::abs(qActual) + 1e-30) * 100.0;
              ImGui::TextColored({0.4f, 0.9f, 0.4f, 1.0f},
                                 "Theory %.4e C  err %.1f%%", qActual, err);
            } else {
              ImGui::TextDisabled("No enclosed point charges");
            }
          }
        }
        // ── Camera ────────────────────────────────────────────────
        if (ImGui::CollapsingHeader("Camera", ImGuiTreeNodeFlags_DefaultOpen)) {
          ImGui::Text("Yaw %.2f  Pitch %.2f  Dist %.1f", cameraYaw, cameraPitch,
                      cameraDistance);
          ImGui::Spacing();
          if (ImGui::Button("Reset##cam", {-1, 0})) {
            cameraYaw = 0.7f;
            cameraPitch = 0.35f;
            cameraDistance = 14.0f;
            cameraTarget = {0, 0, 0};
          }
          if (ImGui::Button("Top View", {-1, 0})) {
            cameraYaw = 0;
            cameraPitch = 1.55f;
          }
          if (ImGui::Button("Front View", {-1, 0})) {
            cameraYaw = 0;
            cameraPitch = 0;
          }
          if (ImGui::Button("Side View", {-1, 0})) {
            cameraYaw = 1.57f;
            cameraPitch = 0;
          }
        }
        ImGui::EndTabItem();
      }

      // ── PARTICLES TAB ─────────────────────────────────────────────
      if (ImGui::BeginTabItem("Particles")) {
        ImGui::Checkbox("Show##par", &showParticles);
        ImGui::SameLine();
        if (ImGui::Button("Add Particle")) {
          coord::TestParticle p;
          std::snprintf(p.name, 32, "Particle %d",
                        static_cast<int>(testParticles.size()) + 1);
          testParticles.push_back(p);
          selectedParticle = static_cast<int>(testParticles.size()) - 1;
        }
        // Particle list
        ImGui::BeginChild("##partList", ImVec2(0, 80), true);
        for (int pi = 0; pi < static_cast<int>(testParticles.size()); ++pi) {
          ImGui::PushID(pi);
          ImGui::Checkbox("##pv", &testParticles[pi].visible);
          ImGui::SameLine();
          const bool sel = (selectedParticle == pi);
          if (ImGui::Selectable(testParticles[pi].name, sel))
            selectedParticle = pi;
          ImGui::SameLine(ImGui::GetContentRegionAvail().x - 14.0f);
          if (ImGui::SmallButton("X")) {
            testParticles.erase(testParticles.begin() + pi);
            if (selectedParticle >= static_cast<int>(testParticles.size()))
              selectedParticle = static_cast<int>(testParticles.size()) - 1;
            ImGui::PopID();
            break;
          }
          ImGui::PopID();
        }
        ImGui::EndChild();
        // Selected particle parameters
        if (selectedParticle >= 0 &&
            selectedParticle < static_cast<int>(testParticles.size())) {
          coord::TestParticle &p = testParticles[selectedParticle];
          ImGui::Separator();
          ImGui::InputText("Name##pn", p.name, 32);
          ImGui::Checkbox("Active (simulate)##pac", &p.active);
          float pos[3] = {(float)p.position.x, (float)p.position.y,
                          (float)p.position.z};
          if (ImGui::InputFloat3("Position##pp", pos))
            p.position = {pos[0], pos[1], pos[2]};
          float vel[3] = {(float)p.velocity.x, (float)p.velocity.y,
                          (float)p.velocity.z};
          if (ImGui::InputFloat3("Velocity##pv2", vel))
            p.velocity = {vel[0], vel[1], vel[2]};
          float m = (float)p.mass;
          if (ImGui::DragFloat("Mass (kg)##pm", &m, 1e-14f, 1e-20f, 1.0f,
                               "%.3e"))
            p.mass = m;
          float q = (float)p.charge;
          if (ImGui::DragFloat("Charge (C)##pq", &q, 1e-11f, -1e-3f, 1e-3f,
                               "%.4e"))
            p.charge = q;
          ImGui::ColorEdit3("Color##pc", p.color);
          ImGui::DragInt("Max Trail Length##pt", &p.maxTrail, 10, 10, 2000);
          ImGui::SameLine();
          if (ImGui::Button("Clear Trail"))
            p.trail.clear();
        }
        ImGui::EndTabItem();
      }

      // ── WAVES TAB ──────────────────────────────────────────────────
      if (ImGui::BeginTabItem("Waves")) {
        ImGui::Checkbox("Show All Waves", &showWaves);
        ImGui::SameLine();
        if (ImGui::Button("Add Wave")) {
          coord::EMWave w;
          std::snprintf(w.name, 32, "Wave %d",
                        static_cast<int>(waves.size()) + 1);
          w.origin = {0, 0, 0};
          waves.push_back(w);
          selectedWaveIndex = static_cast<int>(waves.size()) - 1;
        }
        // Wave list
        ImGui::BeginChild("##waveList", ImVec2(0, 80), true);
        for (int wi = 0; wi < static_cast<int>(waves.size()); ++wi) {
          ImGui::PushID(wi);
          ImGui::Checkbox("##wv", &waves[wi].visible);
          ImGui::SameLine();
          const bool sel = (selectedWaveIndex == wi);
          if (ImGui::Selectable(waves[wi].name, sel))
            selectedWaveIndex = wi;
          ImGui::SameLine(ImGui::GetContentRegionAvail().x - 14.0f);
          if (ImGui::SmallButton("X")) {
            waves.erase(waves.begin() + wi);
            if (selectedWaveIndex >= static_cast<int>(waves.size()))
              selectedWaveIndex = static_cast<int>(waves.size()) - 1;
            ImGui::PopID();
            break;
          }
          ImGui::PopID();
        }
        ImGui::EndChild();
        // Selected wave parameters
        if (selectedWaveIndex >= 0 &&
            selectedWaveIndex < static_cast<int>(waves.size())) {
          coord::EMWave &w = waves[selectedWaveIndex];
          ImGui::Separator();
          ImGui::InputText("Name##wn", w.name, 32);
          float orig[3] = {(float)w.origin.x, (float)w.origin.y,
                           (float)w.origin.z};
          if (ImGui::InputFloat3("Origin##wo", orig))
            w.origin = {orig[0], orig[1], orig[2]};
          float dir[3] = {(float)w.direction.x, (float)w.direction.y,
                          (float)w.direction.z};
          if (ImGui::InputFloat3("Direction##wd", dir))
            w.direction = coord::Vec3{dir[0], dir[1], dir[2]}.normalized();
          float ep[3] = {(float)w.ePol.x, (float)w.ePol.y, (float)w.ePol.z};
          if (ImGui::InputFloat3("E Polariz.##wp", ep))
            w.ePol = coord::Vec3{ep[0], ep[1], ep[2]}.normalized();
          ImGui::DragFloat("Frequency (Hz)##wf", &w.frequency, 0.01f, 0.01f,
                           10.0f, "%.2f");
          ImGui::DragFloat("Wavelength (m)##wl", &w.wavelength, 0.1f, 0.5f,
                           30.0f, "%.2f");
          ImGui::DragFloat("Amplitude##wa", &w.amplitude, 0.05f, 0.1f, 5.0f,
                           "%.2f");
          ImGui::DragFloat("Display Len (m)##wdl", &w.displayLen, 0.5f, 2.0f,
                           40.0f, "%.1f");
        }
        ImGui::EndTabItem();
      }

      // ── FDTD TAB ───────────────────────────────────────────────────
      if (ImGui::BeginTabItem("FDTD")) {
        ImGui::TextColored({0.4f, 0.9f, 0.5f, 1.0f}, "FDTD SOLVER");
        ImGui::TextDisabled("2D TM_z Yee grid + CPML ABC");
        ImGui::Separator();

        // Run controls
        ImGui::Checkbox("Overlay##fov", &fdtd.showOverlay);
        ImGui::SameLine();
        const bool wasRunning = fdtd.running;
        if (ImGui::SmallButton(fdtd.running ? "Pause##fr" : "Run##fr"))
          fdtd.running = !fdtd.running;
        ImGui::SameLine();
        if (ImGui::SmallButton("Step1")) {
          fdtd.step();
          fdtd.updateColorMap();
          glBindTexture(GL_TEXTURE_2D, fdtdTexture);
          glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, fdtd.Ny, fdtd.Nx, 0, GL_RGBA,
                       GL_UNSIGNED_BYTE, fdtd.colorMap.data());
          glBindTexture(GL_TEXTURE_2D, 0);
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Reset##freset")) {
          fdtd.running = false;
          fdtd.reset();
          glBindTexture(GL_TEXTURE_2D, fdtdTexture);
          glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, fdtd.Ny, fdtd.Nx, 0, GL_RGBA,
                       GL_UNSIGNED_BYTE, fdtd.colorMap.data());
          glBindTexture(GL_TEXTURE_2D, 0);
        }
        ImGui::TextDisabled("t=%.4f  n=%d  dt=%.5f", (float)fdtd.fdtdTime,
                            fdtd.stepCount, (float)fdtd.dt);
        ImGui::SliderInt("Steps/Frame##fsf", &fdtd.stepsPerFrame, 1, 200);

        ImGui::Separator();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Grid");
        bool gridDirty = false;
        gridDirty |= ImGui::InputInt("Nx##fnx", &fdtd.Nx);
        gridDirty |= ImGui::InputInt("Ny##fny", &fdtd.Ny);
        float dxf = (float)fdtd.dx;
        if (ImGui::InputFloat("dx (world units)##fdx", &dxf, 0.01f, 0.1f,
                              "%.3f")) {
          fdtd.dx = (double)dxf;
          gridDirty = true;
        }
        int npmlI = fdtd.npml;
        if (ImGui::InputInt("PML cells##fnpml", &npmlI)) {
          fdtd.npml = std::max(4, npmlI);
          gridDirty = true;
        }
        if (gridDirty) {
          fdtd.Nx = std::clamp(fdtd.Nx, 20, 1024);
          fdtd.Ny = std::clamp(fdtd.Ny, 20, 1024);
        }
        if (gridDirty) {
          ImGui::SameLine();
        }
        if (ImGui::SmallButton("Apply Grid##fag")) {
          fdtd.running = false;
          fdtd.source.ix = 0;
          fdtd.source.iy = 0;
          fdtd.reset();
          glBindTexture(GL_TEXTURE_2D, fdtdTexture);
          glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, fdtd.Ny, fdtd.Nx, 0, GL_RGBA,
                       GL_UNSIGNED_BYTE, fdtd.colorMap.data());
          glBindTexture(GL_TEXTURE_2D, 0);
        }
        if (gridDirty)
          ImGui::TextColored({1.0f, 0.6f, 0.2f, 1.0f},
                             "(click Apply Grid to commit)");

        ImGui::Separator();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Source");
        float srcFreq = (float)fdtd.source.freq;
        if (ImGui::DragFloat("Frequency##sfq", &srcFreq, 0.01f, 0.01f, 20.0f,
                             "%.3f"))
          fdtd.source.freq = srcFreq;
        float srcAmp = (float)fdtd.source.amp;
        if (ImGui::DragFloat("Amplitude##samp", &srcAmp, 0.01f, 0.0f, 10.0f,
                             "%.2f"))
          fdtd.source.amp = srcAmp;
        ImGui::Checkbox("Soft##fss", &fdtd.source.soft);
        ImGui::SameLine();
        ImGui::Checkbox("Pulse##fpulse", &fdtd.source.pulse);
        ImGui::DragInt("Source X (cell)##fsx", &fdtd.source.ix, 1.0f, 0,
                       fdtd.Nx - 1);
        ImGui::DragInt("Source Y (cell)##fsy", &fdtd.source.iy, 1.0f, 0,
                       fdtd.Ny - 1);
        ImGui::TextDisabled("  world (%.2f, %.2f)",
                            (float)fdtd.worldX(fdtd.source.ix),
                            (float)fdtd.worldZ(fdtd.source.iy));

        ImGui::Separator();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Background Material");
        float bepsf = (float)fdtd.bg_eps_r;
        if (ImGui::DragFloat("eps_r##fbeps", &bepsf, 0.1f, 1.0f, 20.0f, "%.2f"))
          fdtd.bg_eps_r = bepsf;
        float bsigf = (float)fdtd.bg_sigma;
        if (ImGui::DragFloat("sigma##fbsig", &bsigf, 0.001f, 0.0f, 2.0f,
                             "%.4f"))
          fdtd.bg_sigma = bsigf;

        ImGui::Separator();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Visualization");
        float vsf = (float)fdtd.vizScale;
        if (ImGui::DragFloat("Ez scale##fvs", &vsf, 0.005f, 0.001f, 10.0f,
                             "%.3f"))
          fdtd.vizScale = vsf;
        ImGui::DragFloat("Overlay scale##fos", &fdtdOverlayScale, 0.1f, 0.5f,
                         20.0f, "%.1fx");
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip(
              "Visual size of FDTD overlay in 3D viewport\n(stretches rendered "
              "quad, does not affect physics)");

        // ── Ez field profile (skin-depth / reflection analysis) ───
        ImGui::Separator();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Field Profile  Ez(x)");
        static bool showEzPlot = false;
        ImGui::Checkbox("Show Ez(x) plot##fep", &showEzPlot);
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("Samples Ez along the centre row (j=Ny/2).\n"
                            "Useful for: skin depth (exponential decay),\n"
                            "reflection (standing-wave pattern),\n"
                            "and refraction (wavelength compression).");
        if (showEzPlot && fdtd.stepCount > 0 && !fdtd.Ez.empty()) {
          const int cy = fdtd.Ny / 2;
          static std::vector<float> ezProf;
          ezProf.resize(fdtd.Nx);
          float epMax = 1e-12f;
          for (int i = 0; i < fdtd.Nx; ++i) {
            ezProf[i] = static_cast<float>(fdtd.Ez[fdtd.idx(i, cy)]);
            epMax = std::max(epMax, std::abs(ezProf[i]));
          }
          ImGui::PushStyleColor(ImGuiCol_PlotLines,
                                ImVec4(0.3f, 0.9f, 1.0f, 1.0f));
          ImGui::PushStyleColor(ImGuiCol_FrameBg,
                                ImVec4(0.04f, 0.07f, 0.12f, 1.0f));
          ImGui::SetNextItemWidth(-1);
          ImGui::PlotLines("##ezprof", ezProf.data(), fdtd.Nx, 0, nullptr,
                           -epMax, epMax, ImVec2(0, 60));
          ImGui::PopStyleColor(2);
          ImGui::TextDisabled("x: 0 .. %.1f m   row j=%d",
                              (float)(fdtd.Nx * fdtd.dx), cy);
          // Analytical skin depth for conductor obstacles
          for (const auto &obs : fdtd.obstacles) {
            if (obs.active && obs.sigma > 0.1) {
              const double delta =
                  1.0 / std::sqrt(vizrt::kPi * fdtd.source.freq *
                                  1.0 /* mu0=1 normalized */ * obs.sigma);
              ImGui::TextColored(
                  {1.0f, 0.85f, 0.2f, 1.0f},
                  "delta = 1/sqrt(pi*f*sigma) = %.3f m  (%.1f cells)", delta,
                  delta / fdtd.dx);
              break;
            }
          }
        }

        ImGui::Separator();
        // Obstacles
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Obstacles");
        if (ImGui::SmallButton("+##foa")) {
          coord::FDTDObstacle obs;
          obs.ix0 = fdtd.Nx / 2 - 10;
          obs.iy0 = fdtd.Ny / 2 - 5;
          obs.ix1 = fdtd.Nx / 2 + 10;
          obs.iy1 = fdtd.Ny / 2 + 5;
          fdtd.obstacles.push_back(obs);
          fdtdSelectedObstacle = static_cast<int>(fdtd.obstacles.size()) - 1;
        }
        ImGui::SameLine();
        if (fdtdSelectedObstacle >= 0 &&
            fdtdSelectedObstacle < (int)fdtd.obstacles.size()) {
          if (ImGui::SmallButton("X##fod")) {
            fdtd.obstacles.erase(fdtd.obstacles.begin() + fdtdSelectedObstacle);
            fdtdSelectedObstacle =
                std::min(fdtdSelectedObstacle, (int)fdtd.obstacles.size() - 1);
          }
        }
        ImGui::BeginChild("##fobslist", ImVec2(0, 60), true);
        for (int oi = 0; oi < (int)fdtd.obstacles.size(); ++oi) {
          ImGui::PushID(oi);
          char lbl[32];
          std::snprintf(lbl, 32, "Obstacle %d", oi + 1);
          if (ImGui::Selectable(lbl, fdtdSelectedObstacle == oi))
            fdtdSelectedObstacle = oi;
          ImGui::PopID();
        }
        ImGui::EndChild();

        if (fdtdSelectedObstacle >= 0 &&
            fdtdSelectedObstacle < (int)fdtd.obstacles.size()) {
          coord::FDTDObstacle &obs = fdtd.obstacles[fdtdSelectedObstacle];
          ImGui::PushID(fdtdSelectedObstacle + 2000);
          ImGui::DragInt("ix0##ox0", &obs.ix0, 1, 0, fdtd.Nx - 1);
          ImGui::DragInt("iy0##oy0", &obs.iy0, 1, 0, fdtd.Ny - 1);
          ImGui::DragInt("ix1##ox1", &obs.ix1, 1, obs.ix0, fdtd.Nx - 1);
          ImGui::DragInt("iy1##oy1", &obs.iy1, 1, obs.iy0, fdtd.Ny - 1);
          float epsf2 = (float)obs.eps_r;
          if (ImGui::DragFloat("eps_r##oep", &epsf2, 0.1f, 1.0f, 20.0f, "%.2f"))
            obs.eps_r = epsf2;
          float sigf2 = (float)obs.sigma;
          if (ImGui::DragFloat("sigma##osig", &sigf2, 1.0f, 0.0f, 1e5f, "%.0f"))
            obs.sigma = sigf2;
          ImGui::Checkbox("Active##oact", &obs.active);
          if (ImGui::SmallButton("Apply Obstacle##oapp"))
            fdtd.rebuildMaterials();
          ImGui::PopID();
        }

        ImGui::EndTabItem();
      }

      // ── LAPLACE / POISSON TAB ──────────────────────────────────────
      if (ImGui::BeginTabItem("Laplace")) {
        ImGui::TextColored({0.45f, 0.95f, 0.75f, 1.0f},
                           "LAPLACE / POISSON SOLVER");
        ImGui::TextDisabled("SOR iteration  |  E = -grad(phi)");
        ImGui::Separator();

        // Run controls
        ImGui::Checkbox("Overlay##lpov", &poisson.showOverlay);
        ImGui::SameLine();
        if (ImGui::SmallButton(poisson.running ? "Pause##lp" : "Run##lp"))
          poisson.running = !poisson.running;
        ImGui::SameLine();
        auto lpUploadTex = [&]() {
          glBindTexture(GL_TEXTURE_2D, poissonTexture);
          glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, poisson.Ny, poisson.Nx, 0,
                       GL_RGBA, GL_UNSIGNED_BYTE, poisson.colorMap.data());
          glBindTexture(GL_TEXTURE_2D, 0);
        };
        if (ImGui::SmallButton("Step##lps")) {
          poisson.iterate(poisson.iterPerFrame);
          poisson.updateColorMap();
          lpUploadTex();
        }
        ImGui::SameLine();
        if (ImGui::SmallButton("Reset##lpr")) {
          poisson.running = false;
          poisson.rebuildBCs();
          poisson.updateColorMap();
          lpUploadTex();
        }
        ImGui::TextDisabled("n=%-6d  residual=%.3e", poisson.iterCount,
                            poisson.residual);
        ImGui::SetNextItemWidth(-1);
        ImGui::SliderInt("Iter/Frame##lpif", &poisson.iterPerFrame, 1, 500);

        // Grid
        ImGui::Separator();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Grid");
        int lpNx = poisson.Nx, lpNy = poisson.Ny;
        ImGui::SetNextItemWidth(72);
        ImGui::DragInt("Nx##lpnx", &lpNx, 1, 20, 400);
        poisson.Nx = lpNx;
        ImGui::SameLine();
        ImGui::SetNextItemWidth(72);
        ImGui::DragInt("Ny##lpny", &lpNy, 1, 20, 400);
        poisson.Ny = lpNy;
        ImGui::SameLine();
        float lpdx = (float)poisson.dx;
        ImGui::SetNextItemWidth(-1);
        if (ImGui::DragFloat("dx##lpdx", &lpdx, 0.01f, 0.01f, 5.0f, "%.3fm"))
          poisson.dx = lpdx;
        float lpOmega = (float)poisson.omega;
        ImGui::SetNextItemWidth(-1);
        if (ImGui::SliderFloat("SOR omega##lpomega", &lpOmega, 1.0f, 1.99f,
                               "%.3f"))
          poisson.omega = lpOmega;
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip("Over-relaxation factor.\n1.0=Gauss-Seidel  "
                            "1.8-1.9=SOR (fast)\n>=2.0 diverges");
        if (ImGui::Button("Apply Grid##lpag", ImVec2(-1, 0))) {
          poisson.reset();
          poisson.updateColorMap();
          lpUploadTex();
          poissonSelectedBC = -1;
        }

        // Boundary Conditions
        ImGui::Separator();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Boundary Conditions");
        ImGui::TextDisabled("Outer edge = 0V (fixed)");
        if (ImGui::SmallButton("+##lpbc")) {
          coord::PoissonBC bc;
          bc.ix0 = poisson.Nx / 2 - 5;
          bc.ix1 = poisson.Nx / 2 + 5;
          bc.iy0 = poisson.Ny / 2 - 2;
          bc.iy1 = poisson.Ny / 2 + 2;
          bc.voltage = 1.0;
          std::strncpy(bc.name, "BC", 31);
          poisson.bcs.push_back(bc);
          poissonSelectedBC = static_cast<int>(poisson.bcs.size()) - 1;
        }
        ImGui::SameLine();
        if (poissonSelectedBC >= 0 &&
            poissonSelectedBC < static_cast<int>(poisson.bcs.size())) {
          if (ImGui::SmallButton("Del##lpbcdel")) {
            poisson.bcs.erase(poisson.bcs.begin() + poissonSelectedBC);
            poissonSelectedBC = std::min(
                poissonSelectedBC, static_cast<int>(poisson.bcs.size()) - 1);
            poisson.rebuildBCs();
          }
          ImGui::SameLine();
        }
        if (ImGui::SmallButton("Apply BCs##lpbcap")) {
          poisson.rebuildBCs();
          poisson.updateColorMap();
          lpUploadTex();
        }
        if (ImGui::IsItemHovered())
          ImGui::SetTooltip(
              "Stamp rectangles into fixed-node map and reset solver");

        ImGui::BeginChild("##lpbclist", ImVec2(0, 90), true);
        for (int bi = 0; bi < static_cast<int>(poisson.bcs.size()); ++bi) {
          ImGui::PushID(bi);
          const coord::PoissonBC &bc = poisson.bcs[bi];
          const bool sel = (poissonSelectedBC == bi);
          char lbl[64];
          std::snprintf(lbl, sizeof(lbl), " [%s]  V=%.1f  (%d,%d)-(%d,%d)",
                        bc.name, bc.voltage, bc.ix0, bc.iy0, bc.ix1, bc.iy1);
          if (ImGui::Selectable(lbl, sel))
            poissonSelectedBC = bi;
          ImGui::PopID();
        }
        ImGui::EndChild();

        if (poissonSelectedBC >= 0 &&
            poissonSelectedBC < static_cast<int>(poisson.bcs.size())) {
          coord::PoissonBC &bc = poisson.bcs[poissonSelectedBC];
          ImGui::PushStyleColor(ImGuiCol_ChildBg,
                                ImVec4(0.08f, 0.18f, 0.12f, 1.0f));
          ImGui::BeginChild("##lpbcedit", ImVec2(0, 110), true);
          ImGui::PopStyleColor();
          ImGui::SetNextItemWidth(-1);
          ImGui::InputText("Name##lbn", bc.name, 32);
          float vf = (float)bc.voltage;
          ImGui::SetNextItemWidth(-1);
          if (ImGui::DragFloat("Voltage V##lpbcv", &vf, 0.1f, -1e6f, 1e6f,
                               "%.2f"))
            bc.voltage = vf;
          ImGui::SetNextItemWidth(68);
          ImGui::DragInt("x0##lpx0", &bc.ix0, 1, 0, poisson.Nx - 1);
          ImGui::SameLine();
          ImGui::SetNextItemWidth(68);
          ImGui::DragInt("x1##lpx1", &bc.ix1, 1, 0, poisson.Nx - 1);
          ImGui::SameLine();
          ImGui::Checkbox("on##lpact", &bc.active);
          ImGui::SetNextItemWidth(68);
          ImGui::DragInt("y0##lpy0", &bc.iy0, 1, 0, poisson.Ny - 1);
          ImGui::SameLine();
          ImGui::SetNextItemWidth(68);
          ImGui::DragInt("y1##lpy1", &bc.iy1, 1, 0, poisson.Ny - 1);
          ImGui::EndChild();
        }

        // Visualization
        ImGui::Separator();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Visualization");
        ImGui::Checkbox("Auto-range##lpar", &poisson.autoRange);
        if (!poisson.autoRange) {
          float lmin = (float)poisson.manualMin,
                lmax = (float)poisson.manualMax;
          ImGui::SetNextItemWidth(-1);
          if (ImGui::DragFloat("Min V##lpmin", &lmin, 0.1f, -1e6f, 1e6f,
                               "%.2f"))
            poisson.manualMin = lmin;
          ImGui::SetNextItemWidth(-1);
          if (ImGui::DragFloat("Max V##lpmax", &lmax, 0.1f, -1e6f, 1e6f,
                               "%.2f"))
            poisson.manualMax = lmax;
        }
        ImGui::Checkbox("E arrows##lpea", &poisson.showEArrows);
        if (poisson.showEArrows) {
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderInt("Arrow skip##lpas", &poisson.arrowSkip, 2, 24);
          ImGui::SetNextItemWidth(-1);
          ImGui::SliderFloat("Arrow len##lpal", &poisson.arrowScale, 0.05f,
                             3.0f, "%.2f");
        }

        ImGui::EndTabItem();
      }

      // ── TLine tab ─────────────────────────────────────────────
      if (ImGui::BeginTabItem("TLine")) {
        const float panW = ImGui::GetContentRegionAvail().x;

        // Run / Pause / Step / Reset
        if (ImGui::Button(tline.running ? "Pause##tl" : "Run##tl", {60, 0}))
          tline.running = !tline.running;
        ImGui::SameLine();
        if (ImGui::Button("Step##tl", {50, 0})) {
          for (int ts = 0; ts < tline.stepsPerFrame; ++ts)
            tline.step();
          tline.updatePlot();
        }
        ImGui::SameLine();
        if (ImGui::Button("Reset##tl", {54, 0})) {
          tline.running = false;
          tline.reset();
        }
        ImGui::SameLine();
        ImGui::Text("n=%d", tline.stepCount);

        // Line parameters
        ImGui::Spacing();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Line Parameters");
        ImGui::SetNextItemWidth(-1);
        if (ImGui::SliderInt("Cells N##tl", &tline.N, 50, 600)) {
          tline.running = false;
          tline.reset();
        }
        ImGui::SetNextItemWidth(-1);
        {
          float dz_ = (float)tline.dz;
          if (ImGui::SliderFloat("dz (m)##tl", &dz_, 0.01f, 0.2f, "%.3f")) {
            tline.dz = dz_;
            tline.running = false;
            tline.reset();
          }
        }
        ImGui::SetNextItemWidth(-1);
        {
          float lp_ = (float)tline.Lp;
          if (ImGui::SliderFloat("L' (H/m)##tl", &lp_, 0.1f, 5.0f, "%.2f")) {
            tline.Lp = lp_;
            tline.running = false;
            tline.reset();
          }
        }
        ImGui::SetNextItemWidth(-1);
        {
          float cp_ = (float)tline.Cp;
          if (ImGui::SliderFloat("C' (F/m)##tl", &cp_, 0.1f, 5.0f, "%.2f")) {
            tline.Cp = cp_;
            tline.running = false;
            tline.reset();
          }
        }
        ImGui::SetNextItemWidth(-1);
        ImGui::SliderInt("Steps/frame##tl", &tline.stepsPerFrame, 1, 100);

        // Source
        ImGui::Spacing();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Source");
        int stype = (int)tline.srcType;
        if (ImGui::RadioButton("CW##tl", stype == 0)) {
          tline.srcType = coord::TLSolver::CW;
          tline.running = false;
          tline.reset();
        }
        ImGui::SameLine();
        if (ImGui::RadioButton("Pulse##tl", stype == 1)) {
          tline.srcType = coord::TLSolver::PULSE;
          tline.running = false;
          tline.reset();
        }
        ImGui::SetNextItemWidth(-1);
        {
          float f_ = (float)tline.srcFreq;
          if (ImGui::SliderFloat("Freq (Hz)##tlf", &f_, 0.05f, 2.0f, "%.3f")) {
            tline.srcFreq = f_;
            tline.running = false;
            tline.reset();
          }
        }
        ImGui::SetNextItemWidth(-1);
        {
          float a_ = (float)tline.srcAmp;
          if (ImGui::SliderFloat("Amplitude##tla", &a_, 0.1f, 5.0f, "%.2f")) {
            tline.srcAmp = a_;
          }
        }

        // Load
        ImGui::Spacing();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Load");
        int ltype = (int)tline.loadType;
        if (ImGui::RadioButton("Matched##tl", ltype == 0)) {
          tline.loadType = coord::TLSolver::MATCHED;
          tline.running = false;
          tline.reset();
        }
        ImGui::SameLine();
        if (ImGui::RadioButton("Open##tl", ltype == 1)) {
          tline.loadType = coord::TLSolver::OPEN;
          tline.running = false;
          tline.reset();
        }
        ImGui::SameLine();
        if (ImGui::RadioButton("Short##tl", ltype == 2)) {
          tline.loadType = coord::TLSolver::SHORT;
          tline.running = false;
          tline.reset();
        }
        if (ImGui::RadioButton("Resistive##tl", ltype == 3)) {
          tline.loadType = coord::TLSolver::RESISTIVE;
          tline.running = false;
          tline.reset();
        }
        if (tline.loadType == coord::TLSolver::RESISTIVE) {
          ImGui::SetNextItemWidth(-1);
          float lr_ = (float)tline.loadR;
          if (ImGui::SliderFloat("ZL / Z0##tllr", &lr_, 0.1f, 10.0f, "%.2f")) {
            tline.loadR = lr_;
            tline.running = false;
            tline.reset();
          }
        }

        // Stats
        ImGui::Spacing();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "Parameters");
        const double wl =
            (tline.srcFreq > 1e-9) ? tline.vp / tline.srcFreq : 0.0;
        ImGui::Text("Z0 = %.3f ohm   vp = %.2f m/s", tline.Z0, tline.vp);
        ImGui::Text("lambda = %.3f m   len = %.1f m", wl, tline.totalLength());
        if (tline.stepCount > 200) {
          const double gc = tline.reflCoeff();
          const double sw = tline.swr();
          if (sw > 999.0)
            ImGui::Text("|Gamma| = %.3f   SWR = inf", gc);
          else
            ImGui::Text("|Gamma| = %.3f   SWR = %.2f", gc, sw);
        } else {
          ImGui::TextDisabled("(run to see Gamma / SWR)");
        }

        // V(z) plot
        ImGui::Spacing();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "V(z)");
        if (!tline.vPlot.empty()) {
          const float vmax = (float)tline.vMax * 1.2f + 1e-6f;
          ImGui::PushStyleColor(ImGuiCol_PlotLines,
                                ImVec4(0.3f, 0.75f, 1.0f, 1.0f));
          ImGui::PlotLines("##vlot", tline.vPlot.data(),
                           (int)tline.vPlot.size(), 0, nullptr, -vmax, vmax,
                           {panW, 70});
          ImGui::PopStyleColor();
        }
        // I(z) plot
        ImGui::Spacing();
        ImGui::TextColored({0.8f, 0.8f, 0.3f, 1.0f}, "I(z)");
        if (!tline.iPlot.empty()) {
          const float imax =
              (float)(tline.vMax / (tline.Z0 + 1e-12)) * 1.2f + 1e-6f;
          ImGui::PushStyleColor(ImGuiCol_PlotLines,
                                ImVec4(1.0f, 0.6f, 0.15f, 1.0f));
          ImGui::PlotLines("##ilot", tline.iPlot.data(),
                           (int)tline.iPlot.size(), 0, nullptr, -imax, imax,
                           {panW, 70});
          ImGui::PopStyleColor();
        }

        ImGui::EndTabItem();
      }

      ImGui::EndTabBar();
    }
    ImGui::End();

    // ── FIELD PROBE (bottom strip) ─────────────────────────────────────
    ImGui::SetNextWindowPos(ImVec2(0.0f, fh - kProbeH));
    ImGui::SetNextWindowSize(ImVec2(fw, kProbeH));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.06f, 0.07f, 0.12f, 1.0f));
    ImGui::Begin("Field Probe##panel", nullptr,
                 kFixed | ImGuiWindowFlags_NoScrollbar |
                     ImGuiWindowFlags_NoTitleBar);
    ImGui::PopStyleColor();

    // Header row
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.50f, 0.82f, 1.0f, 1.0f));
    ImGui::Text("FIELD PROBE");
    ImGui::PopStyleColor();
    ImGui::SameLine(120);
    static const char *cModes[] = {"Cartesian (x,y,z)",
                                   "Spherical (r,\xce\xb8,\xcf\x86)",
                                   "Cylindrical (\xcf\x81,\xcf\x86,z)"};
    ImGui::SetNextItemWidth(215);
    ImGui::Combo("##pm", &probeMode, cModes, IM_ARRAYSIZE(cModes));
    ImGui::SameLine(0, 10);
    const char *L0 = probeMode == 0 ? "x" : (probeMode == 1 ? "r" : "\xcf\x81");
    const char *L1 =
        probeMode == 0 ? "y" : (probeMode == 1 ? "\xce\xb8" : "\xcf\x86");
    const char *L2 = probeMode == 0 ? "z" : (probeMode == 1 ? "\xcf\x86" : "z");
    ImGui::TextDisabled("%s", L0);
    ImGui::SameLine(0, 3);
    ImGui::SetNextItemWidth(72);
    ImGui::InputFloat("##p0", &probeIn[0], 0, 0, "%.3f");
    ImGui::SameLine(0, 6);
    ImGui::TextDisabled("%s", L1);
    ImGui::SameLine(0, 3);
    ImGui::SetNextItemWidth(72);
    ImGui::InputFloat("##p1", &probeIn[1], 0, 0, "%.3f");
    ImGui::SameLine(0, 6);
    ImGui::TextDisabled("%s", L2);
    ImGui::SameLine(0, 3);
    ImGui::SetNextItemWidth(72);
    ImGui::InputFloat("##p2", &probeIn[2], 0, 0, "%.3f");
    ImGui::SameLine(0, 10);

    // Auto-compute every frame when simulating, otherwise require button
    if (isSimulating) {
      const coord::Vec3 pt = resolvePointFromMode(probeMode, probeIn);
      probeSample = simulation.sampleAt(pt);
      probeHasResult = true;
      // Record history
      probeHistE.push_back(static_cast<float>(probeSample.electric.length()));
      probeHistB.push_back(static_cast<float>(probeSample.magnetic.length()));
      if (static_cast<int>(probeHistE.size()) > kProbeHistLen)
        probeHistE.pop_front();
      if (static_cast<int>(probeHistB.size()) > kProbeHistLen)
        probeHistB.pop_front();
    }
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.12f, 0.34f, 0.58f, 0.95f));
    if (ImGui::Button("Sample")) {
      const coord::Vec3 pt = resolvePointFromMode(probeMode, probeIn);
      probeSample = simulation.sampleAt(pt);
      probeHasResult = true;
    }
    ImGui::PopStyleColor();
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("Evaluate E and B at this point (auto when running)");

    // Coordinate readout
    {
      const coord::Vec3 pt = resolvePointFromMode(probeMode, probeIn);
      const auto sph = coord::cartesianToSpherical(pt);
      const auto cyl = coord::cartesianToCylindrical(pt);
      ImGui::TextDisabled(
          "Cart (%.3f, %.3f, %.3f)  |  Sph r=%.3f \xce\xb8=%.3f \xcf\x86=%.3f  "
          "|  Cyl \xcf\x81=%.3f \xcf\x86=%.3f z=%.3f",
          pt.x, pt.y, pt.z, sph.r, sph.theta, sph.phi, cyl.rho, cyl.phi, cyl.z);
    }
    if (probeHasResult) {
      ImGui::TextColored({1.0f, 0.65f, 0.15f, 1.0f},
                         "E  (%.4e, %.4e, %.4e)   |E| = %.4e V/m",
                         probeSample.electric.x, probeSample.electric.y,
                         probeSample.electric.z, probeSample.electric.length());
      ImGui::SameLine(0, 24);
      ImGui::TextColored({0.28f, 0.92f, 1.0f, 1.0f},
                         "B  (%.4e, %.4e, %.4e)   |B| = %.4e T",
                         probeSample.magnetic.x, probeSample.magnetic.y,
                         probeSample.magnetic.z, probeSample.magnetic.length());
    } else {
      ImGui::TextDisabled(
          "Press  Sample  (or Run the simulation) to read E and B here.");
    }
    // ── Probe history sparklines ──────────────────────────────────────
    if (!probeHistE.empty()) {
      std::vector<float> eVec(probeHistE.begin(), probeHistE.end());
      std::vector<float> bVec(probeHistB.begin(), probeHistB.end());
      const float halfW = (fw - kLeftW - kRightW - 30.0f) * 0.5f;
      const float plotH = 44.0f;
      ImGui::PushStyleColor(ImGuiCol_PlotLines,
                            ImVec4(1.0f, 0.65f, 0.15f, 1.0f));
      ImGui::PushStyleColor(ImGuiCol_FrameBg,
                            ImVec4(0.06f, 0.08f, 0.14f, 0.8f));
      ImGui::PlotLines("##eHist", eVec.data(), static_cast<int>(eVec.size()), 0,
                       "|E| (V/m)", FLT_MAX, FLT_MAX, ImVec2(halfW, plotH));
      ImGui::PopStyleColor();
      ImGui::SameLine(0, 8);
      ImGui::PushStyleColor(ImGuiCol_PlotLines,
                            ImVec4(0.28f, 0.92f, 1.0f, 1.0f));
      ImGui::PlotLines("##bHist", bVec.data(), static_cast<int>(bVec.size()), 0,
                       "|B| (T)", FLT_MAX, FLT_MAX, ImVec2(halfW, plotH));
      ImGui::PopStyleColor(2);
    }
    ImGui::End();

    // Viewport overlays: axis gizmo, grab hint, status bar.
    // Must be BEFORE ImGui::Render() so draw list is submitted this frame.
    {
      const coord::Vec3 eyeD{
          static_cast<double>(std::cos(cameraPitch) * std::cos(cameraYaw)),
          static_cast<double>(std::sin(cameraPitch)),
          static_cast<double>(std::cos(cameraPitch) * std::sin(cameraYaw))};
      coord::Vec3 cRv = cross({0.0, 1.0, 0.0}, eyeD);
      if (cRv.length() < 1e-6)
        cRv = {1, 0, 0};
      else
        cRv = cRv.normalized();
      const coord::Vec3 cUv = cross(eyeD, cRv).normalized();

      const float gCX = fw - kRightW - 68.0f;
      const float gCY = kMenuH + 68.0f;
      const float gR = 52.0f;
      auto pAx = [&](const coord::Vec3 &a) -> ImVec2 {
        return ImVec2(gCX + static_cast<float>(dot(a, cRv)) * gR,
                      gCY - static_cast<float>(dot(a, cUv)) * gR);
      };
      ImDrawList *bg = ImGui::GetBackgroundDrawList();
      bg->AddCircleFilled(ImVec2(gCX, gCY), gR + 8.0f,
                          IM_COL32(10, 12, 22, 185));
      bg->AddCircle(ImVec2(gCX, gCY), gR + 8.0f, IM_COL32(55, 65, 105, 200), 0,
                    1.4f);
      struct Ax {
        coord::Vec3 d;
        ImU32 c;
        bool neg;
        const char *l;
      };
      Ax axs[6]{{{1, 0, 0}, IM_COL32(220, 60, 60, 255), false, "X"},
                {{0, 1, 0}, IM_COL32(80, 210, 80, 255), false, "Y"},
                {{0, 0, 1}, IM_COL32(80, 130, 240, 255), false, "Z"},
                {{-1, 0, 0}, IM_COL32(100, 30, 30, 140), true, ""},
                {{0, -1, 0}, IM_COL32(30, 100, 30, 140), true, ""},
                {{0, 0, -1}, IM_COL32(30, 60, 120, 140), true, ""}};
      int ord[6] = {3, 4, 5, 0, 1, 2};
      float dep[6];
      for (int i = 0; i < 6; ++i)
        dep[i] = -static_cast<float>(dot(axs[i].d, eyeD));
      for (int a = 0; a < 6; ++a)
        for (int b = a + 1; b < 6; ++b)
          if (dep[ord[a]] > dep[ord[b]])
            std::swap(ord[a], ord[b]);
      for (int oi = 0; oi < 6; ++oi) {
        int i = ord[oi];
        ImVec2 t = pAx(axs[i].d);
        bg->AddLine(ImVec2(gCX, gCY), t, axs[i].c, 2.5f);
        if (!axs[i].neg) {
          bg->AddCircleFilled(t, 6.0f, axs[i].c);
          bg->AddText(ImVec2(t.x + 4, t.y - 8), axs[i].c, axs[i].l);
        }
      }
      if (isOrtho)
        bg->AddText(ImVec2(gCX - 18, gCY + gR + 10),
                    IM_COL32(150, 195, 255, 210), "ORTHO");
    }
    if (grabMode && selectedIndex >= 0) {
      ImDrawList *bg = ImGui::GetBackgroundDrawList();
      const float cx = (kLeftW + fw - kRightW) * 0.5f;
      bg->AddRectFilled(ImVec2(cx - 185, fh * 0.5f - 18),
                        ImVec2(cx + 185, fh * 0.5f + 18),
                        IM_COL32(14, 17, 34, 215), 4.0f);
      bg->AddRect(ImVec2(cx - 185, fh * 0.5f - 18),
                  ImVec2(cx + 185, fh * 0.5f + 18), IM_COL32(255, 165, 0, 210),
                  4.0f, 0, 1.5f);
      bg->AddText(
          ImGui::GetFont(), 15.0f, ImVec2(cx - 170, fh * 0.5f - 8),
          IM_COL32(255, 165, 0, 255),
          "GRAB  |  LMB / Enter: confirm    Esc: cancel    X/Y/Z: lock axis");
    }
    {
      ImDrawList *bg = ImGui::GetBackgroundDrawList();
      bg->AddRectFilled(ImVec2(0, fh - 18), ImVec2(fw, fh),
                        IM_COL32(12, 14, 28, 215));
      bg->AddText(ImGui::GetFont(), 12.0f, ImVec2(8, fh - 14),
                  IM_COL32(110, 130, 170, 200),
                  "Numpad 1/3/7: Front/Right/Top   5: Ortho   G: Grab   X/Y/Z: "
                  "lock axis   "
                  "F: Frame all   .: Focus   T: Outliner   N: Properties   "
                  "Shift+drag: snap   Del: delete   Ctrl+Z/Y: undo/redo");
    }

    // ── 3D RENDER PASS ─────────────────────────────────────────────────
    ImGui::Render();
    glViewport(0, 0, dispW, dispH);
    glClearColor(0.042f, 0.046f, 0.076f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const float aspect =
        dispH > 0 ? static_cast<float>(dispW) / static_cast<float>(dispH)
                  : 1.0f;
    cameraDistance = std::clamp(cameraDistance, 0.5f, 5000.0f);

    const coord::Vec3 eye{
        cameraTarget.x +
            cameraDistance * std::cos(cameraPitch) * std::cos(cameraYaw),
        cameraTarget.y + cameraDistance * std::sin(cameraPitch),
        cameraTarget.z +
            cameraDistance * std::cos(cameraPitch) * std::sin(cameraYaw)};
    coord::Mat4 proj;
    if (isOrtho) {
      const float halfH = cameraDistance * 0.5f;
      const float halfW = halfH * aspect;
      proj = coord::Mat4::ortho(-halfW, halfW, -halfH, halfH, 0.01f, 20000.0f);
    } else {
      proj = coord::Mat4::perspective(45.0f * 3.14159265f / 180.0f, aspect,
                                      0.01f, 20000.0f);
    }
    const coord::Mat4 viewMat =
        coord::Mat4::lookAt(eye, cameraTarget, {0, 1, 0});
    const coord::Mat4 vp = proj * viewMat;
    currentVP = vp; // save for next-frame drag ray-casting

    renderer.beginFrame();
    if (showGrid)
      vizrt::drawGrid(renderer, cameraDistance);
    if (showAxes)
      vizrt::drawAxes(renderer, std::max(8.0, (double)cameraDistance * 1.5));

    if (showObjects)
      for (const coord::SimObject &o : simulation.getObjects())
        if (o.visible)
          vizrt::drawObjectInScene(renderer, o, sphereScale, planeHalfSize);

    // ── FDTD obstacle wireframes + source marker (drawn in 3D scene) ──
    if (fdtd.showOverlay) {
      // Precompute overlay scale origin (centre of physics grid in world space)
      const float wocx = (static_cast<float>(fdtd.worldX(0)) +
                          static_cast<float>(fdtd.worldX(fdtd.Nx))) *
                         0.5f;
      const float wocz = (static_cast<float>(fdtd.worldZ(0)) +
                          static_cast<float>(fdtd.worldZ(fdtd.Ny))) *
                         0.5f;
      auto scaleX = [&](float rx) {
        return wocx + (rx - wocx) * fdtdOverlayScale;
      };
      auto scaleZ = [&](float rz) {
        return wocz + (rz - wocz) * fdtdOverlayScale;
      };

      for (const coord::FDTDObstacle &obs : fdtd.obstacles) {
        if (!obs.active)
          continue;
        const float ox0 = scaleX(static_cast<float>(fdtd.worldX(obs.ix0)));
        const float ox1 = scaleX(static_cast<float>(fdtd.worldX(obs.ix1 + 1)));
        const float oz0 = scaleZ(static_cast<float>(fdtd.worldZ(obs.iy0)));
        const float oz1 = scaleZ(static_cast<float>(fdtd.worldZ(obs.iy1 + 1)));
        const float oy = 0.04f;
        // PEC = yellow, dielectric = cyan
        const coord::Vec3 wcol = (obs.sigma > 1.0) ? coord::Vec3{1.0, 0.85, 0.1}
                                                   : coord::Vec3{0.1, 0.9, 0.9};
        renderer.addLine({ox0, oy, oz0}, {ox1, oy, oz0}, wcol);
        renderer.addLine({ox1, oy, oz0}, {ox1, oy, oz1}, wcol);
        renderer.addLine({ox1, oy, oz1}, {ox0, oy, oz1}, wcol);
        renderer.addLine({ox0, oy, oz1}, {ox0, oy, oz0}, wcol);
      }
      // Source marker
      if (fdtd.stepCount >= 0) {
        const float sxw =
            scaleX(static_cast<float>(fdtd.worldX(fdtd.source.ix)));
        const float szw =
            scaleZ(static_cast<float>(fdtd.worldZ(fdtd.source.iy)));
        renderer.addPoint({sxw, 0.06, szw}, {1.0, 1.0, 0.2});
        if (fdtd.source.planeWave) {
          const float sz0 =
              scaleZ(static_cast<float>(fdtd.worldZ(fdtd.npml + 1)));
          const float sz1 =
              scaleZ(static_cast<float>(fdtd.worldZ(fdtd.Ny - fdtd.npml - 2)));
          renderer.addLine({sxw, 0.04f, sz0}, {sxw, 0.04f, sz1},
                           {1.0, 1.0, 0.2});
        }
      }
    }

    // Fast sampling during field-line tracing: far-field dipole shortcut +
    // reduced loop segments.  Probe / heatmap / Poynting stay at full accuracy.
    simulation.fastSampling = true;
    if (showElectricLines)
      vizrt::renderFieldLines(renderer, simulation, vizrt::FieldKind::Electric,
                              seedsPerObject, lineStepSize, lineMaxSteps,
                              fieldBounds, arrowEvery, {1.0, 0.65, 0.1},
                              {1.0, 0.65, 0.1});

    if (showMagneticLines)
      vizrt::renderFieldLines(renderer, simulation, vizrt::FieldKind::Magnetic,
                              seedsPerObject, lineStepSize, lineMaxSteps,
                              fieldBounds, arrowEvery, {0.3, 0.95, 1.0},
                              {0.3, 0.95, 1.0});
    simulation.fastSampling = false;

    // ── Gaussian surface flux (Gauss's Law) ───────────────────────────
    if (gaussSurface.visible) {
      constexpr double kEps0G = 8.8541878128e-12;
      const double goldenAngle = vizrt::kPi * (1.0 + std::sqrt(5.0));
      const int N = std::max(8, std::min(gaussSurface.samples, 256));
      const double r = gaussSurface.radius;
      const double dA = 4.0 * vizrt::kPi * r * r / N;
      double fluxSum = 0.0;
      for (int i = 0; i < N; ++i) {
        const double zn = 1.0 - (2.0 * i + 1.0) / N;
        const double rc = std::sqrt(std::max(0.0, 1.0 - zn * zn));
        const double ph = goldenAngle * i;
        const coord::Vec3 ni{rc * std::cos(ph), zn, rc * std::sin(ph)};
        const coord::Vec3 pt = gaussSurface.center + ni * r;
        const auto fs = simulation.sampleAt(pt);
        fluxSum +=
            fs.electric.x * ni.x + fs.electric.y * ni.y + fs.electric.z * ni.z;
      }
      gaussSurface.flux = fluxSum * dA;
      gaussSurface.qEnc = gaussSurface.flux * kEps0G;
    }

    if (showWaves)
      vizrt::renderEMWaves(renderer, waves, simTime);

    if (heatMap.visible)
      vizrt::renderHeatMap(renderer, simulation, heatMap);

    if (poyntingViz.visible)
      vizrt::renderPoynting(renderer, simulation, poyntingViz);

    vizrt::renderGaussSurface(renderer, gaussSurface);

    if (showParticles)
      vizrt::renderTestParticles(renderer, testParticles);

    renderer.render(vp, 10.0f);

    // ── FDTD Ez overlay (textured quad on Y=0 plane) ─────────────────
    if (fdtd.showOverlay && fdtdTexture && fdtd.stepCount > 0) {
      // Raw physics extents
      const float rwx0 = static_cast<float>(fdtd.worldX(0));
      const float rwx1 = static_cast<float>(fdtd.worldX(fdtd.Nx));
      const float rwz0 = static_cast<float>(fdtd.worldZ(0));
      const float rwz1 = static_cast<float>(fdtd.worldZ(fdtd.Ny));
      // Scale around centre for visual size control
      const float fcx = (rwx0 + rwx1) * 0.5f;
      const float fcz = (rwz0 + rwz1) * 0.5f;
      const float wx0 = fcx + (rwx0 - fcx) * fdtdOverlayScale;
      const float wx1 = fcx + (rwx1 - fcx) * fdtdOverlayScale;
      const float wz0 = fcz + (rwz0 - fcz) * fdtdOverlayScale;
      const float wz1 = fcz + (rwz1 - fcz) * fdtdOverlayScale;
      // Texture layout: width=Ny, height=Nx → u sweeps j(z), v sweeps i(x)
      const float quad[4][5] = {
          {wx0, 0.0f, wz0, 0.0f, 0.0f},
          {wx0, 0.0f, wz1, 1.0f, 0.0f},
          {wx1, 0.0f, wz1, 1.0f, 1.0f},
          {wx1, 0.0f, wz0, 0.0f, 1.0f},
      };
      glBindBuffer(GL_ARRAY_BUFFER, fdtdQuadVBO);
      glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(quad), quad);
      glBindBuffer(GL_ARRAY_BUFFER, 0);
      glEnable(GL_BLEND);
      glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
      glUseProgram(fdtdQuadProg);
      glUniformMatrix4fv(glGetUniformLocation(fdtdQuadProg, "uVP"), 1, GL_FALSE,
                         vp.m.data());
      glActiveTexture(GL_TEXTURE0);
      glBindTexture(GL_TEXTURE_2D, fdtdTexture);
      glUniform1i(glGetUniformLocation(fdtdQuadProg, "uTex"), 0);
      glBindVertexArray(fdtdQuadVAO);
      glDrawArrays(GL_TRIANGLE_FAN, 0, 4);
      glBindVertexArray(0);
      glBindTexture(GL_TEXTURE_2D, 0);
      glUseProgram(0);
      glDisable(GL_BLEND);
    }

    // ── Laplace/Poisson phi overlay ───────────────────────────────────
    if (poisson.showOverlay && poissonTexture && poisson.iterCount > 0) {
      const float wx0 = static_cast<float>(poisson.worldX(0));
      const float wx1 = static_cast<float>(poisson.worldX(poisson.Nx));
      const float wz0 = static_cast<float>(poisson.worldZ(0));
      const float wz1 = static_cast<float>(poisson.worldZ(poisson.Ny));
      const float quad[4][5] = {
          {wx0, 0.0f, wz0, 0.0f, 0.0f},
          {wx0, 0.0f, wz1, 1.0f, 0.0f},
          {wx1, 0.0f, wz1, 1.0f, 1.0f},
          {wx1, 0.0f, wz0, 0.0f, 1.0f},
      };
      glBindBuffer(GL_ARRAY_BUFFER, fdtdQuadVBO);
      glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(quad), quad);
      glBindBuffer(GL_ARRAY_BUFFER, 0);
      glEnable(GL_BLEND);
      glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
      glUseProgram(fdtdQuadProg);
      glUniformMatrix4fv(glGetUniformLocation(fdtdQuadProg, "uVP"), 1, GL_FALSE,
                         vp.m.data());
      glActiveTexture(GL_TEXTURE0);
      glBindTexture(GL_TEXTURE_2D, poissonTexture);
      glUniform1i(glGetUniformLocation(fdtdQuadProg, "uTex"), 0);
      glBindVertexArray(fdtdQuadVAO);
      glDrawArrays(GL_TRIANGLE_FAN, 0, 4);
      glBindVertexArray(0);
      glBindTexture(GL_TEXTURE_2D, 0);
      glUseProgram(0);
      glDisable(GL_BLEND);
    }
    // ── Laplace E-arrows + BC wireframes (via renderer) ───────────────
    if (poisson.showOverlay && poisson.iterCount > 0) {
      if (poisson.showEArrows) {
        const int skip = poisson.arrowSkip;
        const float asc = poisson.arrowScale;
        const coord::Vec3 ac{1.0, 0.85, 0.2};
        for (int i = skip; i < poisson.Nx - skip; i += skip) {
          for (int j = skip; j < poisson.Ny - skip; j += skip) {
            const float ex = static_cast<float>(poisson.Ex(i, j));
            const float ez = static_cast<float>(poisson.Ez(i, j));
            const float mag = std::sqrt(ex * ex + ez * ez);
            if (mag < 1e-10f)
              continue;
            const float wx = static_cast<float>(poisson.worldX(i));
            const float wz = static_cast<float>(poisson.worldZ(j));
            const float nx_ = ex / mag * asc;
            const float nz_ = ez / mag * asc;
            renderer.addLine({wx, 0.03, wz}, {wx + nx_, 0.03, wz + nz_}, ac);
            const float hx = nz_ * 0.25f, hz = -nx_ * 0.25f;
            renderer.addLine(
                {wx + nx_, 0.03, wz + nz_},
                {wx + nx_ * 0.65f + hx, 0.03, wz + nz_ * 0.65f + hz}, ac);
            renderer.addLine(
                {wx + nx_, 0.03, wz + nz_},
                {wx + nx_ * 0.65f - hx, 0.03, wz + nz_ * 0.65f - hz}, ac);
          }
        }
      }
      for (const coord::PoissonBC &bc : poisson.bcs) {
        if (!bc.active)
          continue;
        const float bx0 = static_cast<float>(poisson.worldX(bc.ix0));
        const float bx1 = static_cast<float>(poisson.worldX(bc.ix1 + 1));
        const float bz0 = static_cast<float>(poisson.worldZ(bc.iy0));
        const float bz1 = static_cast<float>(poisson.worldZ(bc.iy1 + 1));
        const coord::Vec3 bcol = (bc.voltage >= 0) ? coord::Vec3{1.0, 0.5, 0.1}
                                                   : coord::Vec3{0.2, 0.5, 1.0};
        renderer.addLine({bx0, 0.05f, bz0}, {bx1, 0.05f, bz0}, bcol);
        renderer.addLine({bx1, 0.05f, bz0}, {bx1, 0.05f, bz1}, bcol);
        renderer.addLine({bx1, 0.05f, bz1}, {bx0, 0.05f, bz1}, bcol);
        renderer.addLine({bx0, 0.05f, bz1}, {bx0, 0.05f, bz0}, bcol);
      }
    }

    glDisable(GL_DEPTH_TEST);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glEnable(GL_DEPTH_TEST);
    // Screenshot (captured after all rendering, before swap)
    if (doScreenshot) {
      doScreenshot = false;
      vizrt::saveTGA(ssPath, dispW, dispH);
      std::fprintf(stderr, "Screenshot saved: %s\n", ssPath);
    }

    glfwSwapBuffers(window);
  }

  // ── Shutdown ───────────────────────────────────────────────────────────
  glDeleteTextures(1, &poissonTexture);
  glDeleteTextures(1, &fdtdTexture);
  glDeleteProgram(fdtdQuadProg);
  glDeleteVertexArrays(1, &fdtdQuadVAO);
  glDeleteBuffers(1, &fdtdQuadVBO);
  renderer.shutdown();
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();
  return 0;
}