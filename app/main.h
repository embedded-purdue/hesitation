#pragma once

#include "app/src/gui/gui.h"
#include "app/src/PythonProcess.h"

class GLFWwindow;

// Owns the application modules and manages their lifecycles.
// Does not facilitate communication between modules.
class Application {
  public:
    Application();
    ~Application();

    bool Initialize();
    void Run();
    void Shutdown();

  private:
    GLFWwindow* m_window;
    GUI m_gui;
    PythonProcess m_python;
    bool m_initialized = false;
};
