#pragma once

#include <string>

#ifdef _WIN32
#include <windows.h>
#endif

class PythonProcess {
  public:
    PythonProcess() = default;
    ~PythonProcess();

    bool Start();
    void Stop();
    bool IsRunning() const;

  private:
#ifdef _WIN32
    HANDLE m_processHandle = nullptr;
#endif
};
