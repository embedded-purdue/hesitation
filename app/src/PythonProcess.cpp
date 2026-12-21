
#include "PythonProcess.h"

#include <iostream>
#include <string>

#ifdef _WIN32
#include <filesystem>
#endif

PythonProcess::~PythonProcess() {
    Stop();
}

bool PythonProcess::Start() {
#ifdef _WIN32

    if (IsRunning())
        return true;

    const std::filesystem::path pythonPath = HESITATION_PYTHON_EXECUTABLE_PATH;

    const std::filesystem::path scriptPath = HESITATION_PYTHON_SCRIPT_PATH;

    const std::filesystem::path workingDirectory = scriptPath.parent_path();

    std::wstring commandLine = L"\"" + pythonPath.wstring() + L"\" \"" + scriptPath.wstring() +
                               L"\" --publish-endpoint tcp://127.0.0.1:5555"
                               L" --subscribe-endpoint tcp://127.0.0.1:5556";

    STARTUPINFOW startupInfo{};
    startupInfo.cb = sizeof(startupInfo);

    PROCESS_INFORMATION processInfo{};

    const BOOL success =
        CreateProcessW(pythonPath.c_str(), commandLine.data(), nullptr, nullptr, FALSE, 0, nullptr,
                       workingDirectory.c_str(), &startupInfo, &processInfo);

    if (!success) {
        std::cerr << "[PythonProcess] Failed to launch Python. Error: " << GetLastError() << '\n';
        return false;
    }

    CloseHandle(processInfo.hThread);

    m_processHandle = processInfo.hProcess;

    std::cout << "[PythonProcess] Python process launched. PID: " << processInfo.dwProcessId
              << '\n';

    return true;

#else
    std::cerr << "[PythonProcess] Unsupported platform.\n";
    return false;
#endif
}

void PythonProcess::Stop() {
#ifdef _WIN32

    if (!m_processHandle)
        return;

    if (IsRunning()) {
        std::cout << "[PythonProcess] Stopping Python process.\n";

        TerminateProcess(m_processHandle, 0);
        WaitForSingleObject(m_processHandle, INFINITE);
    }

    CloseHandle(m_processHandle);
    m_processHandle = nullptr;

#endif
}

bool PythonProcess::IsRunning() const {
#ifdef _WIN32

    if (!m_processHandle)
        return false;

    return WaitForSingleObject(m_processHandle, 0) == WAIT_TIMEOUT;

#else
    return false;
#endif
}
