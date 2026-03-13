#include "FileDialogs.h"
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>


// ===========================================================================
// Cross-platform file dialog implementation.
//   Windows : Win32 GetOpenFileName / GetSaveFileName  (commdlg.h)
//   Linux   : Python tkinter spawned via temp script
// ===========================================================================

#ifdef _WIN32
// ---- Windows implementation ------------------------------------------------
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <commdlg.h>
#include <shlobj.h>    // SHGetFolderPathA (optional, for default paths)
#include <algorithm>   // std::replace

namespace fd {

// Convert forward-slashes to back-slashes for Win32 API.
static std::string toBackslash(std::string s) {
    std::replace(s.begin(), s.end(), '/', '\\');
    return s;
}

// Build the double-null terminated filter string expected by OPENFILENAME.
// e.g.  desc = "Scene files", pat = "*.em"
//   -> "Scene files\0*.em\0All files\0*.*\0\0"
static std::string buildFilter(const char* filterDesc, const char* filterPattern) {
    std::string filter;
    if (filterPattern && *filterPattern) {
        std::string desc = (filterDesc && *filterDesc) ? filterDesc : filterPattern;
        filter += desc;
        filter += '\0';
        filter += filterPattern;
        filter += '\0';
    }
    filter += "All files";
    filter += '\0';
    filter += "*.*";
    filter += '\0';
    return filter;
}

std::string saveFileDialog(const char* title, const char* defaultPath,
                           const char* filterPattern, const char* filterDesc)
{
    char szFile[MAX_PATH] = {};

    // Pre-fill the filename portion if supplied.
    if (defaultPath && *defaultPath) {
        std::string dp = toBackslash(defaultPath);
        auto slash = dp.rfind('\\');
        if (slash != std::string::npos)
            strncpy(szFile, dp.substr(slash + 1).c_str(), MAX_PATH - 1);
        else
            strncpy(szFile, dp.c_str(), MAX_PATH - 1);
    }

    std::string filter = buildFilter(filterDesc, filterPattern);

    // Figure out initial directory.
    std::string initDir;
    if (defaultPath && *defaultPath) {
        std::string dp = toBackslash(defaultPath);
        auto slash = dp.rfind('\\');
        if (slash != std::string::npos)
            initDir = dp.substr(0, slash);
    }

    OPENFILENAMEA ofn   = {};
    ofn.lStructSize     = sizeof(ofn);
    ofn.hwndOwner       = nullptr;
    ofn.lpstrFilter     = filter.c_str();
    ofn.lpstrFile       = szFile;
    ofn.nMaxFile        = MAX_PATH;
    ofn.lpstrTitle      = (title && *title) ? title : "Save File";
    ofn.lpstrInitialDir = initDir.empty() ? nullptr : initDir.c_str();
    ofn.Flags           = OFN_OVERWRITEPROMPT | OFN_NOCHANGEDIR;

    if (GetSaveFileNameA(&ofn))
        return std::string(szFile);
    return {};
}

std::string openFileDialog(const char* title, const char* defaultPath,
                           const char* filterPattern, const char* filterDesc)
{
    char szFile[MAX_PATH] = {};

    std::string filter = buildFilter(filterDesc, filterPattern);

    std::string initDir;
    if (defaultPath && *defaultPath) {
        std::string dp = toBackslash(defaultPath);
        auto slash = dp.rfind('\\');
        if (slash != std::string::npos)
            initDir = dp.substr(0, slash);
    }

    OPENFILENAMEA ofn   = {};
    ofn.lStructSize     = sizeof(ofn);
    ofn.hwndOwner       = nullptr;
    ofn.lpstrFilter     = filter.c_str();
    ofn.lpstrFile       = szFile;
    ofn.nMaxFile        = MAX_PATH;
    ofn.lpstrTitle      = (title && *title) ? title : "Open File";
    ofn.lpstrInitialDir = initDir.empty() ? nullptr : initDir.c_str();
    ofn.Flags           = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;

    if (GetOpenFileNameA(&ofn))
        return std::string(szFile);
    return {};
}

} // namespace fd

#else
// ---- Linux implementation (Python tkinter) ---------------------------------
#include <unistd.h>

namespace fd {

static std::string captureFile(const std::string& scriptPath)
{
    std::string outPath = scriptPath + ".out";
    std::string cmd = "python3 " + scriptPath + " > " + outPath + " 2>/dev/null";
    int _rc = std::system(cmd.c_str()); (void)_rc;

    std::string result;
    std::ifstream f(outPath);
    if (f) std::getline(f, result);
    std::remove(outPath.c_str());
    std::remove(scriptPath.c_str());
    return result;
}

static std::string writeTempScript(const std::string& src)
{
    char tmpl[] = "/tmp/coord_dlg_XXXXXX.py";
    int fd = mkstemps(tmpl, 3);
    if (fd < 0) return {};
    ssize_t _w = write(fd, src.c_str(), src.size()); (void)_w;
    close(fd);
    return tmpl;
}

static std::string pyStr(const std::string& s)
{
    std::string out = "\"";
    for (char c : s) {
        if      (c == '"')  out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else                out += c;
    }
    out += "\"";
    return out;
}

static std::string tkSave(const char* title, const char* defaultPath,
                           const char* filterPattern, const char* filterDesc)
{
    std::string t    = title && *title ? title : "Save File";
    std::string pat  = filterPattern && *filterPattern ? filterPattern : "*";
    std::string desc = filterDesc    && *filterDesc    ? filterDesc    : pat;
    std::string init = defaultPath   && *defaultPath   ? defaultPath   : ".";

    std::string initDir, initFile;
    {
        auto slash = init.rfind('/');
        if (slash != std::string::npos) {
            initDir  = init.substr(0, slash);
            initFile = init.substr(slash + 1);
        } else {
            initDir = ".";
            initFile = init;
        }
    }

    std::string src =
        "import tkinter\n"
        "import tkinter.filedialog\n"
        "root = tkinter.Tk()\n"
        "root.withdraw()\n"
        "root.attributes('-topmost', True)\n"
        "p = tkinter.filedialog.asksaveasfilename(\n"
        "    title=" + pyStr(t) + ",\n"
        "    filetypes=[(" + pyStr(desc) + ", " + pyStr(pat) + "), ('All files', '*')],\n"
        "    initialdir=" + pyStr(initDir) + ",\n"
        "    initialfile=" + pyStr(initFile) + ")\n"
        "print(p if p else '', end='')\n";

    std::string script = writeTempScript(src);
    if (script.empty()) return {};
    return captureFile(script);
}

static std::string tkOpen(const char* title, const char* defaultPath,
                           const char* filterPattern, const char* filterDesc)
{
    std::string t    = title && *title ? title : "Open File";
    std::string pat  = filterPattern && *filterPattern ? filterPattern : "*";
    std::string desc = filterDesc    && *filterDesc    ? filterDesc    : pat;
    std::string init = defaultPath   && *defaultPath   ? defaultPath   : ".";

    std::string initDir;
    {
        auto slash = init.rfind('/');
        initDir = (slash != std::string::npos) ? init.substr(0, slash) : ".";
    }

    std::string src =
        "import tkinter\n"
        "import tkinter.filedialog\n"
        "root = tkinter.Tk()\n"
        "root.withdraw()\n"
        "root.attributes('-topmost', True)\n"
        "p = tkinter.filedialog.askopenfilename(\n"
        "    title=" + pyStr(t) + ",\n"
        "    filetypes=[(" + pyStr(desc) + ", " + pyStr(pat) + "), ('All files', '*')],\n"
        "    initialdir=" + pyStr(initDir) + ")\n"
        "print(p if p else '', end='')\n";

    std::string script = writeTempScript(src);
    if (script.empty()) return {};
    return captureFile(script);
}

std::string saveFileDialog(const char* title, const char* defaultPath,
                           const char* filterPattern, const char* filterDesc)
{
    return tkSave(title, defaultPath, filterPattern, filterDesc);
}

std::string openFileDialog(const char* title, const char* defaultPath,
                           const char* filterPattern, const char* filterDesc)
{
    return tkOpen(title, defaultPath, filterPattern, filterDesc);
}

} // namespace fd

#endif // _WIN32
