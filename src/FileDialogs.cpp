#include "FileDialogs.h"
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <array>
#include <unistd.h>

// ---------------------------------------------------------------------------
// File dialog implementation using Python's tkinter.
// We write a small Python script to a temp file and execute it to avoid
// any shell quoting issues with popen("-c '...'").
// ---------------------------------------------------------------------------

namespace fd {

static std::string captureFile(const std::string& scriptPath)
{
    // Run the script, capture stdout into a temp output file, then read it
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

// Write Python source to a temp file and return the path.
static std::string writeTempScript(const std::string& src)
{
    char tmpl[] = "/tmp/coord_dlg_XXXXXX.py";
    // mkstemps creates the file; we write src into it.
    int fd = mkstemps(tmpl, 3); // suffix len = 3 (".py")
    if (fd < 0) return {};
    ssize_t _w = write(fd, src.c_str(), src.size()); (void)_w;
    close(fd);
    return tmpl;
}

// Escape a string as a Python double-quoted literal.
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

// --------------------------------------------------------------------------
// Public API
// --------------------------------------------------------------------------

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
