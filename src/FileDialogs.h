#pragma once
#include <string>

// Cross-platform native file-picker dialogs.
//   Windows : Win32 GetOpenFileName / GetSaveFileName
//   Linux   : Python tkinter
// Returns the chosen path, or empty string if cancelled.

namespace fd {

// Returns the path the user chose to save to (may not exist yet).
// filterPattern e.g. "*.em"  filterDesc e.g. "Scene files"
std::string saveFileDialog(const char* title,
                           const char* defaultPath,
                           const char* filterPattern  = nullptr,
                           const char* filterDesc     = nullptr);

// Returns the path the user chose to open (must exist).
std::string openFileDialog(const char* title,
                           const char* defaultPath,
                           const char* filterPattern  = nullptr,
                           const char* filterDesc     = nullptr);

} // namespace fd
