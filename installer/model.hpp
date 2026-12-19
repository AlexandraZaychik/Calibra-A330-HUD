#pragma once

#include <filesystem>

enum class Action { Add, Remove, Restore };

// Errors carry a localized message for the installer window.
void applyHud(const std::filesystem::path& folder, Action action, bool chinese);
