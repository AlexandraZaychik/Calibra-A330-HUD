#pragma once

#include <filesystem>

// Errors carry a localized message for the installer window.
void applyHud(const std::filesystem::path& folder, bool restore, bool chinese);
