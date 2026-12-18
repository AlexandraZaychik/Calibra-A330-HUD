#include "model.hpp"

#include <windows.h>
#include <algorithm>
#include <array>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {
namespace fs = std::filesystem;
using File = std::optional<std::string>;

const fs::path acfPath = L"A330-200.acf";
const fs::path cockpitPath = L"objects/cockpit/A330_cockpit.obj";
const std::array assets = {
    L"objects/CalibraHUD.obj", L"objects/CalibraHUDGlass.obj",
    L"objects/CalibraHUD.png", L"objects/CalibraHUD_LIT.png",
};
constexpr std::string_view marker = "# CalibraHUD";
constexpr std::array attachmentNames = {"CalibraHUD.obj", "CalibraHUDGlass.obj"};

std::string_view resource(unsigned id) {
    const auto entry = FindResourceW(nullptr, MAKEINTRESOURCEW(id), RT_RCDATA);
    const auto data = static_cast<const char*>(LockResource(LoadResource(nullptr, entry)));
    if (!data) throw std::runtime_error("HUD resource");
    return {data, SizeofResource(nullptr, entry)};
}

std::string textResource(unsigned id) {
    std::string text(resource(id));
    std::erase(text, '\r');
    return text;
}

std::string_view lineAt(std::string_view text, size_t start) {
    auto line = text.substr(start, text.find('\n', start) - start);
    if (line.ends_with('\r')) line.remove_suffix(1);
    return line;
}

std::string_view lineEnding(std::string_view text) {
    const auto end = text.find('\n');
    return end != std::string_view::npos && end > 0 && text[end - 1] == '\r' ? "\r\n" : "\n";
}

void addLines(std::string& dest, std::string_view lines, std::string_view eol) {
    while (!lines.empty()) {
        const auto line = lineAt(lines, 0);
        dest.append(line).append(eol);
        const auto end = lines.find('\n');
        if (end == std::string_view::npos) break;
        lines.remove_prefix(end + 1);
    }
}

bool hasAttachment(std::string_view text, std::string_view name) {
    const auto field = "/_v10_att_file_stl " + std::string(name);
    for (auto pos = text.find(field); pos != std::string_view::npos; pos = text.find(field, pos + 1)) {
        if (lineAt(text, pos) == field) return true;
    }
    return false;
}

std::string patchAcf(std::string text, bool chinese) {
    const auto eol = lineEnding(text);
    constexpr std::string_view field = "P _obja/count ";
    const auto pos = text.find(field);
    int count = 0;
    if (pos == std::string::npos ||
        !(std::istringstream(std::string(lineAt(text, pos).substr(field.size()))) >> count) ||
        count < 0) {
        throw std::wstring(chinese ? L"找不到 ACF 的附件表。\n" :
            L"Aircraft attachment table not found.\n") + acfPath.wstring();
    }

    std::string block;
    const auto storage = textResource(101);
    const std::string_view templates(storage);
    std::array<int, 2> index = {-1, -1};
    for (size_t i = 0; i < attachmentNames.size(); ++i) {
        if (!hasAttachment(text, attachmentNames[i])) index[i] = count++;
    }
    const auto split = templates.find("\n\n");
    const std::array fields = {templates.substr(0, split), templates.substr(split + 2)};
    for (size_t i = 0; i < fields.size(); ++i) {
        if (index[i] < 0) continue;
        const auto prefix = "P _obja/" + std::to_string(index[i]) + "/";
        std::istringstream rows{std::string(fields[i])};
        for (std::string row; std::getline(rows, row);) {
            block.append(prefix).append(row).append(eol);
        }
    }
    if (!block.empty()) {
        block.append(field).append(std::to_string(count));
        text.replace(pos, lineAt(text, pos).size(), block);
    }
    return text;
}

std::string patchCockpit(std::string text, bool chinese) {
    if (text.find(marker) != std::string::npos) return text;
    const auto eol = lineEnding(text);
    size_t countsAt = std::string::npos, firstIndex = std::string::npos, indexEnd = 0;
    for (size_t pos = 0; pos < text.size();) {
        const auto line = lineAt(text, pos);
        const auto newline = text.find('\n', pos);
        const auto next = newline == std::string::npos ? text.size() : newline + 1;
        if (line.starts_with("POINT_COUNTS")) countsAt = pos;
        if (line.starts_with("IDX ") || line.starts_with("IDX\t") ||
            line.starts_with("IDX10 ") || line.starts_with("IDX10\t")) {
            if (firstIndex == std::string::npos) firstIndex = pos;
            indexEnd = next;
        }
        pos = next;
    }
    std::string keyword;
    int vertices = 0, lines = 0, lights = 0, indices = 0;
    if (countsAt == std::string::npos || firstIndex == std::string::npos ||
        !(std::istringstream(std::string(lineAt(text, countsAt))) >>
          keyword >> vertices >> lines >> lights >> indices)) {
        throw std::wstring(chinese ? L"找不到座舱 OBJ 的顶点或索引表。\n" :
            L"Cockpit vertex or index table not found.\n") + cockpitPath.wstring();
    }

    const auto storage = textResource(102);
    const std::string_view mesh(storage);
    const auto vertexEnd = mesh.find("\n\n");
    const auto indexStart = vertexEnd + 2;
    const auto commandStart = mesh.find("\n\n", indexStart) + 2;
    const auto vertexRows = mesh.substr(0, vertexEnd + 1);
    std::string newVertices;
    addLines(newVertices, vertexRows, eol);
    const auto addedVertices = std::count(vertexRows.begin(), vertexRows.end(), '\n');

    std::istringstream numbers{std::string(mesh.substr(indexStart, commandStart - indexStart - 2))};
    std::vector<int> extraIndices;
    for (int index; numbers >> index;) extraIndices.push_back(vertices + index);
    std::string newIndices;
    if (text[indexEnd - 1] != '\n') newIndices.append(eol);
    for (size_t i = 0; i < extraIndices.size();) {
        const size_t count = extraIndices.size() - i >= 10 ? 10 : 1;
        newIndices += count == 10 ? "IDX10" : "IDX";
        for (size_t j = 0; j < count; ++j) newIndices += " " + std::to_string(extraIndices[i++]);
        newIndices.append(eol);
    }

    std::string commands(eol);
    std::istringstream commandRows{std::string(mesh.substr(commandStart))};
    for (std::string row; std::getline(commandRows, row);) {
        if (row.starts_with("TRIS ")) {
            const auto end = row.find(' ', 5);
            row.replace(5, end - 5, std::to_string(indices + std::stoi(row.substr(5, end - 5))));
        }
        commands.append(row).append(eol);
    }
    text.append(commands);
    text.insert(indexEnd, newIndices);
    text.insert(firstIndex, newVertices);
    text.replace(countsAt, lineAt(text, countsAt).size(),
        "POINT_COUNTS " + std::to_string(vertices + addedVertices) + " " + std::to_string(lines) +
        " " + std::to_string(lights) + " " + std::to_string(indices + extraIndices.size()));
    return text;
}

File read(const fs::path& path, bool chinese, bool required = false) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in && !required && !fs::exists(path)) return std::nullopt;
    if (in) {
        const auto size = in.tellg();
        if (size >= 0) {
            std::string data(static_cast<size_t>(size), '\0');
            if (in.seekg(0).read(data.data(), size)) return data;
        }
    }
    throw std::wstring(chinese ? L"无法读取文件。\n" : L"Could not read the file.\n") + path.wstring();
}

void write(const fs::path& path, const File& data, bool chinese) {
    if (data) {
        auto temp = path;
        temp += L".tmp." + std::to_wstring(GetCurrentProcessId());
        const auto file = CreateFileW(temp.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW,
            FILE_ATTRIBUTE_NORMAL, nullptr);
        if (file != INVALID_HANDLE_VALUE) {
            DWORD written = 0;
            const bool ok = data->size() <= MAXDWORD &&
                WriteFile(file, data->data(), static_cast<DWORD>(data->size()), &written, nullptr) &&
                written == data->size() && FlushFileBuffers(file);
            CloseHandle(file);
            if (ok && MoveFileExW(temp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING)) return;
            DeleteFileW(temp.c_str());
        }
    } else if (DeleteFileW(path.c_str()) || GetLastError() == ERROR_FILE_NOT_FOUND) {
        return;
    }
    throw std::wstring(chinese ? L"无法写入文件。\n" : L"Could not write the file.\n") + path.wstring();
}

fs::path backupPath(fs::path path) {
    path += L".hud_backup";
    return path;
}

struct Change {
    fs::path path;
    File before;
    File after;
};

void writeChanges(const std::vector<Change>& changes, bool chinese) {
    size_t done = 0;
    try {
        for (const auto& change : changes) {
            if (change.before != change.after) write(change.path, change.after, chinese);
            ++done;
        }
    } catch (const std::wstring& error) {
        bool rolledBack = true;
        while (done > 0) {
            const auto& change = changes[--done];
            // Keep original copies on disk even if a later write fails.
            if (change.path.extension() == L".hud_backup" || change.before == change.after) continue;
            try { write(change.path, change.before, chinese); }
            catch (const std::wstring&) { rolledBack = false; }
        }
        if (rolledBack) throw;
        throw error + (chinese ? L"\n自动还原未完成，可使用「恢复备份」。" :
            L"\nAutomatic rollback was incomplete. Use Restore backup.");
    }
}

struct OperationLock {
    HANDLE handle;
    ~OperationLock() { if (handle != INVALID_HANDLE_VALUE) CloseHandle(handle); }
};
} // namespace

void applyHud(const fs::path& folder, bool restore, bool chinese) {
    const auto root = fs::absolute(folder);
    const OperationLock lock{CreateFileW((root / L".hud_install.lock").c_str(), GENERIC_WRITE, 0,
        nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_TEMPORARY | FILE_FLAG_DELETE_ON_CLOSE, nullptr)};
    if (lock.handle == INVALID_HANDLE_VALUE) {
        throw std::wstring(chinese ? L"无法打开机模目录进行写入。\n" :
            L"Could not open the aircraft folder for writing.\n") + root.wstring();
    }
    const auto acf = root / acfPath;
    const auto cockpit = root / cockpitPath;
    std::vector<Change> changes;
    if (restore) {
        changes.push_back({acf, read(acf, chinese), read(backupPath(acf), chinese, true)});
        changes.push_back({cockpit, read(cockpit, chinese), read(backupPath(cockpit), chinese, true)});
        for (const auto* relative : assets) {
            const auto path = root / relative;
            changes.push_back({path, read(path, chinese), read(backupPath(path), chinese)});
        }
    } else {
        auto aircraft = read(acf, chinese, true);
        auto model = read(cockpit, chinese, true);
        auto patchedAircraft = patchAcf(*aircraft, chinese);
        auto patchedModel = patchCockpit(*model, chinese);
        const bool alreadyInstalled = hasAttachment(*aircraft, attachmentNames[0]) ||
            model->find(marker) != std::string::npos;

        for (const auto* original : {&acf, &cockpit}) {
            auto backup = backupPath(*original);
            if (!fs::exists(backup)) {
                changes.push_back({std::move(backup), std::nullopt, original == &acf ? aircraft : model});
            }
        }
        for (size_t i = 0; i < assets.size(); ++i) {
            const auto path = root / assets[i];
            auto current = read(path, chinese);
            const auto backup = backupPath(path);
            if (!alreadyInstalled && current && !fs::exists(backup)) {
                changes.push_back({backup, std::nullopt, current});
            }
            changes.push_back({path, std::move(current), std::string(resource(103 + static_cast<unsigned>(i)))});
        }
        changes.push_back({cockpit, std::move(model), std::move(patchedModel)});
        changes.push_back({acf, std::move(aircraft), std::move(patchedAircraft)});
    }
    writeChanges(changes, chinese);
}
