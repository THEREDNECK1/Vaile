#include "win_res.hpp"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <shellapi.h>
#include <cstdio>

namespace vaile::res {
const unsigned char* get_rcdata_bytes(int res_id, int& out_size) {
    out_size = 0;
    HRSRC res = FindResourceA(nullptr, MAKEINTRESOURCEA(res_id), MAKEINTRESOURCEA(10));
    if (!res) return nullptr;
    HGLOBAL mem = LoadResource(nullptr, res);
    if (!mem) return nullptr;
    DWORD sz = SizeofResource(nullptr, res);
    void* ptr = LockResource(mem);
    if (!ptr || sz == 0) return nullptr;
    out_size = static_cast<int>(sz);
    return static_cast<const unsigned char*>(ptr);
}

void open_file(const char* path) {
    if (path && path[0] != '\0') {
        ShellExecuteA(nullptr, "open", path, nullptr, nullptr, SW_SHOWNORMAL);
    }
}

void attach_parent_console() {
    if (AttachConsole(ATTACH_PARENT_PROCESS)) {
        FILE* f = nullptr;
        freopen_s(&f, "CONOUT$", "w", stdout);
        freopen_s(&f, "CONOUT$", "w", stderr);
    }
}
}
#else
namespace vaile::res {
const unsigned char* get_rcdata_bytes(int, int& out_size) {
    out_size = 0;
    return nullptr;
}
void open_file(const char*) {}
void attach_parent_console() {}
}
#endif
