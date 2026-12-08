#include "win_install.hpp"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <shlobj.h>
#include <shobjidl.h>
#include <shellapi.h>

#include <filesystem>
#include <fstream>
#include <vector>

namespace fs = std::filesystem;

namespace vinst {

namespace {

std::wstring utf8_to_wide(const std::string& s) {
    if (s.empty()) return {};
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, nullptr, 0);
    std::wstring w(n > 0 ? n - 1 : 0, L'\0');
    if (n > 1) {
        MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, w.data(), n);
    }
    return w;
}

std::string wide_to_utf8(const std::wstring& w) {
    if (w.empty()) return {};
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, nullptr, 0, nullptr, nullptr);
    std::string s(n > 0 ? n - 1 : 0, '\0');
    if (n > 1) {
        WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, s.data(), n, nullptr, nullptr);
    }
    return s;
}

bool create_lnk(const fs::path& lnk_path, const fs::path& target_exe, const fs::path& work_dir) {
    IShellLinkW* psl = nullptr;
    HRESULT hr = CoCreateInstance(CLSID_ShellLink, nullptr, CLSCTX_INPROC_SERVER, IID_IShellLinkW, reinterpret_cast<void**>(&psl));
    if (FAILED(hr) || !psl) return false;

    psl->SetPath(target_exe.c_str());
    psl->SetWorkingDirectory(work_dir.c_str());
    psl->SetDescription(L"Vaile-Sim — Physical 1D Exhaust CFD & SM57 Bench");

    IPersistFile* ppf = nullptr;
    hr = psl->QueryInterface(IID_IPersistFile, reinterpret_cast<void**>(&ppf));
    bool ok = false;
    if (SUCCEEDED(hr) && ppf) {
        std::error_code ec;
        fs::create_directories(lnk_path.parent_path(), ec);
        hr = ppf->Save(lnk_path.c_str(), TRUE);
        ok = SUCCEEDED(hr);
        ppf->Release();
    }
    psl->Release();
    return ok;
}

fs::path get_known_folder(REFKNOWNFOLDERID id) {
    PWSTR p = nullptr;
    fs::path res;
    if (SUCCEEDED(SHGetKnownFolderPath(id, 0, nullptr, &p)) && p) {
        res = p;
        CoTaskMemFree(p);
    }
    return res;
}

} // namespace

std::string default_install_dir() {
    CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    fs::path base = get_known_folder(FOLDERID_LocalAppData);
    if (base.empty()) {
        return "C:\\Vaile-Sim";
    }
    return wide_to_utf8((base / L"Programs" / L"Vaile-Sim").wstring());
}

bool dir_has_installed_exe(const std::string& dir) {
    std::error_code ec;
    return fs::exists(fs::path(utf8_to_wide(dir)) / L"vaile-sim.exe", ec);
}

std::string browse_for_folder(const std::string& initial_dir) {
    CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    IFileDialog* pfd = nullptr;
    std::string result = initial_dir;
    if (SUCCEEDED(CoCreateInstance(CLSID_FileOpenDialog, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&pfd))) && pfd) {
        DWORD opts = 0;
        pfd->GetOptions(&opts);
        pfd->SetOptions(opts | FOS_PICKFOLDERS | FOS_FORCEFILESYSTEM);
        pfd->SetTitle(L"Select Vaile-Sim Installation Folder");
        if (SUCCEEDED(pfd->Show(nullptr))) {
            IShellItem* psi = nullptr;
            if (SUCCEEDED(pfd->GetResult(&psi)) && psi) {
                PWSTR path = nullptr;
                if (SUCCEEDED(psi->GetDisplayName(SIGDN_FILESYSPATH, &path)) && path) {
                    fs::path chosen(path);
                    if (chosen.filename() != L"Vaile-Sim") {
                        chosen /= L"Vaile-Sim";
                    }
                    result = wide_to_utf8(chosen.wstring());
                    CoTaskMemFree(path);
                }
                psi->Release();
            }
        }
        pfd->Release();
    }
    return result;
}

bool extract_vaile_exe(const std::string& dest_dir, std::string& out_error) {
    HRSRC hRes = FindResourceW(nullptr, MAKEINTRESOURCEW(101), MAKEINTRESOURCEW(10));
    if (!hRes) {
        out_error = "Embedded payload resource (101) not found.";
        return false;
    }
    HGLOBAL hData = LoadResource(nullptr, hRes);
    if (!hData) {
        out_error = "Failed to load embedded payload.";
        return false;
    }
    const DWORD size = SizeofResource(nullptr, hRes);
    const void* ptr = LockResource(hData);
    if (!ptr || size == 0) {
        out_error = "Embedded payload is empty.";
        return false;
    }

    const fs::path dir_path(utf8_to_wide(dest_dir));
    std::error_code ec;
    fs::create_directories(dir_path, ec);
    if (ec) {
        out_error = "Cannot create install folder: " + ec.message();
        return false;
    }

    const fs::path exe_path = dir_path / L"vaile-sim.exe";
    std::ofstream out(exe_path, std::ios::binary | std::ios::trunc);
    if (!out) {
        out_error = "Cannot write vaile-sim.exe (close running instance if open).";
        return false;
    }
    out.write(static_cast<const char*>(ptr), static_cast<std::streamsize>(size));
    out.close();
    if (!out) {
        out_error = "Disk write failed while extracting vaile-sim.exe.";
        return false;
    }
    return true;
}

bool create_shortcuts(const std::string& exe_path_utf8, bool desktop, bool start_menu) {
    CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    const fs::path exe_path(utf8_to_wide(exe_path_utf8));
    const fs::path work_dir = exe_path.parent_path();
    bool ok = true;
    if (desktop) {
        const fs::path d = get_known_folder(FOLDERID_Desktop);
        if (!d.empty()) {
            ok &= create_lnk(d / L"Vaile-Sim.lnk", exe_path, work_dir);
        }
    }
    if (start_menu) {
        const fs::path sm = get_known_folder(FOLDERID_Programs);
        if (!sm.empty()) {
            ok &= create_lnk(sm / L"Vaile-Sim" / L"Vaile-Sim.lnk", exe_path, work_dir);
        }
    }
    return ok;
}

bool remove_installation(const std::string& dest_dir) {
    CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    std::error_code ec;
    const fs::path d = get_known_folder(FOLDERID_Desktop);
    if (!d.empty()) fs::remove(d / L"Vaile-Sim.lnk", ec);
    const fs::path sm = get_known_folder(FOLDERID_Programs);
    if (!sm.empty()) fs::remove_all(sm / L"Vaile-Sim", ec);
    const fs::path dir_path(utf8_to_wide(dest_dir));
    fs::remove(dir_path / L"vaile-sim.exe", ec);
    fs::remove(dir_path, ec);
    return !fs::exists(dir_path / L"vaile-sim.exe", ec);
}

void launch_installed_exe(const std::string& exe_path_utf8) {
    const std::wstring wexe = utf8_to_wide(exe_path_utf8);
    const std::wstring wdir = fs::path(wexe).parent_path().wstring();
    ShellExecuteW(nullptr, L"open", wexe.c_str(), nullptr, wdir.c_str(), SW_SHOWNORMAL);
}

const unsigned char* get_rcdata_bytes(int res_id, int& out_size) {
    out_size = 0;
    HRSRC hRes = FindResourceW(nullptr, MAKEINTRESOURCEW(res_id), MAKEINTRESOURCEW(10));
    if (!hRes) return nullptr;
    HGLOBAL hData = LoadResource(nullptr, hRes);
    if (!hData) return nullptr;
    const DWORD sz = SizeofResource(nullptr, hRes);
    const void* ptr = LockResource(hData);
    if (!ptr || sz == 0) return nullptr;
    out_size = static_cast<int>(sz);
    return static_cast<const unsigned char*>(ptr);
}

} // namespace vinst
