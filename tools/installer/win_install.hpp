#pragma once

#include <cstddef>
#include <string>

namespace vinst {

std::string default_install_dir();
bool dir_has_installed_exe(const std::string& dir);
std::string browse_for_folder(const std::string& initial_dir);
bool extract_vaile_exe(const std::string& dest_dir, std::string& out_error);
bool create_shortcuts(const std::string& exe_path, bool desktop, bool start_menu);
bool remove_installation(const std::string& dest_dir);
void launch_installed_exe(const std::string& exe_path);
const unsigned char* get_rcdata_bytes(int res_id, int& out_size);

} // namespace vinst
