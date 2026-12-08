#pragma once

namespace vaile::res {
const unsigned char* get_rcdata_bytes(int res_id, int& out_size);
void open_file(const char* path);
void attach_parent_console();
}
