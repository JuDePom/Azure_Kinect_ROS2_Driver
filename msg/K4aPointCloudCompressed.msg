# zlib-compressed PointCloud2 for remote consumers.
# Decompressed by `points2_decompressor` in the same package.
std_msgs/Header header
string compression      # "zlib"
uint32 original_size    # uncompressed data field size (bytes)
uint32 width
uint32 height
uint32 point_step
uint32 row_step
bool is_dense
string fields           # layout "name:datatype@offset" comma-separated, e.g. "x:7@0,y:7@4,z:7@8,rgb:7@12"
uint8[] data            # compressed PointCloud2.data field