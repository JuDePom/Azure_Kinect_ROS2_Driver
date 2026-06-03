std_msgs/Header header
uint32 sample_rate       # Hz
uint8 channels           # interleaved channels
string format            # "s16" or "s32"; s16 samples are sign-extended into int32
uint32 frame_count       # frames in data: data.size() == frame_count * channels
int32[] data             # interleaved samples