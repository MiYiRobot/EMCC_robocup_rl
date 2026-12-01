# 游戏手柄状态。按键按位置命名（Xbox 习惯）：a 下、b 右、x 左、y 上，对应 DS4 的 × ○ □ △。
# 驱动按内核驱动自动选映射表，换系统（例如 Jetson 的 hid-generic）字段含义不变。
# 手柄断开时 connected = false，所有按键为 false、所有轴为 0。

std_msgs/Header header
bool connected

# 按键：true 表示按下
bool a
bool b
bool x
bool y
bool lb               # L1
bool rb               # R1
bool lt               # L2 按下（数字量）
bool rt               # R2 按下（数字量）
bool back             # Share / Select
bool start            # Options / Start
bool home             # PS / Home
bool ls               # 左摇杆按下
bool rs               # 右摇杆按下
bool dpad_up
bool dpad_down
bool dpad_left
bool dpad_right

# 摇杆：[-1, 1]，左推 / 上推为正，未加死区
float32 left_x
float32 left_y
float32 right_x
float32 right_y

# 扳机：[0, 1]，松开 0、按到底 1
float32 left_trigger
float32 right_trigger
