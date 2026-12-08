# Lab 5 – Thực hành về nhà: FSM và FAILSAFE cho đề tài tay máy EEZYbotARM Mk2

Đề bài (`Lab 5.pdf`) yêu cầu thiết kế FSM cho đề tài đồ án gồm sơ đồ trạng thái, code khung có đúng bộ trạng thái và điều kiện chuyển, và ít nhất một tình huống mất an toàn cùng trạng thái FAILSAFE tương ứng. Bộ trạng thái được rút ra từ firmware thật `eezybot_mk2_sim/firmware` (`src/robot/sorter.cpp`, `arm.cpp`, `main.cpp`) rồi bổ sung trạng thái FAILSAFE.

```
lab5_fsm/
├── lab5.sh                 bash lab5.sh: kiểm thử FSM trên PC | flash | monitor
├── docs/
│   ├── fsm_lab5.drawio     sơ đồ trạng thái (sửa bằng draw.io)
│   └── fsm_lab5.png        ảnh sơ đồ
├── firmware/               PlatformIO, board esp32dev (ESP32-DevKitC-32D)
│   └── src/
│       ├── sort_fsm.h      lõi FSM thuần C++: 7 trạng thái, phép chuyển T1–T18
│       └── main.cpp        lớp Arduino: lệnh Serial, esp_reset_reason, TWDT 3 s, phần cứng giả lập
└── test/test_fsm.cpp       9 kịch bản, kiểm tra đủ T1–T18
```

## Chạy

```bash
bash lab5_fsm/lab5.sh            # kiểm thử trên PC, không cần ESP32
bash lab5_fsm/lab5.sh flash      # nạp bản giả lập lên ESP32 trần
bash lab5_fsm/lab5.sh monitor    # Serial 115200, gõ HELP
```

Bản giả lập không cần tay máy hay GY-33 vì trạm màu và tay máy được thay bằng lệnh `SIM ...`. Ví dụ một phiên kiểm tra FAILSAFE trên ESP32:

| Lệnh | Kết quả mong đợi |
|---|---|
| `AUTO 1` rồi `SIM CAP RED` | `T7 → T8 → T10 → T11`, `ARM SORT RED`, sau 3 s `T12` |
| `SIM I2C 0` | sau 3 lần đo `T15 AUTO_WAIT -> FAILSAFE` (SENSOR) |
| `SIM I2C 1` rồi `FAULT CLEAR` | `T18 FAILSAFE -> MANUAL` |
| `AUTO BOOT 1` rồi `HANG LOOP` | TWDT reset sau 3 s, khởi động lại với `reset=TASK_WDT` và `T1 INIT -> FAILSAFE`, không phát xung |
| `ARM OFF` | `T17 ... -> FAILSAFE` (ESTOP) |

## Ghép vào firmware thật

Mỗi hàm trong `namespace hw` của `main.cpp` có chú thích chỉ ra hàm tương ứng của `eezybot_mk2_sim/firmware`. Khi ghép thì đặt `LAB5_SIM=0`, thay thân các hàm `hw::` và bỏ dòng `#error`.
