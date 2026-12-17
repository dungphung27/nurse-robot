# Nurse Robot V3 — AI Agent & Voice Navigation

Tài liệu này mô tả và hướng dẫn vận hành tầng AI Agent của Nurse Robot V3,
kết nối yêu cầu tiếng Việt với Semantic Map Memory, ROS 2 Humble và Nav2.
**Agent V4.2 + Voice Navigation V3.2** là phiên bản tích hợp hiện tại.

Cập nhật: 18/12/2026. Gói `nurse_robot_ai_full.zip` chứa mã nguồn,
script nhập model và tài liệu; chưa chứa trọng số thực tế, requirements.txt
và manifest cho đến khi chạy `pack_voice_assets.py` trên laptop đã cài
các mô hình. Sau khi nhập và kiểm thử, repository mới đủ tài nguyên
để tái tạo môi trường audio từ requirements trên máy mới.

> [!IMPORTANT]
> Đây là bản thử nghiệm trong **Gazebo Classic, ROS_DOMAIN_ID=34,
> ROS_LOCALHOST_ONLY=1**. Chưa phải phần mềm vận hành robot bệnh viện thật.
> Không dùng cho chẩn đoán, chăm sóc bệnh nhân, tự phát thuốc, leo cầu thang
> hoặc vận chuyển mẫu y tế thật. Dữ liệu pin, trạng thái E-stop, cánh tay
> và gripper chưa được kết nối đầy đủ. Voice cancel là yêu cầu hủy Nav2
> Action, không phải cơ chế dừng khẩn cấp vật lý.

## 1. Phạm vi và tiến độ

| Thành phần | Hiện trạng |
|---|---|
| SLAM LiDAR 2D + D435 (RTAB-Map) | Đã xây dựng bản đồ bệnh viện |
| AMCL + Nav2 + D435 Voxel Layer | Đã chạy được trong Gazebo |
| Semantic Map Memory | 22 địa điểm, do người vận hành đặt pose |
| Navigation Skill | Đã test robot di chuyển theo ID địa điểm từ terminal |
| Qwen Agent V3.2 | Benchmark 60 ca mock: 54 PASS, 6 FAIL; không điều khiển ROS |
| AI Agent V4.2 | Tra địa điểm thật, đọc TF/ROS, đề xuất và kiểm tra đường đi |
| Voice Pipeline V3.2 | Giữ STT/TTS cũ, bổ sung dialogue memory + điều hướng |
| Voice-to-Nav2 | Log thực tế đã xác nhận wake, STT, Qwen, plan Nav2, TTS. Kiểm thử hoàn tất nhiệm vụ sau bản sửa đối thoại còn cần chạy lại |
| Manipulation / semantic object memory / docking | Chưa tích hợp thực thi ROS |
| Thực địa Mini PC | Chưa đánh giá đồng thời đầy đủ CPU/RAM/nhiệt; không suy diễn từ laptop |

Các ca mock kiểm thử logic, không phải tỷ lệ thành công trên robot thật.
Không tự đổi nhãn `pose_verified` trong bản đồ khi chỉ tính được global path.

## 2. Kiến trúc tổng thể

```mermaid
flowchart TD
    MIC[Microphone] --> VAD[Silero VAD]
    VAD --> STT[ZipFormer 30M INT8]
    STT --> WAKE[Wake phrase: Robot ơi]
    WAKE --> DM[Dialogue Manager]
    TXT[Terminal text] --> AG
    DM --> AG[Qwen Agent V4.2]
    AG --> DISC[Discovery: read-only tools]
    DISC --> STATE[Robot State ROS2 / TF]
    DISC --> MEM[Semantic Map Memory JSON]
    STATE --> SELECT[Grounded intent + ID]
    MEM --> SELECT
    SELECT --> MM[Mission Manager]
    MM -->|clarification| DM
    MM -->|single NAVIGATE| SKILL[Navigation Skill]
    SKILL --> PLAN[ComputePathToPose]
    PLAN --> CONFIRM[Operator confirmation]
    CONFIRM --> MOVE[NavigateToPose]
    MOVE --> NAV[Nav2 planner/controller/costmap]
    NAV --> RESULT[ROS Action result / feedback]
    RESULT --> DM
    DM --> TTS[TinyVoca-Vi ONNX]
    TTS --> SPK[Speaker]
```

LLM nhận diện ý định và chọn ID ứng viên. Nó **không sinh tọa độ**,
không xuất `/cmd_vel`, không trực tiếp gọi phần cứng và không tự cho phép
mission. Mission Manager, bộ kiểm tra pose, xác nhận của người vận hành
và Navigation Skill chịu trách nhiệm kiểm tra điều kiện trước thực thi.

Phiên bản này chỉ có một task thực thi ROS được mở: **NAVIGATE đến một
địa điểm duy nhất**. Task Manager đa bước, tìm/gắp/giao vật, theo người,
đi thang máy và tự sạc chưa được triển khai như mission thực tế.

### 2.1 Hai tiến trình Python

```mermaid
flowchart LR
    subgraph AUDIO["Audio venv (TinyVoca)"]
      A[voice_agent_v3_navigation.py]
      V[STT/VAD/TTS]
      C[VoiceNavClient]
      A --- V
      A --- C
    end
    subgraph ROS["System Python /usr/bin/python3"]
      W[voice_nav_bridge.py worker]
      Q[qwen_navigation_agent.py]
      NS[hospital_navigation_skill.py]
      W --> Q
      W --> NS
      NS --> N[Nav2 / ROS 2]
      Q --> O[Ollama local]
    end
    C <-->|JSON lines qua stdin/stdout| W
```

Việc tách tiến trình cho phép tạo lại venv âm thanh từ requirements.txt,
không cài ROS 2 vào venv. ROS worker dùng Python hệ thống đã source
ROS 2 và workspace; Ollama chạy như server độc lập tại
`http://127.0.0.1:11434`. VoiceNavClient trao đổi các request có ID,
feedback/result có event riêng. Frontend có thể quay lại nghe sau TTS trong
khi worker tiếp tục xử lý goal, hỏi trạng thái hoặc yêu cầu hủy.

## 3. Cấu trúc file

```text
mecanum_robot_ws/
├── README.md                         # Tài liệu Robot tổng thể
├── ai_agent/
│   ├── README.md                     # Tài liệu này
│   ├── qwen_navigation_agent.py       # Agent ROS V4.2, state/grounding/policy
│   ├── voice_agent_v3_navigation.py   # Wake/STT/VAD/TTS + voice interface
│   ├── voice_nav_bridge.py           # IPC + dialogue state + Nav2 worker V3.2
│   ├── qwen_agent_v32.py              # Agent mock V3.2 và Ollama client
│   ├── agent.py                       # Mock framework, tool schema, Trace
│   ├── scenarios.json                 # World/robot state giả lập (chỉ benchmark)
│   ├── system_prompt.md               # Prompt gốc cho mock agent
│   ├── benchmark_qwen_extended.py      # 60 ca mock
│   ├── test_agent.py                  # Test mock cơ bản
│   ├── test_voice_nav_bridge.py        # Test IPC và dialogue với ROS giả lập
│   ├── run_text.sh                    # Source ROS, chạy live text agent
│   ├── run_voice.sh                   # Source ROS, chạy audio bằng .venv nội bộ
│   ├── pack_voice_assets.py           # Nhập model và source từ máy cũ (một lần)
│   ├── setup_voice.sh                 # Tạo .venv và cài dependencies
│   ├── requirements.txt               # Version pin xuất từ venv đang chạy tốt
│   ├── voice_assets_manifest.json     # Kích thước + SHA-256 từng file
│   ├── models/
│   │   ├── zipformer/                 # encoder, decoder, joiner, tokens
│   │   ├── vad/silero_vad.onnx
│   │   └── tinyvoca/tiny-voca-v0.2.2.onnx
│   ├── vendor/tiny-voca-vi/            # Source TinyVoca + metadata/giấy phép sẵn có
│   ├── .venv/                         # Tạo từ requirements, không commit
│   └── logs/                          # Tự tạo, không commit vào Git
├── tools/
│   ├── semantic_map_editor.py
│   └── hospital_navigation_skill.py
├── maps/
│   ├── rtabmap/hospital_final.yaml
│   ├── rtabmap/hospital_final.pgm
│   └── semantic/hospital_places.json  # 22 địa điểm thực tế của bản đồ
└── launch/nurse_hospital_navigation.launch.py
```

Các file `agent.py`, `scenarios.json`, `system_prompt.md` được giữ để
benchmark cũ chạy được và để tái sử dụng Ollama client/Trace. Robot state
live trong V4.2 **không lấy pin, trạng thái an toàn hay địa điểm từ fixture**.

## 4. Semantic Map Memory

Bản đồ occupancy từ SLAM giải quyết hình học và đường đi. Semantic Map
Memory bổ sung ý nghĩa cho địa điểm: ID, tên, alias, tầng và pose trong
`frame_id: map`. Ví dụ từ bệnh viện hiện tại:

```json
{
  "id": "room_103",
  "name": "Phòng 103",
  "aliases": ["103", "phòng số 103", "phòng một không ba", "phong 103"],
  "floor": "1",
  "type": "room",
  "frame_id": "map",
  "pose": {"x": -10.4697, "y": 5.9047, "yaw": 1.688741},
  "pose_verified": false
}
```

Cặp PGM/YAML và JSON phải đồng bộ. Metadata SHA-256 liên kết file
Semantic Map với bản đồ sử dụng để tạo pose. Nếu bản đồ thay đổi,
kiểm tra/gán lại pose; không sửa hash để ép Navigation Skill chấp nhận.
Skill kiểm tra ô free của pose và đối chiếu `/map` đang chạy với bản đồ.
Ô free hoặc planner thành công chưa bảo đảm robot thật không va chạm.

Cầu thang là **điểm đứng chờ** trước lối cầu thang, không phải lệnh leo bậc.
Thang máy là điểm chờ bên ngoài cabin, chưa có skill đi tầng.

```bash
cd ~/Projects/mecanum_robot_ws
python3 tools/semantic_map_editor.py \
  --map maps/rtabmap/hospital_final.yaml \
  --output maps/semantic/hospital_places.json

python3 tools/hospital_navigation_skill.py check
python3 tools/hospital_navigation_skill.py search "phòng 103"
```

Tra tên không dấu và chuẩn hóa số phòng đọc bằng tiếng Việt như
`phòng một không ba` hoặc `phòng một trăm linh ba` sử dụng khớp chính xác.
Không fuzzy-match một địa điểm gần giống rồi cho robot di chuyển.

Câu hỏi "robot đang ở đâu" đọc pose TF trong map, đối chiếu khoảng cách
với waypoint đã gán (ngưỡng gần 0,75 m). Chỉ trả lời **gần điểm dừng**;
không suy diễn vị trí nằm trong vùng phòng nếu chưa có ranh giới semantic.

## 5. AI Agent hoạt động như thế nào?

### 5.1 Input và discovery

Input là câu tiếng Việt, System Prompt của tầng discovery, tool schemas
và thông tin lấy theo nhu cầu. LLM có hai tool chỉ đọc trong bản tích hợp:

| Tool | Dữ liệu trả về | Nguồn |
|---|---|---|
| `search_location(query)` | ID, tên, tầng, loại địa điểm, số ứng viên | Semantic Map JSON |
| `get_robot_state()` | mode thử nghiệm, pose_map, localization_valid, runtime_map_valid, navigation_ready, ready_for_planning, active_mission; pin/E-stop/arm chưa đo là null | TF, /clock, /map, Nav2 Action |

LLM không nhận toàn bộ point cloud, camera frame hoặc occupancy grid. Các
ràng buộc kiểm chứng bằng ROS do Navigation Skill thực hiện, không phải
LLM. Một số câu hỏi rõ ràng như hỏi vị trí/pin được Mission Manager xử lý
theo quy tắc chỉ đọc nếu mô hình phân loại sai.

### 5.2 Select intent và grounding

Sau discovery, Ollama nhận danh sách ID đã tra cứu và schema giới hạn:

```json
{"intent": "NAVIGATE", "destination_id": "room_103"}
```

Nhóm intent hỗ trợ: `NAVIGATE`, `QUERY_STATUS`, `CONVERSATION`,
`DELIVER_OBJECT`, `FIND_OBJECT`, `RETURN_TO_DOCK`, `CANCEL_MISSION`,
`NO_ACTION`, `UNKNOWN`, `UNCLEAR`.

Chỉ NAVIGATE có thể tạo task thực thi. Câu phủ định, nhiều địa điểm,
địa điểm không tồn tại, yêu cầu gắp/giao đồ không được chuyển thành
lệnh đi một phần. Bộ kiểm tra toàn câu xác định duy nhất một đích từ
alias đã lưu; kết quả của mô hình phải khớp ID độc lập đó. Đây là
grammar hạn chế có chủ đích, nên các lệnh ngoài mẫu có thể bị hỏi lại.

Trong log, `selection` là lựa chọn của mô hình và `effective_selection`
là lựa chọn sau chính sách; `policy_override` cho biết khi nào sửa
phân loại chỉ đọc hoặc từ chối/ làm rõ. Không dùng override để tự
cho phép motion khi mô hình không chọn đúng.

### 5.3 Mission Manager, task và skill

Ví dụ: "Robot ơi, đưa tôi đến phòng 103".

```json
{
  "kind": "MISSION",
  "intent": "NAVIGATE",
  "resolved": {"destination_id": "room_103"},
  "task_preview": [
    {"skill": "navigate", "args": {"location_id": "room_103"}}
  ],
  "status": "PROPOSED"
}
```

1. Đọc trạng thái TF/robot và kiểm tra đúng occupancy map.
2. Tra pose theo ID tại Navigation Skill.
3. Gọi `/compute_path_to_pose`, chưa di chuyển.
4. Nếu có đường đi: chỉ thực thi khi đã bật cờ thử nghiệm và người vận hành
   xác nhận đúng đề xuất. Kiểm tra lại readiness ngay trước khi gửi goal.
5. Gửi `/navigate_to_pose` và đọc feedback (khoảng cách, thời gian,
   recovery), trạng thái kết thúc.
6. Chỉ báo đã đến nơi khi chính Nav2 trả SUCCEEDED; không suy diễn từ text
   của LLM. CANCELED/ABORTED/UNKNOWN được báo riêng.

`ComputePathToPose : SUCCEEDED` chỉ có nghĩa planner đã tìm được path,
không có nghĩa robot đã di chuyển hoặc tới đích. Một phiên chỉ quản lý một
goal của chính nó, không tự hủy goal từ RViz2 hay node khác.

## 6. Pipeline giọng nói

| Bộ phận | Cấu hình hiện dùng |
|---|---|
| Thu âm | Mono 16 kHz, PulseAudio hoặc PortAudio |
| VAD | Silero ONNX, 1 thread, mặc định kết thúc sau 400 ms im lặng |
| STT | ZipFormer 30M INT8, 2 threads, nhận diện tiếng Việt |
| Wake phrase | "Robot ơi", dựa trên transcript STT; không phải KWS âm học |
| Dialogue session | 15 giây sau khi phát xong, hủy đề xuất hết phiên |
| LLM | Ollama local, qwen3:4b-instruct-2507-q4_K_M |
| TTS | TinyVoca-Vi v0.2.2 ONNX CPU, voice 2, 1 thread, PCM 24 kHz |
| Playback | PulseAudio, latency yêu cầu 120 ms |
| AEC | WebRTC qua PulseAudio tùy chọn |

Luồng xử lý âm thanh gồm microphone → VAD phân đoạn câu → ASR nhận
transcript → kiểm tra wake/session → worker phân tích → TTS. TTS hội
thoại thường có thể giữ luồng streaming như phiên bản cũ; phản hồi mission
được sinh từ dữ liệu kiểm tra và kết quả thực tế, không sử dụng một câu
"đã tới" do LLM tự tạo.

Chế độ navigation hiện là half-duplex lúc TTS phát: không dùng đồng thời
`--barge-in`. Sau câu xác nhận, frontend mở microphone để nhận lệnh dừng
trong khi worker spin ROS. Kết quả cuối của Nav2 được gửi qua IPC để
frontend phát TTS. Chế độ này chưa đảm bảo nhận diện lệnh dừng trong tiếng
ồn hoặc lúc TTS đang phát. Cần cơ chế an toàn phần cứng riêng khi thực địa.

### 6.1 Dialogue Memory ngắn hạn

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> UNDERSTANDING: Wake + request
    UNDERSTANDING --> WAITING_CLARIFICATION: Ambiguous destination
    WAITING_CLARIFICATION --> UNDERSTANDING: Exact choice
    WAITING_CLARIFICATION --> IDLE: Cancel / timeout
    UNDERSTANDING --> PLANNING: Grounded destination
    PLANNING --> WAITING_CONFIRMATION: Valid path
    PLANNING --> IDLE: Failed / preview only
    WAITING_CONFIRMATION --> EXECUTING: Explicit valid consent + opt-in
    WAITING_CONFIRMATION --> IDLE: Cancel / timeout
    EXECUTING --> IDLE: Terminal action result
```

Ví dụ:
- Người dùng: "Robot ơi, đi đến cầu thang."
- Robot: "Anh muốn đến Cầu thang 1 hay Cầu thang 2?"
- Người dùng: "Cầu thang một." (hoặc "số một")
- Worker khớp câu trả lời với danh sách choices có token và hạn sử dụng,
  hoàn thiện câu lệnh "Đi đến Cầu thang 1" và phân tích/plan lại.
- Robot: "Em đã tìm được đường tới Cầu thang 1. Anh nói đồng ý để em đi."
- Người dùng: "Đồng ý."
- Worker gửi goal cho đúng đề xuất đang chờ.

Nhắc lại tên phòng không phải là đồng ý. "Không" hủy đề xuất; câu trả
lời không thuộc các lựa chọn không được tự chuyển thành motion.
Dialogue Memory lưu token, choices, đích đã thông báo và hạn dùng trong
RAM (35 giây tối đa cho đề xuất; hết wake session 15 giây thì bỏ).
Không cần ChromaDB cho ngữ cảnh ngắn hạn này.

## 7. Yêu cầu môi trường

Đã kiểm thử trước đây trên Ubuntu 22.04, ROS 2 Humble, Gazebo Classic
và Ollama trên laptop. Cần workspace đã build và Nav2 đang hoạt động.

**Phiên bản đầy đủ: model giọng nói nằm trong dự án, Ollama vẫn là dịch vụ
độc lập.** Không sao chép venv, trọng số Qwen/Ollama hoặc database RTAB-Map.

### 7.1 Nhập tài nguyên từ laptop hiện tại (chỉ một lần)

Sau khi cài code bằng install_ai.sh, chạy trong workspace:

```bash
cd ~/Projects/mecanum_robot_ws
python3 ai_agent/pack_voice_assets.py
python3 ai_agent/pack_voice_assets.py --verify
du -sh ai_agent/models ai_agent/vendor
```

Lệnh lấy đúng các file đang dùng trong `~/zipformer_ws/model/`,
`~/tinyvoca_ws/models/silero_vad.onnx`, TinyVoca source trong
`~/tinyvoca_ws/tiny-voca-vi/src/` và
`~/tinyvoca_ws/tiny-voca-vi/models/tiny-voca-v0.2.2.onnx`. Các file
giấy phép, tài liệu, metadata và sidecar thông dụng hiện có được giữ lại.
Nếu đã đổi đường dẫn, xem `python3 ai_agent/pack_voice_assets.py --help`.
Script không tải model mới, không xóa workspace cũ và không ghi đè file
đã có nội dung khác. Manifest xác minh dữ liệu copy bằng SHA-256 và kích
thước, từ chối Git LFS pointer chưa được tải.

`requirements.txt` được xuất từ `~/tinyvoca_ws/venv/bin/python` bằng
`pip freeze --local`, giữ version pin của các package trong môi trường
đó, gồm numpy, onnxruntime, sounddevice, sherpa-onnx và dependencies liên
quan. TinyVoca được vendor nên bỏ pin của chính TinyVoca. Nếu gặp dependency
cài từ URL hoặc thư mục máy cũ khác, script dừng để tránh xuất một file không
portable hoặc vô tình đưa thông tin xác thực vào Git. Pin version tái tạo
môi trường thử nghiệm, không phải wheel offline; cần internet/truy cập
package index khi cài máy mới. Có thể còn package không dùng đến trong venv
cũ; tối ưu dependencies sau khi kiểm thử trên máy mới.

### 7.2 Cài môi trường mới từ repo

Trên Ubuntu 22.04, ROS 2 Humble đã cài và workspace đã build:

```bash
sudo apt install -y python3-venv libportaudio2 pulseaudio-utils python3-pil python3-yaml
cd ~/Projects/mecanum_robot_ws
# Nếu lấy repo từ GitHub, cần tải các blob LFS trước:
# git lfs pull
bash ai_agent/setup_voice.sh
```

Script kiểm tra model thực tế và Python major/minor theo manifest, tạo
`ai_agent/.venv`, cài requirements, chạy pip check và kiểm tra import
TinyVoca/ZipFormer/VAD/TTS. Nếu Python của venv cũ khác Python hệ thống,
đặt NURSE_SETUP_PYTHON tới interpreter cùng phiên bản. Đây là venv audio;
ROS worker vẫn dùng /usr/bin/python3 độc lập.

Kiểm thử riêng audio trước khi thử di chuyển:

```bash
ai_agent/.venv/bin/python ai_agent/voice_agent_v3_navigation.py --list-devices
ai_agent/.venv/bin/python ai_agent/voice_agent_v3_navigation.py --audio-test
ai_agent/.venv/bin/python ai_agent/voice_agent_v3_navigation.py --stt-only
```

Các thư mục cũ chỉ cần thiết khi nhập tài nguyên lần đầu. Mặc định khi
chạy, code đọc model và TinyVoca source từ ai_agent/. Nếu cần kiểm thử
model tùy chọn, vẫn có thể override NURSE_ASR_DIR, NURSE_VAD_MODEL,
TINYVOCA_ROOT, NURSE_TTS_MODEL, NURSE_VOICE_PYTHON (xem --help).

### 7.3 Ollama

Không sao chép ~/.ollama, không đóng gói LLM Qwen vào repo. Dùng server
Ollama đã cài như trước:

```bash
ollama list
curl http://127.0.0.1:11434/api/version
# Chỉ khi máy mới chưa có model:
# ollama pull qwen3:4b-instruct-2507-q4_K_M
```

Nếu Ollama chưa chạy, khởi động Ollama trước. Không chạy hai server cùng cổng.

## 8. Khởi chạy trên Gazebo

### Terminal 1 — Simulation + Localization + Navigation

```bash
cd ~/Projects/mecanum_robot_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=34
export ROS_LOCALHOST_ONLY=1
ros2 launch launch/nurse_hospital_navigation.launch.py
```

Đặt `2D Pose Estimate` tại RViz2 nếu AMCL cần khởi tạo và đợi
Navigation active. Không đồng thời điều khiển robot bằng Nav2 Goal hoặc
GUI trong lúc AI Agent có mission đang chạy.

### Terminal 2 — Agent văn bản: xem trước, không chuyển động

```bash
cd ~/Projects/mecanum_robot_ws
bash ai_agent/run_text.sh --question "Robot đang ở đâu?"
bash ai_agent/run_text.sh --question "Đưa tôi đến cầu thang"
bash ai_agent/run_text.sh --question "Đi đến phòng 103"
```

Nếu plan thành công và muốn kiểm thử chuyển động trong Gazebo:

```bash
bash ai_agent/run_text.sh \
    --question "Đưa tôi đến phòng 103" \
    --execute --allow-unverified
```

Nhập chính xác ID do chương trình hiển thị để xác nhận. Không dùng cờ
`--allow-unverified` ngoài mô phỏng có giám sát.

### Terminal 2 — Voice Agent

Chỉ nghe/phân tích/lập đường đi, không chuyển động:

```bash
cd ~/Projects/mecanum_robot_ws
bash ai_agent/run_voice.sh
```

Kiểm thử thực thi trong Gazebo:

```bash
bash ai_agent/run_voice.sh --nav-execute --nav-allow-unverified
```

Tùy chọn AEC:

```bash
bash ai_agent/run_voice.sh --aec --aec-agc off \
    --nav-execute --nav-allow-unverified
```

Thử bằng giọng nói: "Robot ơi" → "đi đến cầu thang" → "cầu thang một"
→ đợi trả lời → "đồng ý". Khi robot đang đi, "Robot ơi, dừng lại" sẽ
yêu cầu hủy goal đang thuộc worker.

Khi chưa muốn thu âm, thử nhập văn bản qua chính voice bridge:

```bash
bash ai_agent/run_voice.sh --keyboard --text-only
```

Gõ `/exit` để thoát. Ctrl+C yêu cầu hủy goal của phiên này, chờ kết quả;
nếu UNKNOWN phải kiểm tra RViz2, không coi robot chắc chắn đã dừng.

## 9. Kiểm thử và log

Các test không cần microphone/Ollama/Gazebo:

```bash
cd ~/Projects/mecanum_robot_ws
python3 ai_agent/qwen_navigation_agent.py --self-test
(cd ai_agent && python3 -m unittest -q test_agent test_voice_nav_bridge)
python3 tools/hospital_navigation_skill.py self-test
python3 tools/semantic_map_editor.py --self-test
(cd ai_agent && python3 -m unittest -q test_pack_voice_assets)
```

Kết quả offline trên bundle: 44 ca scripted của Agent V4.2, 13 ca mock
IPC/dialogue của Voice Bridge V3.2, 12 test framework Agent cũ. Các mô hình
thật và Gazebo cần kiểm thử lại sau khi chuyển môi trường.

Benchmark mô hình mock trước đây, không điều khiển ROS:

```bash
cd ~/Projects/mecanum_robot_ws/ai_agent
python3 benchmark_qwen_extended.py
```

Log mới nằm trong `ai_agent/logs/qwen_live_*/trace.jsonl` hoặc
`ai_agent/logs/voice_nav_*/trace.jsonl`. Các event quan trọng:

- API_INPUT/API_OUTPUT: discovery, intent selection và tool results.
- VOICE_AGENT_DECISION / MISSION_MANAGER: ý định, lựa chọn, policy, state.
- CLARIFICATION_OPEN / CLARIFICATION_RESOLVED: ngữ cảnh câu hỏi lại.
- PLAN_RESULT: planner status, path length, endpoint error.
- VOICE_CONFIRMED / OPERATOR_CONFIRMED: xác nhận trước motion.
- NAVIGATION_RESULT / RESPONSE: Action terminal result.

Không commit trace người dùng, âm thanh, key API hoặc dữ liệu bệnh nhân.
Chỉ bật `--vad-dump-dir` có chủ đích để debug local audio.

## 10. Hướng phát triển

- Hoàn tất regression đầu-cuối trong Gazebo; kiểm tra từng pose và phản hồi
  khi plan thất bại, obstacle xuất hiện, hủy mission.
- Robot State Interface tổng hợp pin thật, E-stop, mode, arm/gripper,
  freshness và mission ownership; cơ chế an toàn độc lập với LLM.
- Mission Manager đa task, task state machine/behavior tree, recovery.
- Semantic Perception/Object Memory, manipulation và docking theo từng skill;
  chỉ mở thực thi sau khi kiểm thử độc lập.
- Chuyển giao Mini PC: đo CPU/RAM/latency khi Nav2 + voice + LLM cùng chạy;
  có thể giữ Ollama trên PC/server trong kiến trúc sau này.
- Wake word chuyên dụng, AEC/barge-in và quy trình bảo mật/riêng tư.

## 11. Cập nhật repository nurse-robot

Giữ remote hiện tại (không clone/force push). Kiểm tra quyền phân phối
trọng số ZipFormer, Silero VAD, TinyVoca và source TinyVoca trước khi đưa
lên GitHub; đừng xem việc có sẵn model trên máy là giấy phép phân phối.
Giữ nguyên LICENSE/NOTICE và dẫn nguồn. Nếu thiếu quyền hoặc giấy phép
chưa rõ, giữ asset tại chỗ đến khi xác minh. `ai_agent/.gitattributes`
cấu hình Git LFS cho các file trọng số ONNX và sidecar; file tokens và
metadata văn bản vẫn lưu Git thông thường. Kiểm tra dung lượng/quota LFS
của tài khoản trước khi push.

```bash
cd ~/Projects/mecanum_robot_ws
python3 ai_agent/pack_voice_assets.py --verify
git remote -v
git status -sb
sudo apt install -y git-lfs
git lfs install --local
git add ai_agent/ README.md tools/semantic_map_editor.py tools/hospital_navigation_skill.py
# Chỉ force-add thư mục model đã xác minh và map 2D, nếu root .gitignore chặn:
git add -f ai_agent/models/
git add -f maps/rtabmap/hospital_final.yaml maps/rtabmap/hospital_final.pgm \
    maps/semantic/hospital_places.json
git lfs ls-files
git --no-pager diff --cached --stat
git diff --cached --name-only
```

Kiểm tra chỉ có file cần thiết; không đưa .venv, Ollama weights, RTAB-Map
database, log, audio thu âm hay build/install lên GitHub. Nếu model đã
từng được stage như blob Git thông thường trước đó, kiểm tra
`git lfs ls-files` và dùng `git add --renormalize ai_agent/models/`
trước khi commit. Không tự viết lại lịch sử Git.

```bash
git commit --only -m "Integrate Nurse Robot AI agent and complete voice assets" -- \
    ai_agent/ README.md tools/semantic_map_editor.py tools/hospital_navigation_skill.py \
    maps/rtabmap/hospital_final.yaml maps/rtabmap/hospital_final.pgm \
    maps/semantic/hospital_places.json
git push origin main
```

Khi clone/cập nhật trên máy khác, cài git-lfs, chạy `git lfs pull` để
nhận trọng số thật, xác minh bằng manifest, sau đó tạo venv.
GitHub lưu model LFS qua blob riêng; không cần cài lại workspace
ZipFormer/TinyVoca cũ. Chỉ giữ bản đồ 2D và semantic JSON để chạy AMCL/Nav2.
Không đưa DB SLAM vào Git.
