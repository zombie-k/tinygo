// Package follow 是纯粹的视觉跟随控制算法库（零 OpenCV、零 ONNX Runtime、零串口、零 HTTP 依赖）。
//
// 包内文件职责清晰分离：
//   - types.go    ：核心输入输出类型（Box/RawFrame 别名、TrackMode、Command、Decision）
//   - params.go   ：控制律参数 Params、行人/人脸几何预设与三种跟踪模式配置
//   - filter.go   ：三层连续时间防抖滤波（One-Euro 框滤波、施密特死区滞回、油门斜率限幅）
//   - geometry.go ：单目针孔估距、俯仰三角估距、IoU 关联与恒速预测
//   - tracker.go  ：Tracker 状态机、二维云台快内环与底盘串级慢外环
//
// 周边配套独立子包：
//   - vision/detect            ：可插拔模型引擎（yolo / ultraface）
//   - vision/capture           ：通用摄像头三缓冲 FrameSlot 与旋转
//   - vision/follow/vehicle    ：树莓派串口协议组帧、节拍调度与链路保活
//   - vision/follow/bridge     ：PC 调试用 WebSocket/SSE 3D 仿真桥接服务
package follow
